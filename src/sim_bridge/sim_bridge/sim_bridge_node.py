#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim_bridge — rm_aim_sim 本机共享内存协议 <-> ROS2 桥接节点.

在仿真中顶替实车上的 mv_camera + serial_driver 两个硬件角色:
  * state.json            -> /gimbal_state + TF odom->gimbal_link
  * request/frame 图像握手 -> /image_raw + /camera_info (BGR8)
  * /aim_command          -> command.json (100 Hz 心跳, 满足 250 ms 看门狗)
  * 可选理想角点模式: state.camera.armors -> /detector/armors (绕过检测,
    专测 PnP/跟踪/火控, 对应 rm_aim_sim/docs/integration.md 的验证模式 2)

协议细节(字段/握手/时钟)见 rm_aim_sim/docs/protocol.md, 集成说明见本包 README.md.
关键约束:
  1. command 的 session_id/publisher_id 必须取自最新 state, seq 严格递增;
     session/publisher 变化(暂停/重置/仿真重启)时重新同步序号并重置 tracker.
  2. 250 ms 看门狗: 即使瞄准角不变也要持续发送 command.json.
  3. 时间戳统一用主机时钟(now), 不要与 sim_time 混用; 暂停期间不发指令不发图.
"""

import fcntl
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from infantry_interfaces.msg import AimCommand, Armor, Armors, GimbalState

PROTOCOL = "rm_aim_sim/2"

# appearance.robot -> Armor.number (本项目枚举: 1=英雄 3/4/5=步兵 6=哨兵)
# 注意 sim 协议里 sentry 编号是 7, 与我们 msg 的 6=哨兵不同, 必须换算!
ROBOT_TO_NUMBER = {
    "hero": 1, "engineer": 2,
    "infantry_3": 3, "infantry_4": 4, "infantry_5": 5,
    "sentry": 6,
}

# 理想角点 PnP 模型: sim 的灯条 spacing=0.135 m, length=0.056 m
# 四角 TL/TR/BR/BL 对应装甲系 (x 右 y 下 z 外) 的 (-x,-y) (+x,-y) (+x,y) (-x,y)
_HALF_W = 0.135 / 2.0   # 0.0675
_HALF_H = 0.056 / 2.0   # 0.028
_MODEL_POINTS = np.array([
    [-_HALF_W, -_HALF_H, 0.0],
    [+_HALF_W, -_HALF_H, 0.0],
    [+_HALF_W, +_HALF_H, 0.0],
    [-_HALF_W, +_HALF_H, 0.0],
], dtype=np.float64)


def atomic_write_json(path: str, obj: dict) -> None:
    """协议要求: 先写临时文件再原子 rename, 读者只能见完整旧值或完整新值."""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def read_json(path: str):
    """读 JSON; 缺失/空/损坏一律返回 None(协议: 等待下次发布, 不得当零姿态)."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def rotvec_to_quat(rvec):
    """Rodrigues 旋转向量 -> 四元数 (x,y,z,w), 与 geometry_msgs 一致."""
    rv = np.asarray(rvec, dtype=np.float64).reshape(3)
    angle = float(np.linalg.norm(rv))
    if angle < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    axis = rv / angle
    s = math.sin(angle / 2.0)
    return (float(axis[0] * s), float(axis[1] * s), float(axis[2] * s),
            float(math.cos(angle / 2.0)))


class SimBridgeNode(Node):

    def __init__(self):
        super().__init__("sim_bridge")

        # ---------- 参数 ----------
        self.declare_parameter("channel", "default")
        self.declare_parameter("image_rate", 0.0)        # 0=不额外限速
        self.declare_parameter("detect_color", -1)       # -1=按 appearance.team 自动; 0=红 1=蓝
        self.declare_parameter("control_mode", 0)        # GimbalState.control_mode
        self.declare_parameter("ideal_armors", False)    # True=发布理想角点, 绕过检测
        self.declare_parameter("ideal_from_truth", False)  # True=由 truth 直接生成观测
                                                           # (不受命中灭灯影响, 验证跟踪/火控用)
        self.declare_parameter("aim_timeout", 0.2)       # s, AimCommand 超时后强制停火
        self.declare_parameter("state_timeout", 0.5)     # s, state 失联判定

        self.channel = self.get_parameter("channel").value
        self.image_rate = float(self.get_parameter("image_rate").value)
        self.detect_color_param = int(self.get_parameter("detect_color").value)
        self.control_mode = int(self.get_parameter("control_mode").value)
        self.ideal_armors = bool(self.get_parameter("ideal_armors").value)
        self.ideal_from_truth = bool(self.get_parameter("ideal_from_truth").value)
        self.aim_timeout = float(self.get_parameter("aim_timeout").value)
        self.state_timeout = float(self.get_parameter("state_timeout").value)

        # ---------- 共享内存路径 ----------
        self.shm_dir = f"/dev/shm/rm_aim_sim_{self.channel}"
        self.state_path = os.path.join(self.shm_dir, "state.json")
        self.command_path = os.path.join(self.shm_dir, "command.json")
        self.request_path = os.path.join(self.shm_dir, "request.json")
        self.frame_path = os.path.join(self.shm_dir, "frame.json")

        if not os.path.isdir(self.shm_dir):
            raise RuntimeError(
                f"共享内存目录不存在: {self.shm_dir}\n"
                f"请先以图形模式启动仿真: ./run.sh -- --remote  (通道 '{self.channel}')")

        # 客户端互斥锁 (协议: flock 持有即占用, 内核退出自动释放)
        self._lock_file = open(os.path.join(self.shm_dir, "client.lock"), "w")
        try:
            fcntl.flock(self._lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            raise RuntimeError(f"通道 '{self.channel}' 已被其他客户端占用 (client.lock)")

        # ---------- 状态缓存 ----------
        self._lock = threading.Lock()
        self._state = None            # 最新有效 state dict
        self._state_mono = 0.0        # 最近有效 state 的单调时刻
        self._session_id = None
        self._publisher_id = None
        self._last_pub = -1           # publication 序号, 辨认重复值/进程重启
        self._seq = 0                 # command 序号
        self._started_wall = time.time()  # 拒绝崩溃遗留的旧 state.json

        # ---------- AimCommand 缓存 ----------
        self._aim = None              # 最近 AimCommand
        self._aim_mono = 0.0

        # ---------- ROS 接口 ----------
        self.gimbal_pub = self.create_publisher(GimbalState, "/gimbal_state", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        if self.ideal_armors:
            self.armors_pub = self.create_publisher(
                Armors, "/detector/armors", qos_profile_sensor_data)
        else:
            self.image_pub = self.create_publisher(
                Image, "/image_raw", qos_profile_sensor_data)
            self.caminfo_pub = self.create_publisher(
                CameraInfo, "/camera_info", qos_profile_sensor_data)
        self.aim_sub = self.create_subscription(
            AimCommand, "/aim_command", self._on_aim, 10)
        self.reset_cli = self.create_client(Trigger, "/tracker/reset")

        # ---------- 线程与定时器 ----------
        self._running = True
        self._image_thread = threading.Thread(
            target=self._image_loop, name="sim_bridge_image", daemon=True)
        if not self.ideal_armors:
            self._image_thread.start()

        self.create_timer(1.0 / 100.0, self._state_tick)   # 状态 100 Hz 轮询
        self.create_timer(1.0 / 100.0, self._command_tick)  # 指令 100 Hz 心跳
        self.create_timer(5.0, self._stats_tick)            # 命中率日志

        mode = "理想角点(绕过检测)" if self.ideal_armors else "真实图像"
        self.get_logger().info(
            f"sim_bridge 就绪: 通道={self.channel} 模式={mode} shm={self.shm_dir}")

    # ==================================================================
    # 状态: state.json -> /gimbal_state + TF
    # ==================================================================
    def _state_tick(self):
        now_m = time.monotonic()
        st = read_json(self.state_path)
        updated = False
        new_session = False
        if (st is not None and st.get("protocol") == PROTOCOL
                and st.get("type") == "state"
                # 拒绝崩溃遗留: 发布墙钟必须接近当前时间
                and float(st.get("wall_unix_sec", 0.0)) >= self._started_wall - 1.0):
            with self._lock:
                old_session, old_pub = self._session_id, self._publisher_id
                publication = int(st.get("publication", 0))
                new_session = (old_session is not None and old_session != self._session_id) or \
                              (old_pub is not None and old_pub != self._publisher_id)
                # 协议语义: publication 变化才算新发布, 单调钟只对新发布计超时
                if publication != self._last_pub or new_session:
                    self._state = st
                    self._state_mono = now_m
                    self._session_id = st.get("session_id")
                    self._publisher_id = st.get("publisher_id")
                    self._last_pub = publication
                    updated = True
                    # 首次连接续号: 同一仿真进程未重置时可从 last_seq+1 继续
                    if old_session is None:
                        last_seq = int(st.get("ipc", {}).get("last_seq", -1))
                        self._seq = last_seq + 1 if last_seq >= 0 else 0

            if new_session:
                self.get_logger().warn(
                    f"session/publisher 变化 ({old_session} -> {self._session_id}), "
                    f"序号归零并重置 tracker")
                with self._lock:
                    self._seq = 0
                self._reset_tracker()

            # 理想角点是"观测", 频率跟仿真更新一致, 不做平滑重发
            if updated and self.ideal_armors and not st.get("paused", False):
                self._ideal_armors_tick(st)

        # 稳定重发: 仿真渲染慢(如 llvmpipe)时 state 更新稀疏抖动,
        # 若直接透传会触发下游 fire_control 的 100ms 失联判定;
        # 这里按定时器频率(100Hz)平滑转发最新状态, 上游更新率不再传导到下游.
        # 真失联(无新 publication 超过 state_timeout)时停止转发, 失联停火仍然生效.
        with self._lock:
            cached = self._state
            fresh = cached is not None and (now_m - self._state_mono) <= self.state_timeout
        if fresh:
            self._publish_gimbal(cached)
        elif self._state_mono > 0:
            self.get_logger().warning(
                "state.json 失联, 停止转发 gimbal_state", throttle_duration_sec=2.0)

    def _publish_gimbal(self, st: dict):
        gimbal = st.get("gimbal", {})
        weapon = st.get("weapon", {})
        appearance = st.get("appearance", {})

        msg = GimbalState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.yaw = float(gimbal.get("yaw", 0.0))
        msg.pitch = float(gimbal.get("pitch", 0.0))
        # sim 无横滚 (R = Rz(yaw)*Ry(pitch)), roll 恒 0
        msg.roll = 0.0
        msg.bullet_speed = float(weapon.get("speed", 0.0))
        # detect_color: 0=红 1=蓝 (敌方颜色). sim 的 appearance.team 即靶车(敌方)颜色
        if self.detect_color_param in (0, 1):
            msg.detect_color = self.detect_color_param
        else:
            msg.detect_color = 0 if appearance.get("team", "red") == "red" else 1
        msg.control_mode = self.control_mode
        msg.shoot_ready = True  # 仿真无摩擦轮概念, 恒就绪
        self.gimbal_pub.publish(msg)

        # TF odom -> gimbal_link: 平移 gimbal.origin, 旋转 quaternion_wxyz
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "gimbal_link"
        origin = gimbal.get("origin", [0.0, 0.0, 0.0])
        tf.transform.translation.x = float(origin[0])
        tf.transform.translation.y = float(origin[1])
        tf.transform.translation.z = float(origin[2])
        q = gimbal.get("quaternion_wxyz", [1.0, 0.0, 0.0, 0.0])  # [w,x,y,z]
        tf.transform.rotation.w = float(q[0])
        tf.transform.rotation.x = float(q[1])
        tf.transform.rotation.y = float(q[2])
        tf.transform.rotation.z = float(q[3])
        self.tf_broadcaster.sendTransform(tf)

    def _reset_tracker(self):
        if not self.reset_cli.service_is_ready():
            self.get_logger().warn("/tracker/reset 服务未就绪, 跳过重置")
            return
        self.reset_cli.call_async(Trigger.Request())

    # ==================================================================
    # 指令: /aim_command -> command.json (100 Hz 心跳)
    # ==================================================================
    def _on_aim(self, msg: AimCommand):
        with self._lock:
            self._aim = msg
            self._aim_mono = time.monotonic()

    def _command_tick(self):
        now_m = time.monotonic()
        with self._lock:
            st = self._state
            if st is None or now_m - self._state_mono > self.state_timeout:
                return  # state 失联: 不发指令, 让仿真看门狗自行停火(正确失效)
            if st.get("paused", False):
                return  # 暂停期间指令被拒且不积累, 不发
            session = self._session_id
            publisher = self._publisher_id
            gimbal_yaw = float(st.get("gimbal", {}).get("yaw", 0.0))
            gimbal_pitch = float(st.get("gimbal", {}).get("pitch", 0.0))
            seq = self._seq
            self._seq += 1
            aim = self._aim
            aim_fresh = aim is not None and (now_m - self._aim_mono) <= self.aim_timeout

        if aim_fresh:
            cmd = {
                "protocol": PROTOCOL, "type": "command",
                "session_id": session, "publisher_id": publisher,
                "seq": seq,
                "control": True,
                "fire": bool(aim.shoot),
                "yaw": float(aim.yaw), "pitch": float(aim.pitch),
                "yaw_vel": float(aim.yaw_speed),
                "pitch_vel": float(aim.pitch_speed),
            }
        else:
            # 尚无/超时 AimCommand: 不接管云台, 只维持会话心跳, 强制停火
            cmd = {
                "protocol": PROTOCOL, "type": "command",
                "session_id": session, "publisher_id": publisher,
                "seq": seq,
                "control": False, "fire": False,
                "yaw": gimbal_yaw, "pitch": gimbal_pitch,
            }
        atomic_write_json(self.command_path, cmd)

    # ==================================================================
    # 图像: request/frame 握手 -> /image_raw + /camera_info
    # ==================================================================
    def _image_loop(self):
        req_count = 0
        period = 1.0 / self.image_rate if self.image_rate > 0 else 0.0
        while self._running and rclpy.ok():
            t0 = time.monotonic()
            with self._lock:
                publisher = self._publisher_id
                paused = bool(self._state and self._state.get("paused", False))
            if publisher is None or paused:
                time.sleep(0.05)
                continue

            # 1) 发请求 (request_id 仅限字母数字下划线连字符, 1-80 位)
            req_count += 1
            request_id = f"simbridge-{req_count:06d}"
            atomic_write_json(self.request_path, {
                "publisher_id": publisher, "request_id": request_id})

            # 2) 等待 frame.json 与请求匹配
            fj = None
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                cand = read_json(self.frame_path)
                if (cand is not None
                        and cand.get("publisher_id") == publisher
                        and cand.get("request_id") == request_id):
                    fj = cand
                    break
                time.sleep(0.004)
            if fj is None:
                self.get_logger().warning("等待 frame.json 超时", throttle_duration_sec=2.0)
                continue

            # 3) 读原始像素并校验大小 (协议: 校验后再发下一请求)
            frame_file = os.path.join(self.shm_dir, fj.get("frame_file", ""))
            cam = fj.get("camera", {})
            width, height = int(cam.get("width", 0)), int(cam.get("height", 0))
            encoding = fj.get("encoding", "rgb8")
            channels = 3 if encoding == "rgb8" else 4
            expect_bytes = width * height * channels
            if int(fj.get("image_bytes", -1)) != expect_bytes or width <= 0:
                self.get_logger().error("frame.json 尺寸/字节数异常, 丢弃")
                continue
            try:
                with open(frame_file, "rb") as f:
                    buf = f.read(expect_bytes + 1)
            except OSError:
                continue
            if len(buf) != expect_bytes:
                self.get_logger().error("raw 字节数不符, 丢弃", throttle_duration_sec=2.0)
                continue
            try:
                os.remove(frame_file)  # 复制完即删, 不积压
            except OSError:
                pass

            arr = np.frombuffer(buf[:expect_bytes], dtype=np.uint8).reshape(
                height, width, channels)
            bgr = np.ascontiguousarray(arr[:, :, :3][:, :, ::-1])  # RGB(A) -> BGR

            stamp = self.get_clock().now().to_msg()

            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = "camera_optical_frame"
            img.height, img.width = height, width
            img.encoding = "bgr8"
            img.step = width * 3
            img.data = bgr.tobytes()

            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = "camera_optical_frame"
            info.height, info.width = height, width
            k = cam.get("K", [0.0] * 9)  # 3x3 行优先
            info.k = [float(v) for v in k]
            info.p = [float(k[0]), 0.0, float(k[2]), 0.0,
                      0.0, float(k[4]), float(k[5]), 0.0,
                      0.0, 0.0, 1.0, 0.0]
            info.d = [float(v) for v in cam.get("distortion", [0.0] * 5)]
            info.distortion_model = "plumb_bob"
            try:
                self.image_pub.publish(img)
                self.caminfo_pub.publish(info)
            except Exception:
                break  # 节点正在销毁, 退出图像线程

            if period > 0:
                dt = period - (time.monotonic() - t0)
                if dt > 0:
                    time.sleep(dt)

    # ==================================================================
    # 理想角点模式: state.camera.armors -> /detector/armors (PnP)
    # ==================================================================
    def _ideal_armors_tick(self, st: dict):
        if self.ideal_from_truth:
            self._truth_armors_tick(st)
            return
        cam = st.get("camera", {})
        appearance = st.get("appearance", {})
        k = np.asarray(cam.get("K", [0.0] * 9), dtype=np.float64).reshape(3, 3)
        dist = np.zeros((5, 1))
        if k[0, 0] <= 0:
            return

        number = ROBOT_TO_NUMBER.get(appearance.get("robot", ""), 0)
        color = 1 if appearance.get("team", "red") == "red" else 0  # Armor.color: 0=蓝 1=红

        msg = Armors()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        cx, cy = float(k[0, 2]), float(k[1, 2])
        for obs in cam.get("armors", []) or []:
            corners = np.asarray(obs.get("corners", []), dtype=np.float64).reshape(4, 2)
            ok, rvec, tvec = cv2.solvePnP(
                _MODEL_POINTS, corners, k, dist, flags=cv2.SOLVEPNP_IPPE)
            if not ok:
                continue
            a = Armor()
            a.number = number
            a.type = 0          # sim 默认小装甲 (灯条 135x56)
            a.color = color
            a.light_loss = False
            qx, qy, qz, qw = rotvec_to_quat(rvec)
            a.pose.position.x = float(tvec[0])
            a.pose.position.y = float(tvec[1])
            a.pose.position.z = float(tvec[2])
            a.pose.orientation.x = qx
            a.pose.orientation.y = qy
            a.pose.orientation.z = qz
            a.pose.orientation.w = qw
            center = corners.mean(axis=0)
            a.distance_to_image_center = float(
                math.hypot(center[0] - cx, center[1] - cy))
            msg.armors.append(a)
        self.armors_pub.publish(msg)

    def _truth_armors_tick(self, st: dict):
        """真值观测模式 (rm_aim_sim 验证模式 3): 由 state.truth 直接生成装甲位姿.

        不受命中灭灯影响 (truth.armors 恒输出), 60Hz 完整观测 —— 专用于
        验证跟踪/预测/火控的逻辑与调参, 排除"命中→灭灯→观测丢失"的干扰.
        不能用于评估检测效果. 位姿构造: 世界系真值 → 相机光学系,
        姿态四元数的 z 轴 = 装甲外法向 (与 tracker 的 yaw 提取约定一致).
        """
        cam = st.get("camera", {})
        health = st.get("health", {})
        appearance = st.get("appearance", {})
        if not health.get("alive", True):
            return
        k = np.asarray(cam.get("K", [0.0] * 9), dtype=np.float64).reshape(3, 3)
        if k[0, 0] <= 0:
            return

        # 相机位姿: origin + yaw/pitch (随云台), R_world_gimbal = Rz(yaw)·Ry(pitch)
        o = np.asarray(cam.get("origin", [0.0, 0.0, 0.0]), dtype=np.float64)
        yaw = float(cam.get("yaw", 0.0))
        pitch = float(cam.get("pitch", 0.0))
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        cp_, sp_ = math.cos(pitch), math.sin(pitch)
        rz = np.array([[cy_, -sy_, 0.0], [sy_, cy_, 0.0], [0.0, 0.0, 1.0]])
        ry = np.array([[cp_, 0.0, sp_], [0.0, 1.0, 0.0], [-sp_, 0.0, cp_]])
        r_wg = rz @ ry
        r_go = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        r_wo = r_wg @ r_go  # world -> optical
        r_ow = r_wo.T

        number = ROBOT_TO_NUMBER.get(appearance.get("robot", ""), 0)
        color = 1 if appearance.get("team", "red") == "red" else 0

        msg = Armors()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        cx, cy2 = float(k[0, 2]), float(k[1, 2])
        for armor in st.get("truth", {}).get("armors", []) or []:
            c = np.asarray(armor.get("center", [0, 0, 0]), dtype=np.float64)
            n = np.asarray(armor.get("normal", [0, 0, 0]), dtype=np.float64)
            nn = np.linalg.norm(n)
            if nn < 1e-6:
                continue
            n /= nn
            # 背对相机的装甲不可见
            if float(np.dot(n, o - c)) <= 0.0:
                continue
            cp = r_ow @ (c - o)
            if cp[2] <= 0.1:
                continue
            n_p = r_ow @ n

            # 旋转矩阵: z 轴 = 装甲外法向 (tracker 约定: yaw = atan2(-n_y,-n_x))
            z = n_p / max(np.linalg.norm(n_p), 1e-9)
            helper = np.array([0.0, 1.0, 0.0])
            x = np.cross(helper, z)
            if np.linalg.norm(x) < 1e-6:
                x = np.cross(np.array([1.0, 0.0, 0.0]), z)
            x /= max(np.linalg.norm(x), 1e-9)
            y = np.cross(z, x)
            rot = np.column_stack([x, y, z])
            rvec, _ = cv2.Rodrigues(rot)
            qx, qy, qz, qw = rotvec_to_quat(rvec)

            a = Armor()
            a.number = number
            a.type = 0
            a.color = color
            a.light_loss = False
            a.pose.position.x = float(cp[0])
            a.pose.position.y = float(cp[1])
            a.pose.position.z = float(cp[2])
            a.pose.orientation.x = qx
            a.pose.orientation.y = qy
            a.pose.orientation.z = qz
            a.pose.orientation.w = qw
            u = k[0, 0] * cp[0] / cp[2] + cx
            v = k[1, 1] * cp[1] / cp[2] + cy2
            a.distance_to_image_center = float(math.hypot(u - cx, v - cy2))
            msg.armors.append(a)
        self.armors_pub.publish(msg)

    # ==================================================================
    # 调参用: 每 5 s 打印仿真统计 (命中率闭环验证的核心指标)
    # ==================================================================
    def _stats_tick(self):
        with self._lock:
            st = self._state
        if not st:
            return
        s = st.get("stats", {})
        self.get_logger().info(
            f"[sim] t={st.get('sim_time', 0):.1f}s hit_rate={s.get('hit_rate', 0):.2f} "
            f"hit={s.get('hit', 0)} fired={s.get('fired', 0)} "
            f"resolved={s.get('resolved', 0)} first_hit={s.get('first_hit_time', -1)}")

    # ==================================================================
    def destroy_node(self):
        self._running = False
        # 尽力清理, 避免残留指令/请求影响下次连接
        for p in (self.command_path, self.request_path):
            try:
                os.remove(p)
            except OSError:
                pass
        try:
            fcntl.flock(self._lock_file, fcntl.LOCK_UN)
            self._lock_file.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = SimBridgeNode()
    except RuntimeError as e:
        print(f"[sim_bridge] 启动失败: {e}")
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
