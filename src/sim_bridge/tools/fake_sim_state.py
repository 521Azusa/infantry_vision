#!/usr/bin/env python3
"""假仿真 state.json 发布器, 用于验证 sim_bridge 的平滑转发行为.
用法: python3 fake_sim_state.py [channel] [state_hz]
按指定频率更新 state.json (模拟 llvmpipe 下低频抖动的仿真发布),
不提供图像/不消费指令, 只测 /gimbal_state 转发频率与失联停发.
"""
import json
import math
import os
import sys
import time

channel = sys.argv[1] if len(sys.argv) > 1 else "bridgetest"
hz = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0
d = f"/dev/shm/rm_aim_sim_{channel}"
os.makedirs(d, exist_ok=True)

pub = 0
t0 = time.time()
while True:
    now = time.time()
    t = now - t0
    st = {
        "protocol": "rm_aim_sim/2", "type": "state",
        "session_id": "fakesession", "publisher_id": "fakepub",
        "publication": pub,
        "sim_time": t, "tick": int(t * 240), "paused": False,
        "wall_unix_sec": now,
        "gimbal": {
            "yaw": 0.1 * math.sin(t), "pitch": 0.02 * math.sin(0.5 * t),
            "yaw_vel": 0.1 * math.cos(t), "pitch_vel": 0.0,
            "origin": [0.0, 0.0, 0.65],
            "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
        },
        "weapon": {"speed": 23.0, "rate": 10.0, "delay": 0.015,
                   "barrel_length": 0.22, "gravity": 9.7833, "damage": 20},
        "appearance": {"robot": "infantry_3", "team": "blue"},
        "ipc": {"enabled": True, "status": "ok", "last_seq": -1,
                "received": 0, "rejected": 0},
    }
    tmp = os.path.join(d, "state.json.tmp")
    with open(tmp, "w") as f:
        json.dump(st, f)
    os.replace(tmp, os.path.join(d, "state.json"))
    pub += 1
    print(f"[fake] publication={pub} t={t:.1f}s", flush=True)
    time.sleep(1.0 / hz)
