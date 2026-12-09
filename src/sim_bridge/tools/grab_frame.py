#!/usr/bin/env python3
"""抓取一帧话题图像存 PNG, 用于调试: python3 grab_frame.py <topic> <out.png> [wait_sec]"""
import sys

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

topic = sys.argv[1] if len(sys.argv) > 1 else "/image_raw"
out = sys.argv[2] if len(sys.argv) > 2 else "/tmp/grab.png"
wait = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0

rclpy.init()
node = Node("grab_frame")
got = []


def cb(msg: Image):
    if got:
        return
    enc = msg.encoding
    arr = None
    if enc in ("bgr8", "rgb8"):
        import numpy as np
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if enc == "rgb8":
            arr = arr[:, :, ::-1]
    if arr is not None:
        cv2.imwrite(out, arr)
        got.append(True)
        print(f"saved {out} {msg.width}x{msg.height} enc={enc}")


node.create_subscription(Image, topic, cb, qos_profile_sensor_data)
t0 = node.get_clock().now()
while rclpy.ok() and not got:
    rclpy.spin_once(node, timeout_sec=0.5)
    if (node.get_clock().now() - t0).nanoseconds * 1e-9 > wait:
        print("timeout")
        break
node.destroy_node()
rclpy.shutdown()
