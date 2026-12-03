"""Read-only Highbay visual audit. Save a lane debug frame every metre near the stop line."""
import argparse
import json
import math
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    geometry = json.loads((args.run_dir / "scoring_geometry.json").read_text())
    line = geometry["stop_line_x"]
    out = args.run_dir / "lane_audit"
    out.mkdir(exist_ok=True)
    rclpy.init()
    node = Node("m4_read_only_lane_audit")
    bridge = CvBridge()
    pose = []
    saved = set()

    def odom(message):
        pose[:] = [message.pose.pose.position.x, stamp(message.header)]

    def capture(message):
        if not pose or abs(stamp(message.header) - pose[1]) > .12:
            return
        cell = math.floor(pose[0] - line)
        if cell in saved or not -13 <= cell <= 2:
            return
        image = bridge.imgmsg_to_cv2(message, "bgr8")
        name = f"lane_x{pose[0]:.2f}_t{stamp(message.header):.3f}.jpg"
        if cv2.imwrite(str(out / name), image):
            saved.add(cell)

    node.create_subscription(Odometry, "/odom", odom, qos_profile_sensor_data)
    node.create_subscription(Image, "/sly/lane/debug_image", capture, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 420
        while rclpy.ok() and time.monotonic() < deadline and not (args.run_dir / "acceptance.json").exists():
            rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

