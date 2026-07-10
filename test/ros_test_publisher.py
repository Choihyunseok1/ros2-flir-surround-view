"""Manual integration fixture: publish configured image files on their ROS topics."""

from __future__ import annotations

import argparse
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from surround_view.config import load_config


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--duration", type=float, default=8.0)
    args = parser.parse_args()
    config = load_config(args.config)
    images = {camera.name: cv2.imread(str(camera.path)) for camera in config.cameras}
    if any(image is None for image in images.values()):
        raise RuntimeError("fixture source image missing")

    rclpy.init()
    node = rclpy.create_node("surround_view_test_publisher")
    bridge = CvBridge()
    publishers = {
        camera.name: node.create_publisher(Image, camera.topic, qos_profile_sensor_data)
        for camera in config.cameras
    }
    deadline = time.monotonic() + args.duration
    try:
        while time.monotonic() < deadline:
            stamp = node.get_clock().now().to_msg()
            for camera in config.cameras:
                message = bridge.cv2_to_imgmsg(images[camera.name], "bgr8")
                message.header.stamp = stamp
                message.header.frame_id = camera.name
                publishers[camera.name].publish(message)
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.04)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
