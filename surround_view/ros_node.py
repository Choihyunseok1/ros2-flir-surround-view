from __future__ import annotations

import sys

from .calibration import CalibrationError, load_calibration
from .composer import SurroundComposer
from .config import load_config


def main(args=None) -> None:
    try:
        import message_filters
        import rclpy
        from cv_bridge import CvBridge
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
    except ImportError as error:
        print(
            "ROS2 dependencies are unavailable. Source ROS2 Humble and install "
            "ros-humble-cv-bridge and ros-humble-message-filters.\n" + str(error),
            file=sys.stderr,
        )
        raise SystemExit(2) from error

    class SurroundViewNode(Node):
        def __init__(self):
            super().__init__("surround_view")
            self.declare_parameter("config", "")
            config_path = self.get_parameter("config").get_parameter_value().string_value
            if not config_path:
                raise CalibrationError("the 'config' parameter is required")
            self.config = load_config(config_path)
            calibration = load_calibration(self.config.calibration_file)
            self.composer = SurroundComposer(self.config, calibration)
            self.bridge = CvBridge()
            self.publisher = self.create_publisher(
                Image, self.config.output.topic, qos_profile_sensor_data
            )
            self.subscribers = [
                message_filters.Subscriber(
                    self, Image, camera.topic, qos_profile=qos_profile_sensor_data
                )
                for camera in self.config.cameras
            ]
            self.synchronizer = message_filters.ApproximateTimeSynchronizer(
                self.subscribers, queue_size=8, slop=0.12
            )
            self.synchronizer.registerCallback(self.on_images)
            self.get_logger().info(
                f"Ready: {len(self.config.cameras)} cameras -> {self.config.output.topic}"
            )

        def on_images(self, *messages):
            try:
                images = {
                    camera.name: self.bridge.imgmsg_to_cv2(message, "bgr8")
                    for camera, message in zip(self.config.cameras, messages)
                }
                composed = self.composer.compose(images)
                output_message = self.bridge.cv2_to_imgmsg(composed, "bgr8")
                output_message.header = messages[0].header
                output_message.header.frame_id = self.config.output.frame_id
                self.publisher.publish(output_message)
            except Exception as error:  # keep a live class demo running after one bad frame
                self.get_logger().error(f"Failed to compose synchronized images: {error}")

    rclpy.init(args=args)
    try:
        node = SurroundViewNode()
        rclpy.spin(node)
    except (CalibrationError, ValueError, KeyError, OSError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        raise SystemExit(2) from error
    finally:
        if "node" in locals():
            node.destroy_node()
        rclpy.shutdown()
