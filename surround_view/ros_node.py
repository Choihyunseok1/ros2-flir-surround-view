from __future__ import annotations

import sys
import time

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
            self.frame_count = 0
            self.error_count = 0
            self.last_watchdog_count = 0
            self.started_at = time.monotonic()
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
                self.subscribers,
                queue_size=self.config.runtime.queue_size,
                slop=self.config.runtime.sync_slop_sec,
            )
            self.synchronizer.registerCallback(self.on_images)
            self.watchdog = self.create_timer(3.0, self.check_stream_health)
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
                self.frame_count += 1
                if self.frame_count == 1:
                    elapsed = (time.monotonic() - self.started_at) * 1000.0
                    cache_mib = self.composer.cache_memory_bytes / (1024 * 1024)
                    self.get_logger().info(
                        f"First BEV published in {elapsed:.0f} ms; remap cache {cache_mib:.1f} MiB"
                    )
            except Exception as error:  # keep a live class demo running after one bad frame
                self.error_count += 1
                if self.error_count == 1 or self.error_count % 30 == 0:
                    self.get_logger().error(
                        "BEV compose failed: "
                        + str(error)
                        + " | Check image encoding/resolution and run surround-doctor."
                    )

        def check_stream_health(self):
            if self.frame_count == self.last_watchdog_count:
                if self.frame_count == 0:
                    topics = ", ".join(camera.topic for camera in self.config.cameras)
                    self.get_logger().error(
                        "No synchronized BEV frame received in 3 s. "
                        "Run '1. 카메라 촬영' or surround-doctor --ros; check missing topics and "
                        f"timestamp spread <= {self.config.runtime.sync_slop_sec:.3f} s. Topics: {topics}"
                    )
                else:
                    self.get_logger().warn(
                        "BEV stream stalled for 3 s. Check FLIR publishers and timestamps."
                    )
            self.last_watchdog_count = self.frame_count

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
