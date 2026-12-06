#!/usr/bin/env python3
"""Camera relay: compress the raw camera image for the link to the ground station.

Run one per drone inside its namespace (uav1, uav2, ...). Names are relative.
  subscribes  camera/image_raw         (sensor_msgs/Image)
  publishes   camera/image_compressed  (sensor_msgs/CompressedImage, JPEG)
Parameters: max_fps (frames per second sent out), jpeg_quality (1-100)
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage


class CameraRelay(Node):
    def __init__(self):
        super().__init__('camera_relay')
        self.declare_parameter('max_fps', 5.0)
        self.declare_parameter('jpeg_quality', 70)
        self.min_period = 1.0 / float(self.get_parameter('max_fps').value)
        self.quality = int(self.get_parameter('jpeg_quality').value)
        self.last_sent = 0.0
        self.sent = 0
        self.last_bytes = 0
        self.warned = False

        # Camera streams use the sensor-data QoS: best effort, drop frames rather than queue them
        self.create_subscription(Image, 'camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(CompressedImage, 'camera/image_compressed',
                                         qos_profile_sensor_data)
        self.create_timer(5.0, self.report)

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_sent < self.min_period:
            return
        if msg.encoding not in ('rgb8', 'bgr8', 'mono8'):
            if not self.warned:
                self.get_logger().warn(f'unsupported encoding {msg.encoding}')
                self.warned = True
            return

        ch = 1 if msg.encoding == 'mono8' else 3
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = rows[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
        if msg.encoding == 'rgb8':
            img = img[:, :, ::-1]                    # OpenCV expects BGR
        ok, buf = cv2.imencode('.jpg', np.ascontiguousarray(img),
                               [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
        if not ok:
            return

        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        self.pub.publish(out)
        self.last_sent = now
        self.sent += 1
        self.last_bytes = len(out.data)

    def report(self):
        self.get_logger().info(
            f'sent {self.sent} frames in 5 s, last frame {self.last_bytes / 1024:.0f} KB')
        self.sent = 0


def main(args=None):
    rclpy.init(args=args)
    node = CameraRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
