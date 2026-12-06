#!/usr/bin/env python3
"""Detector (per drone): finds orange survivors in the downward camera image.

Run inside the drone's namespace. Names are relative.
  subscribes  camera/image_raw       (sensor_msgs/Image, best effort)
  publishes   detector/blobs         (Blobs) pixel centroids, stamped with the receive time
              detector/annotated     (CompressedImage) the image with circles, if 'annotate'
Parameters: max_fps, annotate, and the colour thresholds h_lo h_hi s_min v_min
(OpenCV hue 0..180), min_area max_area (pixels).
Colour thresholding only works for the simulated orange survivors; a trained person
detector replaces vision.find_blobs later without changing the interfaces.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CompressedImage
from nidar_interfaces.msg import Blobs
from nidar_swarm import vision


class Detector(Node):
    def __init__(self):
        super().__init__('detector')
        self.declare_parameter('max_fps', 5.0)
        self.declare_parameter('annotate', True)
        for k, v in vision.DEFAULTS.items():
            self.declare_parameter(k, v)
        self.min_period = 1.0 / float(self.get_parameter('max_fps').value)
        self.annotate = bool(self.get_parameter('annotate').value)
        self.cfg = {k: self.get_parameter(k).value for k in vision.DEFAULTS}
        self.last = 0.0
        self.frames = 0
        self.found = 0
        self.warned = False

        self.create_subscription(Image, 'camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Blobs, 'detector/blobs', 10)
        self.ann_pub = self.create_publisher(CompressedImage, 'detector/annotated',
                                             qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'detector ready, thresholds {self.cfg}')

    def on_image(self, msg):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t - self.last < self.min_period:
            return
        self.last = t
        img = vision.ros_image_to_bgr(msg.height, msg.width, msg.step, msg.encoding, msg.data)
        if img is None:
            if not self.warned:
                self.get_logger().warn(f'unsupported encoding {msg.encoding}')
                self.warned = True
            return
        blobs = vision.find_blobs(img, **self.cfg)
        self.frames += 1
        self.found += len(blobs)

        out = Blobs()
        out.header.stamp = now.to_msg()
        out.header.frame_id = msg.header.frame_id
        out.width = int(msg.width)
        out.height = int(msg.height)
        out.u = [float(b[0]) for b in blobs]
        out.v = [float(b[1]) for b in blobs]
        out.area = [float(b[2]) for b in blobs]
        self.pub.publish(out)

        if self.annotate:
            import cv2
            ok, buf = cv2.imencode('.jpg', vision.annotate(img, blobs),
                                   [int(cv2.IMWRITE_JPEG_QUALITY), 60])
            if ok:
                c = CompressedImage()
                c.header = msg.header
                c.format = 'jpeg'
                c.data = buf.tobytes()
                self.ann_pub.publish(c)

    def report(self):
        self.get_logger().info(f'{self.frames} frames checked in 10 s, {self.found} blobs')
        self.frames = 0
        self.found = 0


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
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
