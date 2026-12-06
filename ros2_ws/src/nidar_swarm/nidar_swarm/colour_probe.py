#!/usr/bin/env python3
"""Colour probe: grab one camera frame and check the detector's colour thresholds on it.

  ros2 run nidar_swarm colour_probe --ros-args -r __ns:=/uav1

Fly the drone over a survivor first (or hover low over one). Saves the frame and the
mask to /tmp/<ns>_frame.png and /tmp/<ns>_mask.png, prints the blobs found with the
current thresholds and the hue/saturation/value range of the most orange pixels, so the
detector parameters (h_lo h_hi s_min v_min) can be set from real numbers.
"""
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nidar_swarm import vision


class ColourProbe(Node):
    def __init__(self):
        super().__init__('colour_probe')
        for k, v in vision.DEFAULTS.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in vision.DEFAULTS}
        self.done = False
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info('waiting for one image on camera/image_raw ...')

    def on_image(self, msg):
        if self.done:
            return
        img = vision.ros_image_to_bgr(msg.height, msg.width, msg.step, msg.encoding, msg.data)
        if img is None:
            self.get_logger().error(f'unsupported encoding {msg.encoding}')
            self.done = True
            return
        ns = self.get_namespace().strip('/') or 'cam'
        cv2.imwrite(f'/tmp/{ns}_frame.png', img)
        mask = vision.orange_mask(img, self.cfg['h_lo'], self.cfg['h_hi'],
                                  self.cfg['s_min'], self.cfg['v_min'])
        cv2.imwrite(f'/tmp/{ns}_mask.png', mask)
        blobs = vision.find_blobs(img, **self.cfg)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(int)
        # "orange-ish": red-to-yellow hue, well saturated and bright
        sel = hsv[((hsv[:, 0] <= 30) | (hsv[:, 0] >= 170)) & (hsv[:, 1] > 80) & (hsv[:, 2] > 80)]
        lines = [f'image {msg.width}x{msg.height} {msg.encoding}, saved /tmp/{ns}_frame.png',
                 f'thresholds {self.cfg}',
                 f'mask pixels {int(np.count_nonzero(mask))}, blobs {len(blobs)}: '
                 + ', '.join(f'({u:.0f},{v:.0f}) {a:.0f}px' for u, v, a in blobs)]
        if len(sel):
            h = sel[:, 0]
            lines.append(f'{len(sel)} red/orange pixels: hue 5%-95% {np.percentile(h, 5):.0f}..'
                         f'{np.percentile(h, 95):.0f}, saturation min {sel[:, 1].min()}, '
                         f'value min {sel[:, 2].min()}  (red fences sit near hue 0 or 175)')
        else:
            lines.append('no red/orange pixels in this frame: fly over a survivor and run again')
        self.get_logger().info('\n'.join(lines))
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = ColourProbe()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
