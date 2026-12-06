"""Survivor detection by colour (no ROS). The simulated survivors are bright orange.

Works on a BGR image (OpenCV order). Returns a list of (u, v, area) blob centroids.
Hue in OpenCV runs 0..180, so orange (about 24 degrees) is about 12.
"""
import numpy as np
import cv2


DEFAULTS = dict(h_lo=5, h_hi=22, s_min=120, v_min=90, min_area=30, max_area=60000)


def ros_image_to_bgr(height, width, step, encoding, data):
    """sensor_msgs/Image fields -> BGR numpy array, or None for unsupported encodings."""
    if encoding not in ('rgb8', 'bgr8', 'mono8'):
        return None
    ch = 1 if encoding == 'mono8' else 3
    rows = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)
    img = rows[:, :width * ch].reshape(height, width, ch)
    if encoding == 'rgb8':
        img = img[:, :, ::-1]
    elif encoding == 'mono8':
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return np.ascontiguousarray(img)


def orange_mask(bgr, h_lo, h_hi, s_min, v_min):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (int(h_lo), int(s_min), int(v_min)), (int(h_hi), 255, 255))
    k = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=2)
    return mask


def find_blobs(bgr, h_lo=5, h_hi=22, s_min=120, v_min=90, min_area=30, max_area=60000):
    mask = orange_mask(bgr, h_lo, h_hi, s_min, v_min)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area > max_area:
            continue
        m = cv2.moments(c)
        if m['m00'] <= 0:
            continue
        out.append((m['m10'] / m['m00'], m['m01'] / m['m00'], float(area)))
    return out


def annotate(bgr, blobs):
    img = bgr.copy()
    for u, v, a in blobs:
        r = max(8, int((a ** 0.5)))
        cv2.circle(img, (int(u), int(v)), r, (0, 255, 255), 2)
        cv2.putText(img, f'{int(a)}', (int(u) + r, int(v)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (0, 255, 255), 1)
    return img
