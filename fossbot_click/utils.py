import cv2
import numpy as np

_CHANNELS = {'mono8': 1, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4,
             'yuv422_yuy2': 2}


def image_to_bgr(msg):
    """sensor_msgs/Image -> numpy BGR (None dla nieobslugiwanego kodowania)."""
    ch = _CHANNELS.get(msg.encoding)
    if ch is None:
        return None
    raw = np.asarray(msg.data, dtype=np.uint8)
    img = raw.reshape(msg.height, msg.step)[:, : msg.width * ch]
    img = img.reshape(msg.height, msg.width, ch)
    enc = msg.encoding
    if enc == 'bgr8':
        return img.copy()
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
