"""Ball detection functions. OWNER: Urmila.

Just OpenCV and numpy, no ROS in here, so we can test it on saved pictures.
"""
import math

import cv2
import numpy as np

# yellow-green range for the tennis ball in OpenCV HSV (hue only goes 0-179).
# use tools/hsv_tuner.py to change these if it misses the ball
HSV_LOWER = (25, 100, 80)
HSV_UPPER = (45, 255, 255)


def make_mask(image_bgr, hsv_lower, hsv_upper):
    """Black and white mask, white where the color is in the ball range."""
    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(hsv_lower), np.array(hsv_upper))
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)    # gets rid of tiny dots
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)   # fills in small holes
    return mask


def detect_balls(image_bgr, min_radius_px=4, min_circularity=0.6):
    """Find the balls in an image, returns a list of (pixel_x, pixel_y, radius_px).

    Steps: make the mask, find contours, then only keep the ones that are round
    and big enough.
    """
    mask = make_mask(image_bgr, HSV_LOWER, HSV_UPPER)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    balls = []
    for c in contours:
        perimeter = cv2.arcLength(c, True)
        if perimeter == 0:
            continue
        # circularity is 1.0 for a perfect circle and gets smaller for long or bumpy shapes
        circularity = 4 * math.pi * cv2.contourArea(c) / (perimeter ** 2)
        (x, y), r = cv2.minEnclosingCircle(c)
        if r >= min_radius_px and circularity >= min_circularity:
            balls.append((float(x), float(y), float(r)))
    balls.sort(key=lambda b: b[2], reverse=True)   # biggest first since it's the closest
    return balls


def estimate_distance(radius_px, focal_length_px, ball_diameter_m=0.067):
    """How far away the ball is in meters, based on how big it looks (pinhole camera)."""
    return focal_length_px * ball_diameter_m / (2.0 * radius_px)


def pixel_to_camera_point(pixel_x, pixel_y, distance_m, camera_info):
    """Turns a pixel and a distance into an (x, y, z) point in the camera frame.

    Uses fx, fy, cx, cy from the CameraInfo message.
    """
    fx, fy = camera_info.k[0], camera_info.k[4]
    cx, cy = camera_info.k[2], camera_info.k[5]
    ray_x = (pixel_x - cx) / fx    # right
    ray_y = (pixel_y - cy) / fy    # down
    scale = distance_m / math.sqrt(ray_x ** 2 + ray_y ** 2 + 1.0)
    return ray_x * scale, ray_y * scale, scale                # z is forward

def draw_detections(image_bgr, balls):
    """Returns a copy of the image with a circle drawn around each ball."""
    out = image_bgr.copy()
    for px, py, r in balls:
        cv2.circle(out, (int(px), int(py)), int(r), (0, 0, 255), 2)
        cv2.circle(out, (int(px), int(py)), 2, (255, 0, 0), -1)
    return out
