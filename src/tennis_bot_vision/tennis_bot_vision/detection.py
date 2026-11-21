"""Ball detection functions. OWNER: Urmila.

Plain OpenCV/numpy, no ROS in here, so they can be tried on saved images.
"""


def make_mask(image_bgr, hsv_lower, hsv_upper):
    """Return a black/white mask of the pixels whose color is in the tennis-ball range."""
    raise NotImplementedError


def detect_balls(image_bgr):
    """Find balls in the image. Return a list of (pixel_x, pixel_y, radius_px).

    Idea: make_mask(), then find contours and keep the round ones of a reasonable size.
    """
    raise NotImplementedError


def estimate_distance(radius_px, focal_length_px, ball_diameter_m=0.067):
    """Distance to a ball in meters, from how big it looks (pinhole camera model)."""
    raise NotImplementedError


def pixel_to_camera_point(pixel_x, pixel_y, distance_m, camera_info):
    """Turn a pixel and a distance into an (x, y, z) point in the camera frame.

    Uses the intrinsics (fx, fy, cx, cy) from the CameraInfo message.
    """
    raise NotImplementedError


def draw_detections(image_bgr, balls):
    """Return a copy of the image with circles drawn around the detected balls."""
    raise NotImplementedError
