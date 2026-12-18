from types import SimpleNamespace

import cv2
import numpy as np

from tennis_bot_vision.detection import (detect_balls, draw_detections, estimate_distance,
                                         make_mask, pixel_to_camera_point)

CAMERA_INFO = SimpleNamespace(k=[500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0])


def fake_image_with_ball(cx=200, cy=150, r=20):
    img = np.full((300, 400, 3), (60, 120, 60), np.uint8)       # green court, in BGR
    cv2.circle(img, (cx, cy), r, (40, 230, 200), -1)            # yellow-green ball, in BGR
    return img


def test_mask_marks_the_ball():
    mask = make_mask(fake_image_with_ball(), (25, 80, 80), (45, 255, 255))
    assert mask[150, 200] == 255 and mask[10, 10] == 0


def test_finds_one_ball():
    balls = detect_balls(fake_image_with_ball())
    assert len(balls) == 1
    px, py, r = balls[0]
    assert abs(px - 200) < 3 and abs(py - 150) < 3 and abs(r - 20) < 3


def test_no_ball():
    assert detect_balls(np.full((300, 400, 3), (60, 120, 60), np.uint8)) == []


def test_distance_gets_smaller_when_ball_is_bigger():
    assert estimate_distance(40, 500) < estimate_distance(20, 500)


def test_ball_in_image_center_is_straight_ahead():
    x, y, z = pixel_to_camera_point(320, 240, 1.0, CAMERA_INFO)
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and z == 1.0


def test_ball_right_of_center_has_positive_x():
    x, _, _ = pixel_to_camera_point(420, 240, 1.0, CAMERA_INFO)
    assert x > 0


def test_draw_returns_copy_same_size():
    img = fake_image_with_ball()
    out = draw_detections(img, detect_balls(img))
    assert out.shape == img.shape and out is not img