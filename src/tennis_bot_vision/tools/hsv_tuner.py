"""Little HSV tuner. Run it on a sample image and move the sliders until only the ball is white.

    python3 tools/hsv_tuner.py sample_images/ball1.jpeg
"""
import sys

import cv2
import numpy as np


def main(path):
    img = cv2.imread(path)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    cv2.namedWindow("tuner")
    # (slider name, max value, starting value)
    for name, mx, start in [("H low", 179, 25), ("S low", 255, 80), ("V low", 255, 80),
                            ("H high", 179, 45), ("S high", 255, 255), ("V high", 255, 255)]:
        cv2.createTrackbar(name, "tuner", start, mx, lambda _: None)
    while True:
        g = lambda n: cv2.getTrackbarPos(n, "tuner")
        mask = cv2.inRange(hsv, np.array([g("H low"), g("S low"), g("V low")]),
                           np.array([g("H high"), g("S high"), g("V high")]))
        cv2.imshow("tuner", np.hstack([img, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))
        if cv2.waitKey(30) == 27:   # Esc closes it
            break


if __name__ == "__main__":
    main(sys.argv[1])
