"""Publishes one photo over and over like a camera, so we can test the detector without Gazebo.

    python3 tools/fake_camera.py sample_images/ball1.jpeg
"""
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class FakeCamera(Node):
    def __init__(self, path):
        super().__init__("fake_camera")
        self.bridge = CvBridge()
        self.img = cv2.imread(path)
        h, w = self.img.shape[:2]
        f = 500.0                       # focal length in pixels, just a guess
        self.info = CameraInfo()
        self.info.width, self.info.height = w, h
        self.info.k = [f, 0.0, w / 2, 0.0, f, h / 2, 0.0, 0.0, 1.0]
        self.img_pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 10)
        self.create_timer(0.2, self.tick)

    def tick(self):
        msg = self.bridge.cv2_to_imgmsg(self.img, "bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical_frame"
        self.info.header = msg.header
        self.img_pub.publish(msg)
        self.info_pub.publish(self.info)


def main():
    rclpy.init()
    rclpy.spin(FakeCamera(sys.argv[1]))


if __name__ == "__main__":
    main()
