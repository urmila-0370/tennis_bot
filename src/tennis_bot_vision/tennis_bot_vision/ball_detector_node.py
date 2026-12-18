"""ROS 2 node that wraps detection.py.

Subscribes: /camera/image_raw, /camera/camera_info
Publishes:  /detected_balls (PointStamped, camera frame), /vision/debug_image
"""
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from tennis_bot_vision.detection import (detect_balls, draw_detections, estimate_distance,
                                         pixel_to_camera_point)


class BallDetectorNode(Node):
    def __init__(self):
        super().__init__("ball_detector")
        self.bridge = CvBridge()
        self.camera_info = None
        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 10)
        self.create_subscription(Image, "/camera/image_raw", self.on_image, 10)
        self.ball_pub = self.create_publisher(PointStamped, "/detected_balls", 10)
        self.debug_pub = self.create_publisher(Image, "/vision/debug_image", 10)

    def on_info(self, msg):
        self.camera_info = msg

    def on_image(self, msg):
        if self.camera_info is None:
            return                      # can't do anything until we know the focal length
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        balls = detect_balls(frame)
        for px, py, r in balls:
            d = estimate_distance(r, self.camera_info.k[0])
            x, y, z = pixel_to_camera_point(px, py, d, self.camera_info)
            out = PointStamped()
            out.header = msg.header     # frame_id is the camera's frame
            out.point.x, out.point.y, out.point.z = x, y, z
            self.ball_pub.publish(out)
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(draw_detections(frame, balls), "bgr8"))


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(BallDetectorNode())
    rclpy.shutdown()
