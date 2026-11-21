"""ROS wrapper around detection.py. OWNER: Urmila.

Subscribes: /camera/image_raw, /camera/camera_info
Publishes:  /tennis_balls (PoseArray in the map frame), see docs/interfaces.md
"""
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class BallDetectorNode(Node):
    def __init__(self):
        super().__init__('ball_detector')
        self.camera_info = None
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 10)
        self.balls_pub = self.create_publisher(PoseArray, '/tennis_balls', 10)

    def on_camera_info(self, msg):
        self.camera_info = msg

    def on_image(self, msg):
        # TODO: convert to an OpenCV image (cv_bridge), run detect_balls(), turn each detection
        # into a point with estimate_distance() and pixel_to_camera_point(), transform the points
        # to the map frame (tf2), and publish them.
        out = PoseArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'map'
        self.balls_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = BallDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
