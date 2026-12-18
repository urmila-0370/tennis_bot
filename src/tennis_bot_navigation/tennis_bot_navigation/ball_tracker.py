"""Turns vision's camera-frame detections into ball positions on the map. OWNER: Tasneem.

Subscribes: /detected_balls (geometry_msgs/PointStamped, from tennis_bot_vision)
Publishes:  /tennis_balls   (geometry_msgs/PoseArray, map frame), as in docs/interfaces.md
"""

import math

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


def optical_to_link(x, y, z):
    """Using typical ros body convention (x forward, y left, z up) for camera optical convention (x right, y down, z forward)."""

    return z, -x, -y


class Track:
    def __init__(self, x, y, now):
        self.x = x
        self.y = y
        self.hits = 1
        self.last_seen = now

    def add(self, x, y, now):
        # running average, but newer sightings (taken closer) always count at least 30%
        self.hits += 1
        weight = max(1.0 / self.hits, 0.3)
        self.x += (x - self.x) * weight
        self.y += (y - self.y) * weight
        self.last_seen = now


class BallTracker(Node):
    def __init__(self):
        super().__init__('ball_tracker')

        # parameters (set in config/collector_params.yaml)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('detections_in_optical_convention', True)
        self.declare_parameter('max_detection_range', 4.5)
        self.declare_parameter('ball_height', 0.0335)
        self.declare_parameter('match_distance', 0.4)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('forget_after', 60.0)

        self.map_frame = self.get_parameter('map_frame').value
        self.optical = self.get_parameter('detections_in_optical_convention').value
        self.max_range = self.get_parameter('max_detection_range').value
        self.ball_height = self.get_parameter('ball_height').value
        self.match_distance = self.get_parameter('match_distance').value
        self.min_hits = self.get_parameter('min_hits').value
        self.forget_after = self.get_parameter('forget_after').value

        self.tracks = []
        self.tf_buffer = Buffer()
        # spin_thread keeps TF arriving while on_detection waits for a transform
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(PointStamped, '/detected_balls', self.on_detection, 10)
        self.balls_pub = self.create_publisher(PoseArray, '/tennis_balls', 10)
        self.create_timer(0.5, self.publish_balls)

    def on_detection(self, msg):
        """Place ball where camera's ray to it hits the ground (vision's own distance is too noisy)."""

        x, y, z = msg.point.x, msg.point.y, msg.point.z
        if self.optical:
            x, y, z = optical_to_link(x, y, z)

        point = PointStamped()
        point.header = msg.header
        point.point.x, point.point.y, point.point.z = x, y, z
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout = Duration(seconds = 0.1))
        except TransformException:
            try:
                # fall back to latest transform
                transform = self.tf_buffer.lookup_transform(self.map_frame, msg.header.frame_id, Time())
            except TransformException as error:
                self.get_logger().warning(f'no transform for detection: {error}', throttle_duration_sec = 5.0)
                return
        in_map = do_transform_point(point, transform).point

        camera = transform.transform.translation
        ray_x = in_map.x - camera.x
        ray_y = in_map.y - camera.y
        ray_z = in_map.z - camera.z
        if ray_z > -1e-3:
            return

        scale = (self.ball_height - camera.z) / ray_z
        ball_x = camera.x + scale * ray_x
        ball_y = camera.y + scale * ray_y
        if math.hypot(ball_x - camera.x, ball_y - camera.y) > self.max_range:
            return
        self.add_sighting(ball_x, ball_y, self.get_clock().now())

    def add_sighting(self, x, y, now):
        """Add sighting to closest track within match_distance or start new track."""

        best, best_distance = None, self.match_distance
        for track in self.tracks:
            distance = math.hypot(track.x - x, track.y - y)
            if distance < best_distance:
                best, best_distance = track, distance
        if best is None:
            self.tracks.append(Track(x, y, now))
        else:
            best.add(x, y, now)

    def publish_balls(self):
        """Publish confirmed tracks as ball poses on /tennis_balls."""

        now = self.get_clock().now()
        # forget one-off sightings (glare, a yellow sign) that were never confirmed
        self.tracks = [
            t for t in self.tracks
            if t.hits >= self.min_hits
            or (now - t.last_seen).nanoseconds * 1e-9 < self.forget_after
        ]
        msg = PoseArray()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = now.to_msg()
        for track in self.tracks:
            if track.hits < self.min_hits:
                continue
            pose = Pose()
            pose.position.x = track.x
            pose.position.y = track.y
            pose.position.z = self.ball_height
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.balls_pub.publish(msg)


def main(args = None):
    rclpy.init(args = args)
    node = BallTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()