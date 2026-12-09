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
    """Camera optical convention (x right, y down, z forward) -> ROS body convention
    (x forward, y left, z up)."""
    return z, -x, -y


def sighting_weight(distance):
    """Close sightings count much more: vision guesses distance from the ball's size in
    pixels, so the error grows with distance squared (1 px at 4 m is ~0.4 m)."""
    return 1.0 / max(distance, 0.5) ** 2


class Track:
    def __init__(self, x, y, now, weight):
        self.x = x
        self.y = y
        self.weight = weight
        self.hits = 1
        self.last_seen = now

    def add(self, x, y, now, weight):
        # weighted average, so close-up sightings pull the estimate onto the real ball
        self.hits += 1
        self.weight += weight
        self.x += (x - self.x) * weight / self.weight
        self.y += (y - self.y) * weight / self.weight
        self.last_seen = now


class BallTracker(Node):
    def __init__(self):
        super().__init__('ball_tracker')

        self.declare_parameter('map_frame', 'map')
        # vision publishes the point in optical convention but stamps it with camera_link,
        # which uses body convention - set to false once the camera gets a real optical frame.
        self.declare_parameter('detections_in_optical_convention', True)
        self.declare_parameter('max_detection_range', 5.0)   # m, size-based distance is poor beyond this
        self.declare_parameter('ball_height', 0.0335)        # m, ball center above the ground
        self.declare_parameter('max_height_error', 0.3)      # m, reject "balls" floating in the air
        self.declare_parameter('match_distance', 0.4)        # m, same ball if closer than this
        self.declare_parameter('min_hits', 3)                # sightings before a ball is published
        self.declare_parameter('forget_after', 60.0)         # s, drop unconfirmed tracks not seen since

        self.map_frame = self.get_parameter('map_frame').value
        self.optical = self.get_parameter('detections_in_optical_convention').value
        self.max_range = self.get_parameter('max_detection_range').value
        self.ball_height = self.get_parameter('ball_height').value
        self.max_height_error = self.get_parameter('max_height_error').value
        self.match_distance = self.get_parameter('match_distance').value
        self.min_hits = self.get_parameter('min_hits').value
        self.forget_after = self.get_parameter('forget_after').value

        self.tracks = []
        self.tf_buffer = Buffer()
        # spin_thread=True keeps TF arriving while on_detection waits for a transform
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(PointStamped, '/detected_balls', self.on_detection, 10)
        self.balls_pub = self.create_publisher(PoseArray, '/tennis_balls', 10)
        self.create_timer(0.5, self.publish_balls)

    def on_detection(self, msg):
        x, y, z = msg.point.x, msg.point.y, msg.point.z
        if self.optical:
            x, y, z = optical_to_link(x, y, z)
        distance = math.hypot(x, y)
        if distance > self.max_range:
            return

        point = PointStamped()
        point.header = msg.header
        point.point.x, point.point.y, point.point.z = x, y, z
        try:
            # transform at the time the image was taken, so turning doesn't smear the ball
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout = Duration(seconds = 0.1))
        except TransformException:
            try:
                # TF is a few ms behind the camera: use the latest transform instead
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, msg.header.frame_id, Time())
            except TransformException as error:
                self.get_logger().warning(f'no transform for detection: {error}', throttle_duration_sec = 5.0)
                return
        in_map = do_transform_point(point, transform).point

        if abs(in_map.z - self.ball_height) > self.max_height_error:
            return
        self.add_sighting(in_map.x, in_map.y, self.get_clock().now(), distance)

    def add_sighting(self, x, y, now, distance):
        # far sightings are noisier, so allow a bigger gap before calling it a new ball
        # (0.4 m up close, 0.8 m at 4 m)
        best, best_distance = None, self.match_distance + 0.1 * distance
        for track in self.tracks:
            gap = math.hypot(track.x - x, track.y - y)
            if gap < best_distance:
                best, best_distance = track, gap
        if best is None:
            self.tracks.append(Track(x, y, now, sighting_weight(distance)))
        else:
            best.add(x, y, now, sighting_weight(distance))

    def publish_balls(self):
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


def main(args=None):
    rclpy.init(args=args)
    node = BallTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()