"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls, /balls_collected (sim roller count)
Uses:       Nav2 (navigate_through_poses + navigate_to_pose actions), /robot/pickup service, /robot/store_ball service
States:     SEARCH -> APPROACH -> COLLECT -> STORE -> back to SEARCH ... -> DONE
"""
from enum import Enum, auto

import rclpy
import math
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class State(Enum):
    SEARCH = auto()    # patrol court (lawnmower waypoints, without stopping) until ball is seen
    APPROACH = auto()  # drive straight at closest known ball, re-aiming if its position improves
    COLLECT = auto()   # call /robot/pickup to grab ball (skipped if roller already grabbed it)
    STORE = auto()     # place collected ball in bin on robot
    DONE = auto()      # stop when bin is full, or court is covered and no balls are left


class BallCollector(Node):
    def __init__(self):
        super().__init__('ball_collector')

        # initialize state and ball tracking
        self.state = State.SEARCH
        self.known_balls = []
        self.collected_balls = []
        self.failed_balls = []
        self.current_target = None
        self.navigation_pending = False
        self.pickup_pending = False
        self.store_pending = False
        self.nav_goal_handle = None     # current Nav2 goal, so it can be cancelled
        self.nav_purpose = None         # 'patrol' or 'ball': what current Nav2 goal is for
        # all of these are set in config/collector_params.yaml
        # set distance to stop from ball, short of it so chassis doesn't push it (sim roller reaches 0.5 m ahead of base_link)
        self.declare_parameter('approach_distance', 0.3)
        self.approach_distance = self.get_parameter('approach_distance').value
        # set number of balls bin can hold
        self.declare_parameter('bin_capacity', 5)
        self.bin_capacity = self.get_parameter('bin_capacity').value
        # two ball positions closer than this are same ball
        self.declare_parameter('ball_match_distance', 0.4)
        self.ball_match_distance = self.get_parameter('ball_match_distance').value
        # ignore sightings this close to collected ball (tracker keeps publishing it for some time)
        self.declare_parameter('collected_ignore_distance', 0.6)
        self.collected_ignore_distance = self.get_parameter('collected_ignore_distance').value
        # patrol route in map frame as flat list [x1, y1, x2, y2, ...]
        self.declare_parameter('patrol_waypoints', [0.0, 0.0])
        flat = self.get_parameter('patrol_waypoints').value
        if len(flat) % 2 != 0:
            raise ValueError('patrol_waypoints must contain x, y pairs')
        self.patrol_waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.patrol_index = 0           # first waypoint not reached yet
        self.patrol_goal_start = 0      # patrol_index when current patrol goal was sent
        self.patrol_remaining = None    # waypoints Nav2 still has to pass (from its feedback)
        self.bin_count = 0
        # sim's ball_pickup roller grabs any ball it drives over and counts it on /balls_collected
        self.sim_collected = 0          # last count from /balls_collected
        self.target_picked_up = False   # roller already grabbed current target
        self.pickup_attempts = 0        # /robot/pickup calls for current target
        # how close current target must be when roller count goes up to count as that ball
        self.declare_parameter('roller_match_distance', 0.8)
        self.roller_match_distance = self.get_parameter('roller_match_distance').value
        # /robot/pickup tries before giving up on ball
        self.declare_parameter('pickup_retries', 3)
        self.pickup_retries = self.get_parameter('pickup_retries').value
        # tracker can move current target this far in one update (closer sightings fix far guess)
        self.declare_parameter('target_update_distance', 1.0)
        self.target_update_distance = self.get_parameter('target_update_distance').value
        # re-aim ball goal if target moved this far since goal was sent
        self.declare_parameter('retarget_distance', 0.3)
        self.retarget_distance = self.get_parameter('retarget_distance').value
        self.goal_target_x = None       # where target was when current ball goal was sent
        self.goal_target_y = None
        # subscribe to ball detections
        self.create_subscription(PoseArray, '/tennis_balls', self.on_balls, 10)
        # subscribe to sim roller count
        self.create_subscription(Int32, '/balls_collected', self.on_collected_count, 10)
        # create Nav2 action client and pickup + storage service clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # patrol drives through all remaining waypoints in one goal, so it doesn't stop at each
        self.patrol_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.pickup_client = self.create_client(Trigger, '/robot/pickup')       # sim ball_pickup node
        self.store_client = self.create_client(Trigger, '/robot/store_ball')    # fake_storage_server until sim has bin service
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # run step 5 times per second, so there is no idle gap between goals
        self.create_timer(0.2, self.step)


    ### helper functions w on_balls
    def distance_between(self, ball_a, ball_b):
        # calculate distance between two ball positions using x and y
        x_distance = ball_a.position.x - ball_b.position.x
        y_distance = ball_a.position.y - ball_b.position.y
        # calculate and return straight-line distance in meters
        return math.hypot(x_distance, y_distance)

    def find_matching_ball(self, new_ball, balls, match_distance = None):
        # find ball within match_distance (default ball_match_distance) of new detection
        if match_distance is None:
            match_distance = self.ball_match_distance
        for ball in balls:
            if self.distance_between(new_ball, ball) < match_distance:
                return ball
        return None


    def on_balls(self, msg):
        # add new balls to self.known_balls, ignoring ones already known
        # (ball_tracker republishes every ball it has confirmed) and ones already collected.

        # ball poses must use map frame, like Nav2 goals
        if msg.header.frame_id and msg.header.frame_id != 'map':
            self.get_logger().warning('expected /tennis_balls in map frame')
            return
        # current target: follow tracker's closest estimate, even if it jumped further than ball_match_distance
        if self.current_target is not None and msg.poses:
            closest = min(msg.poses, key = lambda ball: self.distance_between(ball, self.current_target))
            if self.distance_between(closest, self.current_target) < self.target_update_distance:
                self.current_target.position = closest.position
        # add detections that are not already known, collected, failed, or targeted
        for ball in msg.poses:
            already_known = self.find_matching_ball(ball, self.known_balls)
            already_collected = self.find_matching_ball(
                ball, self.collected_balls, self.collected_ignore_distance)
            already_failed = self.find_matching_ball(
                ball, self.failed_balls, self.target_update_distance)
            is_current_target = (
                self.current_target is not None
                and self.distance_between(ball, self.current_target) < self.target_update_distance
            )
            if already_known and not already_collected:
                # tracker averages sightings, so its newest position is best guess
                already_known.position = ball.position
            if not (already_known or already_collected or already_failed or is_current_target):
                self.get_logger().info(
                    f'new ball at ({ball.position.x:.2f}, {ball.position.y:.2f})')
                self.known_balls.append(ball)


    def on_collected_count(self, msg):
        # sim roller removed ball(s) from Gazebo; count only goes up
        new_balls = msg.data - self.sim_collected
        self.sim_collected = msg.data
        if new_balls <= 0:
            return
        robot = self.get_robot_pose()

        # roller grabbed ball robot was driving to, so stop driving and store it
        if (self.state in (State.APPROACH, State.COLLECT)
                and self.current_target is not None
                and robot is not None
                and math.hypot(self.current_target.position.x - robot[0],
                               self.current_target.position.y - robot[1]) < self.roller_match_distance):
            self.get_logger().info('roller grabbed target ball so switching to STORE')
            self.target_picked_up = True
            if self.state == State.APPROACH:
                self.cancel_navigation_goal()
                self.state = State.STORE
            new_balls -= 1

        # any other ball roller drove over (e.g. while patrolling) is in bin too
        if new_balls > 0:
            self.bin_count += new_balls
            self.get_logger().info(f'roller picked up {new_balls} ball(s) on the way ({self.bin_count} / {self.bin_capacity})')
            if robot is not None:
                # roller is in front of base_link, so remember spot slightly ahead as collected
                robot_x, robot_y, robot_yaw = robot
                ahead_x = robot_x + 0.25 * math.cos(robot_yaw)
                ahead_y = robot_y + 0.25 * math.sin(robot_yaw)
                self.collected_balls.append(self.make_ball_pose(ahead_x, ahead_y))
                self.known_balls = [
                    ball for ball in self.known_balls
                    if ball is self.current_target
                    or math.hypot(ball.position.x - ahead_x, ball.position.y - ahead_y) >= self.collected_ignore_distance
                ]


    ### helper functions w step()
    def make_ball_pose(self, x, y):
        # ball position as Pose, same as ones in /tennis_balls
        ball = Pose()
        ball.position.x = x
        ball.position.y = y
        return ball

    def get_robot_pose(self):
        # robot's x, y, and yaw in map frame, or None if TF isn't ready yet
        if not self.tf_buffer.can_transform('map', 'base_link', Time()):
            return None
        robot = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        q = robot.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return robot.transform.translation.x, robot.transform.translation.y, yaw

    def get_robot_position(self):
        # find robot's current position in map frame, or None if TF isn't ready yet
        if not self.tf_buffer.can_transform('map', 'base_link', Time()):
            self.get_logger().warning('waiting for map to base_link transform', throttle_duration_sec = 5.0)
            return None
        robot = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        return robot.transform.translation.x, robot.transform.translation.y

    def choose_next_target(self):
        # find known balls that are not collected or failed
        available_balls = []
        for ball in self.known_balls:
            collected = self.find_matching_ball(
                ball, self.collected_balls, self.collected_ignore_distance)
            failed = self.find_matching_ball(ball, self.failed_balls, self.target_update_distance)
            if collected is None and failed is None:
                available_balls.append(ball)
        if not available_balls:
            return None

        # find robot's current position in map frame
        robot = self.get_robot_position()
        if robot is None:
            return None
        # choose closest available ball
        robot_x, robot_y = robot
        closest_ball = available_balls[0]
        closest_distance = math.hypot(
            closest_ball.position.x - robot_x,
            closest_ball.position.y - robot_y,
        )
        for ball in available_balls[1:]:
            distance = math.hypot(
                ball.position.x - robot_x,
                ball.position.y - robot_y,
            )
            if distance < closest_distance:
                closest_ball = ball
                closest_distance = distance
        return closest_ball

    def make_goal(self, x, y, yaw):
        # build Nav2 goal in map frame facing yaw
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def make_approach_goal(self, target):
        # find robot's current position in map frame
        robot = self.get_robot_position()
        if robot is None:
            return None

        # choose point approach_distance meters from ball toward robot
        robot_x, robot_y = robot
        ball_x = target.position.x
        ball_y = target.position.y
        x_distance = robot_x - ball_x
        y_distance = robot_y - ball_y
        distance = math.hypot(x_distance, y_distance)
        if distance > 0.0:
            goal_x = ball_x + self.approach_distance * x_distance / distance
            goal_y = ball_y + self.approach_distance * y_distance / distance
        else:
            goal_x = ball_x + self.approach_distance
            goal_y = ball_y

        # face ball (direction robot is driving in) and return Nav2 goal
        yaw = math.atan2(ball_y - robot_y, ball_x - robot_x)
        return self.make_goal(goal_x, goal_y, yaw)

    def distance_to_segment(self, x, y, start, end):
        # shortest distance from point (x, y) to line segment start -> end
        x_length = end[0] - start[0]
        y_length = end[1] - start[1]
        length_squared = x_length * x_length + y_length * y_length
        if length_squared == 0.0:
            return math.hypot(x - start[0], y - start[1])
        t = ((x - start[0]) * x_length + (y - start[1]) * y_length) / length_squared
        t = max(0.0, min(1.0, t))
        return math.hypot(x - (start[0] + t * x_length), y - (start[1] + t * y_length))

    def skip_covered_waypoints(self, robot_x, robot_y):
        # after chasing ball, carry on along lane robot is closest to instead of
        # driving back to start of it (only checks next 2 legs so it can't jump lanes)
        if self.patrol_index == 0 or self.patrol_index >= len(self.patrol_waypoints):
            return
        best_index = self.patrol_index
        best_distance = self.distance_to_segment(
            robot_x, robot_y, self.patrol_waypoints[self.patrol_index - 1], self.patrol_waypoints[self.patrol_index])
        last_index = min(self.patrol_index + 3, len(self.patrol_waypoints))
        for index in range(self.patrol_index + 1, last_index):
            distance = self.distance_to_segment(
                robot_x, robot_y, self.patrol_waypoints[index - 1], self.patrol_waypoints[index])
            if distance < best_distance:
                best_index, best_distance = index, distance
        if best_index != self.patrol_index:
            self.get_logger().info(f'already covered up to waypoint {best_index} so skipping ahead')
            self.patrol_index = best_index

    def make_patrol_goal(self):
        # one goal through every remaining waypoint, each facing direction of travel
        # so camera looks ahead and Nav2 doesn't stop and turn at each one
        robot = self.get_robot_position()
        if robot is None:
            return None
        self.skip_covered_waypoints(robot[0], robot[1])
        poses = []
        previous_x, previous_y = robot
        for waypoint_x, waypoint_y in self.patrol_waypoints[self.patrol_index:]:
            yaw = math.atan2(waypoint_y - previous_y, waypoint_x - previous_x)
            poses.append(self.make_goal(waypoint_x, waypoint_y, yaw).pose)
            previous_x, previous_y = waypoint_x, waypoint_y
        goal = NavigateThroughPoses.Goal()
        if isinstance(goal.poses, list):
            goal.poses = poses              # Jazzy: list of PoseStamped
        else:
            goal.poses.goals = poses        # newer Nav2: nav_msgs/Goals
        return goal

    def on_patrol_feedback(self, feedback_msg):
        # Nav2 reports how many patrol waypoints are still ahead
        self.patrol_remaining = feedback_msg.feedback.number_of_poses_remaining

    def patrol_waypoints_passed(self):
        # waypoints of current patrol goal that Nav2 has already driven through
        sent = len(self.patrol_waypoints) - self.patrol_goal_start
        if self.patrol_remaining is None:
            return 0
        return max(0, min(sent, sent - self.patrol_remaining))

    def mark_target_failed(self, target):
        # record failed target so its not immediately chosen again
        if target is not None:
            matching_ball = self.find_matching_ball(target, self.failed_balls)
            if matching_ball is None:
                self.failed_balls.append(target)

    def send_navigation_goal(self, goal, purpose):
        # send goal to Nav2 and remember whether it is patrol or ball goal
        self.navigation_pending = True
        self.nav_purpose = purpose
        if purpose == 'patrol':
            self.patrol_goal_start = self.patrol_index
            self.patrol_remaining = None
            future = self.patrol_client.send_goal_async(
                goal, feedback_callback = self.on_patrol_feedback)
        else:
            future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.on_navigation_goal_response)

    def cancel_navigation_goal(self):
        # navigation_pending stays True until Nav2 reports goal as cancelled
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()

    def on_navigation_goal_response(self, future):
        # check whether Nav2 accepted goal
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.navigation_pending = False
            if self.nav_purpose == 'patrol':
                # usually Nav2 is still waiting for initial pose, so trying same waypoint again on next step instead of skipping it
                self.get_logger().warning('Nav2 rejected patrol waypoint (not active yet???) so retrying', throttle_duration_sec = 5.0)
            else:
                self.get_logger().warning('Nav2 rejected goal so retrying same ball')
                self.state = State.APPROACH
            return
        self.nav_goal_handle = goal_handle
        # ball was found while this patrol goal was being accepted, so cancel now
        if self.nav_purpose == 'patrol' and self.state != State.SEARCH:
            self.cancel_navigation_goal()
        # wait for Nav2 to finish moving to goal
        result = goal_handle.get_result_async()
        result.add_done_callback(self.on_navigation_result)

    ### navigation result callback
    def on_navigation_result(self, future):
        self.navigation_pending = False
        self.nav_goal_handle = None
        result = future.result()

        # patrol goal: remember how far along route robot got
        if self.nav_purpose == 'patrol':
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.patrol_index = len(self.patrol_waypoints)
            elif result.status == GoalStatus.STATUS_CANCELED:
                # cancelled to chase ball, so come back to waypoint robot was heading to later
                self.patrol_index = self.patrol_goal_start + self.patrol_waypoints_passed()
            else:
                self.get_logger().warning('could not reach patrol waypoint so skipping it')
                self.patrol_index = self.patrol_goal_start + self.patrol_waypoints_passed() + 1
            return

        # ball goal: roller already grabbed ball (STORE) or bin filled up, so ignore result
        if self.state != State.APPROACH:
            return
        # ball goal: move to COLLECT if Nav2 reached goal
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached ball so switching to COLLECT')
            self.state = State.COLLECT
        elif result.status == GoalStatus.STATUS_CANCELED:
            pass    # cancelled to re-aim (APPROACH sends new goal), or roller grabbed ball, or bin full
        else:
            self.mark_target_failed(self.current_target)
            self.current_target = None
            self.state = State.SEARCH
            self.get_logger().warning('navigation failed so returning to SEARCH')

    def on_pickup_result(self, future):
        # move to STORE after successful pickup
        self.pickup_pending = False
        response = future.result()
        if self.state != State.COLLECT:
            return      # roller count already switched to STORE
        if response.success or self.target_picked_up:
            self.get_logger().info('ball picked up so switching to STORE')
            self.state = State.STORE
        elif self.pickup_attempts < self.pickup_retries:
            # roller may have just removed ball and /balls_collected hasn't arrived yet, so try again
            self.get_logger().warning(f'pickup failed ({response.message}) so trying again')
        else:
            self.mark_target_failed(self.current_target)
            self.get_logger().warning(f'pickup failed ({response.message}) so returning to SEARCH')
            self.current_target = None
            self.state = State.SEARCH

    def on_store_result(self, future):
        # update bin count after storage service responds
        self.store_pending = False
        response = future.result()
        if response.success:
            self.bin_count += 1
            self.collected_balls.append(self.current_target)
            self.known_balls = [
                ball for ball in self.known_balls
                if self.distance_between(ball, self.current_target) >= self.collected_ignore_distance
            ]
            self.get_logger().info(f'ball stored ({self.bin_count} / {self.bin_capacity})')
            self.current_target = None
            self.target_picked_up = False
            if self.bin_count >= self.bin_capacity:
                self.get_logger().info('bin is full so stopping collection')
                self.state = State.DONE
            else:
                self.state = State.SEARCH
        else:
            # stop so ball held by robot isnt forgotten
            self.get_logger().error('storage failed so stopping for manual recovery')
            self.state = State.DONE

    def step(self):
        # one step of state machine: do what current state needs and switch
        # self.state when its job is finished.

        # DONE: stop sending navigation and pickup requests
        if self.state == State.DONE:
            return

        # also DONE: stop collecting when bin is full
        if self.bin_count >= self.bin_capacity:
            self.cancel_navigation_goal()
            self.state = State.DONE
            return

        # SEARCH: go for closest known ball, otherwise keep patrolling court
        if self.state == State.SEARCH:
            target = self.choose_next_target()
            if target is not None:
                self.get_logger().info('ball found so switching to APPROACH')
                self.current_target = target
                self.target_picked_up = False
                self.pickup_attempts = 0
                self.state = State.APPROACH
                # stop patrol; APPROACH starts once Nav2 confirms cancel
                if self.navigation_pending and self.nav_purpose == 'patrol':
                    self.cancel_navigation_goal()
            elif not self.navigation_pending:
                # court is covered and nothing is left to collect
                if self.patrol_index >= len(self.patrol_waypoints):
                    self.get_logger().info('court covered and no balls left so DONE')
                    self.state = State.DONE
                    return
                if not self.patrol_client.wait_for_server(timeout_sec = 0.1):
                    self.get_logger().warning('waiting for Nav2 navigate_through_poses action', throttle_duration_sec = 5.0)
                    return
                goal = self.make_patrol_goal()
                if goal is None:
                    return
                self.get_logger().info(f'patrolling from waypoint {self.patrol_index + 1} / {len(self.patrol_waypoints)}')
                self.send_navigation_goal(goal, 'patrol')
                return

        # APPROACH: while driving, re-aim if camera (now closer) moved ball by lots.
        # only while ball is still > 0.9 m away, since camera can't see ground closer than ~0.8 m
        if (self.state == State.APPROACH and self.navigation_pending and self.nav_purpose == 'ball'
                and self.goal_target_x is not None):
            moved = math.hypot(self.current_target.position.x - self.goal_target_x,
                               self.current_target.position.y - self.goal_target_y)
            robot = self.get_robot_position()
            if robot is not None and moved > self.retarget_distance:
                distance = math.hypot(self.current_target.position.x - robot[0],
                                      self.current_target.position.y - robot[1])
                if distance > 0.9:
                    self.get_logger().info(f'ball is {moved:.2f} m from where we aimed so re-aiming')
                    self.goal_target_x = None   # cancel only once; new goal is sent after it
                    self.cancel_navigation_goal()
            return

        # APPROACH: send ball position to Nav2
        if self.state == State.APPROACH and not self.navigation_pending:
            if not self.nav_client.wait_for_server(timeout_sec = 0.1):
                self.get_logger().warning('waiting for Nav2 navigate_to_pose action', throttle_duration_sec = 5.0)
                return
            # aim straight from robot at ball, facing along that line
            goal = self.make_approach_goal(self.current_target)
            if goal is None:
                return
            self.goal_target_x = self.current_target.position.x
            self.goal_target_y = self.current_target.position.y
            self.get_logger().info('sending ball goal to Nav2')
            self.send_navigation_goal(goal, 'ball')
            return

        # COLLECT: call pickup service after reaching goal (unless roller already grabbed ball)
        if self.state == State.COLLECT and self.target_picked_up:
            self.get_logger().info('roller already grabbed ball so switching to STORE')
            self.state = State.STORE
        if self.state == State.COLLECT and not self.pickup_pending:
            if not self.pickup_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/pickup service', throttle_duration_sec = 5.0)
                return
            self.pickup_pending = True
            self.pickup_attempts += 1
            future = self.pickup_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_pickup_result)

        # STORE: place picked-up ball into bin
        if self.state == State.STORE and not self.store_pending:
            if not self.store_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/store_ball service', throttle_duration_sec = 5.0)
                return
            self.store_pending = True
            future = self.store_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_store_result)


def main(args=None):
    rclpy.init(args=args)
    node = BallCollector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()