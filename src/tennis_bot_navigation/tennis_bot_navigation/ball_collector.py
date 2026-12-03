"""Decides what the robot does next. OWNER: Tasneem.

Subscribes: /tennis_balls
Uses:       Nav2 (navigate_to_pose action), /robot/pickup service
States:     SEARCH -> APPROACH -> COLLECT -> DELIVER -> STORE -> back to SEARCH ... -> DONE
"""
from enum import Enum, auto

import rclpy
import math
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class State(Enum):
    SEARCH = auto()    # wait for a fake ball detection | not yet: explore court until a ball is seen
    APPROACH = auto()  # drive to detected ball position | not yet: drive next to closest known ball
    COLLECT = auto()   # call /robot/pickup to grab ball
    STORE = auto()     # place collected ball in basket
    DELIVER = auto()   # not yet: drive to bin to store ball
    DONE = auto()      # stop when bin is full | not yet: court is covered and no balls are left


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
        # self.ball_frame = 'map'
        # set the distance to stop from the ball - tune for the pickup mechanism later
        self.declare_parameter('approach_distance', 0.45)   # placeholder: tune for sim pickup mechanism
        self.approach_distance = self.get_parameter('approach_distance').value
        # set the number of balls the bin can hold
        self.declare_parameter('bin_capacity', 5)           # placeholder: set from sim bin capacity
        self.bin_capacity = self.get_parameter('bin_capacity').value
        self.bin_count = 0
        # subscribe to ball detections
        self.create_subscription(PoseArray, '/tennis_balls', self.on_balls, 10)
        # create Nav2 action client and pickup + storage service clients
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pickup_client = self.create_client(Trigger, '/robot/pickup')       # placeholder: connect to Gazebo ball pickup
        self.store_client = self.create_client(Trigger, '/robot/store_ball')    # placeholder: connect to Gazebo bin storage
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        #  Nav2 action client (navigate_to_pose)
        self.create_timer(1.0, self.step)


    ### psuedocode - helper functions w on_balls
    ## distance_between(ball_a, ball_b)
    # calculate distance between two ball positions using x and y
    # return distance
    def distance_between(self, ball_a, ball_b):
        # calculate distance between two ball positions using x and y
        x_distance = ball_a.position.x - ball_b.position.x
        y_distance = ball_a.position.y - ball_b.position.y
        # calculate and return straight-line distance in meters
        return math.hypot(x_distance, y_distance)
    
    def find_matching_ball(self, new_ball, balls):
        # find a ball within 30 cm of new detection
        for ball in balls:
            if self.distance_between(new_ball, ball) < 0.30:    # placeholder: tune for sim detection accuracy
                return ball
        return None
    

    def on_balls(self, msg):
        # add new balls to self.known_balls, ignoring ones we already know about
        # (the same ball is seen many times) and ones already collected.
        
        # fake ball poses must use odom (switch to map for actual) frame, like Nav2 goals
        if msg.header.frame_id and msg.header.frame_id != 'odom':
            self.get_logger().warning('expected /tennis_balls in odom frame')
            return
        # add detections that are not already known, collected, failed, or targeted
        for ball in msg.poses:
            already_known = self.find_matching_ball(ball, self.known_balls)
            already_collected = self.find_matching_ball(ball, self.collected_balls)
            already_failed = self.find_matching_ball(ball, self.failed_balls)
            is_current_target = (
                self.current_target is not None
                and self.distance_between(ball, self.current_target) < 0.30
            )
            if not (already_known or already_collected or already_failed or is_current_target):
                self.known_balls.append(ball)
 

    ### psudocode - helper functions w step():
    ## choose_next_target()
    def choose_next_target(self):
        # find known balls that are not collected or failed
        available_balls = []
        for ball in self.known_balls:
            collected = self.find_matching_ball(ball, self.collected_balls)
            failed = self.find_matching_ball(ball, self.failed_balls)
            if collected is None and failed is None:
                available_balls.append(ball)
        if not available_balls:
            return None
        
        # find robot's current position in Gazebo odom frame
        if not self.tf_buffer.can_transform('odom', 'base_link', Time()):
            self.get_logger().warning('waiting for odom to base_link transform')
            return None

        robot = self.tf_buffer.lookup_transform(
            'odom',
            'base_link',
            Time()
        )
        
        # find robot's current position in map frame
        #if not self.tf_buffer.can_transform('map', 'base_link', Time()):        # placeholder: match Gazebo/SLAM TF frame names
        #    self.get_logger().warning('waiting for map to base_link transform')
        #    return None
        #robot = self.tf_buffer.lookup_transform('map', 'base_link', Time())     # placeholder: match Gazebo/SLAM TF frame names
        # choose closest available ball
        robot_x = robot.transform.translation.x
        robot_y = robot.transform.translation.y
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
    
    def make_approach_goal(self, target):
        # find robot's current position in Gazebo odom frame
        if not self.tf_buffer.can_transform('odom', 'base_link', Time()):
            self.get_logger().warning('waiting for odom to base_link transform')
            return None

        robot = self.tf_buffer.lookup_transform(
            'odom',
            'base_link',
            Time()
        )
        
        ## find robot's current position in map frame
        #if not self.tf_buffer.can_transform('map', 'base_link', Time()):    # placeholder: match Gazebo/SLAM TF frame names
        #    self.get_logger().warning('waiting for map to base_link transform')
        #    return None
        #robot = self.tf_buffer.lookup_transform('map', 'base_link', Time()) # placeholder: match Gazebo/SLAM TF frame names

        # choose a point approach_distance meters from ball toward robot
        robot_x = robot.transform.translation.x
        robot_y = robot.transform.translation.y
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

        # face ball and return Nav2 goal
        yaw = math.atan2(ball_y - goal_y, ball_x - goal_x)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'odom'       # placeholder - switch back to map for actual
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal
    
    def mark_target_failed(self, target):
        # record failed target so its not immediately chosen again
        if target is not None:
            matching_ball = self.find_matching_ball(target, self.failed_balls)
            if matching_ball is None:
                self.failed_balls.append(target)

    def on_navigation_goal_response(self, future):
        # check whether Nav2 accepted goal
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.navigation_pending = False
            self.failed_balls.append(self.current_target)
            self.current_target = None
            self.state = State.SEARCH
            self.get_logger().warning('Nav2 rejected goal')
            return
        # wait for Nav2 to finish moving to goal
        result = goal_handle.get_result_async()
        result.add_done_callback(self.on_navigation_result)

    ### psuedocode - navigation result callback
    def on_navigation_result(self, future):
        # move to COLLECT if Nav2 reached goal
        self.navigation_pending = False
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached ball so switching to COLLECT')
            self.state = State.COLLECT
        else:
            self.failed_balls.append(self.current_target)
            self.current_target = None
            self.state = State.SEARCH
            self.get_logger().warning('navigation failed so returning to SEARCH')
    
    def on_pickup_result(self, future):
        # move to STORE after successful pickup
        self.pickup_pending = False
        response = future.result()
        if response.success:
            self.get_logger().info('ball picked up so switching to STORE')
            self.state = State.STORE
        else:
            self.failed_balls.append(self.current_target)
            self.get_logger().warning('pickup failed so returning to SEARCH')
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
                if self.distance_between(ball, self.current_target) >= 0.30     # placeholder: tune for sim detection accuracy
            ]
            self.get_logger().info(
                f'ball stored ({self.bin_count}/{self.bin_capacity})'
            )
            self.current_target = None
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
        # one step of the state machine: do what the current state needs and switch
        # self.state when its job is finished.

        # DONE: stop sending navigation and pickup requests
        if self.state == State.DONE:
            return

        # also DONE: stop collecting when the bin is full
        if self.bin_count >= self.bin_capacity:
            self.state = State.DONE
            return

        # TEMPORARIY ADDED IN - code below ONLY tests fake pickup and storage
        # SEARCH: choose the first ball that has not failed or been collected
        if self.state == State.SEARCH:
            self.current_target = None
            for ball in self.known_balls:
                collected = self.find_matching_ball(ball, self.collected_balls)
                failed = self.find_matching_ball(ball, self.failed_balls)
                if collected is None and failed is None:
                    self.current_target = ball
                    break
            if self.current_target is None:
                return
            self.get_logger().info('ball found so switching to APPROACH')
            self.state = State.APPROACH

        # TEMPORARILY COMMENTED OUT - code below dependent on SLAM/precreated map
        # # SEARCH: choose next known ball or wait for a fake detection
        # if self.state == State.SEARCH:
        #     if not self.known_balls:
        #         return
        #     self.current_target = self.choose_next_target()
        #     if self.current_target is None:
        #         return
        #     self.get_logger().info('ball found so switching to APPROACH')
        #     self.state = State.APPROACH
        # 
        # APPROACH: send ball position to Nav2
        if self.state == State.APPROACH and not self.navigation_pending:
            if not self.nav_client.wait_for_server(timeout_sec = 0.1):
                self.get_logger().warning('waiting for Nav2 navigate_to_pose action')
                return
            goal = self.make_approach_goal(self.current_target)
            if goal is None:
                return
            self.navigation_pending = True
            self.get_logger().info('sending ball goal to Nav2')
            future = self.nav_client.send_goal_async(goal)
            future.add_done_callback(self.on_navigation_goal_response)
            return

        # COLLECT: call pickup service after reaching goal
        if self.state == State.COLLECT and not self.pickup_pending:
            if not self.pickup_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/pickup service')
                return
            self.pickup_pending = True
            future = self.pickup_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_pickup_result)

        # STORE: place picked-up ball into bin
        if self.state == State.STORE and not self.store_pending:
            if not self.store_client.wait_for_service(timeout_sec = 0.1):
                self.get_logger().warning('waiting for /robot/store_ball service')
                return
            self.store_pending = True
            future = self.store_client.call_async(Trigger.Request())
            future.add_done_callback(self.on_store_result)
           
        # FUTURE: DELIVER: drive to bin to store ball
        # if state == State.DELIVER and no goal is active:
            # if Nav2 is unavailable:
                # wait for Nav2
                # return
            # make a goal for the bin
            # if the goal canot be made:
                # return
            # mark navigation as active
            # send the goal to Nav2
            # return

        # FUTURE: if state == SEARCH:
            # else:
                # send search waypoint to nav2, if no goal is atcive
                # when search is finished and no more waypoints remain:
                    # state = DONE


def main(args=None):
    rclpy.init(args=args)
    node = BallCollector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
