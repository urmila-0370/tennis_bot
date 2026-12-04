

"""Picking up balls. OWNER: Fabiha.


Provides the /robot/pickup service (std_srvs/Trigger).
"""


import math


import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry




# Get the robot's direction from its orientation.
def get_yaw(orientation):


   # Read the four values of the robot's quaternion.
   x = orientation.x
   y = orientation.y
   z = orientation.z
   w = orientation.w


   # Calculate the values needed to find the yaw angle.
   sin_yaw = 2.0 * (w * z + x * y)
   cos_yaw = 1.0 - 2.0 * (y * y + z * z)


   # Return the robot's direction in radians.
   return math.atan2(sin_yaw, cos_yaw)




# Calculate the distance between the robot and a tennis ball.
def calculate_distance(robot_pose, ball_pose):


   # Find the difference between their x and y positions.
   dx = ball_pose.position.x - robot_pose.position.x
   dy = ball_pose.position.y - robot_pose.position.y


   # Return the distance in metres.
   return math.sqrt(dx**2 + dy**2)




# Check whether the tennis ball is in front of the robot.
def is_ball_in_front(robot_pose, ball_pose):


   # Get the direction the robot is facing.
   yaw = get_yaw(robot_pose.orientation)


   # Find the difference between the ball and robot positions.
   dx = ball_pose.position.x - robot_pose.position.x
   dy = ball_pose.position.y - robot_pose.position.y


   # Calculate the robot's forward direction.
   forward_x = math.cos(yaw)
   forward_y = math.sin(yaw)


   # Check whether the ball is in the forward direction.
   dot_product = dx * forward_x + dy * forward_y


   return dot_product > 0




# Find the balls that are close enough and in front of the robot.
def balls_in_range(robot_pose, ball_poses, max_distance):


   # Create a list to store the balls that can be collected.
   nearby_balls = []


   # Check each ball in the list.
   for ball_pose in ball_poses:


       # Calculate the distance from the robot to the ball.
       distance = calculate_distance(robot_pose, ball_pose)


       # Check that the ball is close enough and in front.
       if distance <= max_distance and is_ball_in_front(robot_pose, ball_pose):
           nearby_balls.append(ball_pose)


   # Return all the balls that meet both conditions.
   return nearby_balls




# Remove a collected tennis ball from Gazebo.
def remove_ball(name):


   # This function will be connected to Gazebo's
   # entity deletion service in the next step.
   raise NotImplementedError




class BallPickup(Node):


   def __init__(self):
       # Create the ROS 2 node.
       super().__init__('ball_pickup')


       # Set the maximum distance for picking up a ball.
       self.declare_parameter('pickup_distance', 0.5)


       # Read the pickup distance parameter.
       self.pickup_distance = self.get_parameter(
           'pickup_distance'
       ).value


       # Store the robot's latest position.
       self.robot_pose = None


       # Subscribe to the robot's odometry topic.
       self.odom_sub = self.create_subscription(
           Odometry,
           '/odom',
           self.odom_callback,
           10
       )


       # Create the service that handles pickup requests.
       self.create_service(
           Trigger,
           '/robot/pickup',
           self.handle_pickup
       )


       self.get_logger().info('Ball pickup node started.')




   # This function runs whenever a new odometry message arrives.
   def odom_callback(self, msg):


       # Save the latest robot position and orientation.
       self.robot_pose = msg.pose.pose




   # Handle requests sent to the /robot/pickup service.
   def handle_pickup(self, request, response):


       # Check whether the robot's position is available.
       if self.robot_pose is None:
           response.success = False
           response.message = 'Robot position is not available.'
           return response


       # Ball detection and removal will be added here.
       response.success = False
       response.message = 'Ball detection is not implemented yet.'


       return response




# Start the ball pickup node.
def main(args=None):


   # Initialise ROS 2.
   rclpy.init(args=args)


   # Create the ball pickup node.
   node = BallPickup()


   try:
       # Keep the node running and listening for messages.
       rclpy.spin(node)


   finally:
       # Stop the node and close ROS 2.
       node.destroy_node()
       rclpy.shutdown()




# Run main() when this file is executed directly.
if __name__ == '__main__':
   main()


