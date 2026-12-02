"""Temporary pickup service w TurtleBot3 for check in."""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class FakePickupServer(Node):
    def __init__(self):
        super().__init__('fake_pickup_server')
        # create the pickup service
        self.create_service(Trigger, '/robot/pickup', self.handle_pickup)
        self.get_logger().info('fake /robot/pickup service is ready')

    def handle_pickup(self, request, response):
        # return a successful response for testing
        response.success = True                     # placeholder: replace with Gazebo pickup result
        response.message = 'fake pickup succeeded'  # placeholder response until Gazebo pickup is implemented
        self.get_logger().info(response.message)
        return response


def main(args = None):
    # initialize ROS
    rclpy.init(args = args)
    # create and run the fake pickup service
    node = FakePickupServer()
    rclpy.spin(node)
    # stop ROS
    node.destroy_node()
    rclpy.shutdown()
