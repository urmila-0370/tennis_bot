"""Temporary storage service for testing collector without bin hardware."""
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class FakeStorageServer(Node):
    def __init__(self):
        super().__init__('fake_storage_server')
        # pretend the robot placed ball in its bin
        self.create_service(Trigger, '/robot/store_ball', self.handle_store)
        self.get_logger().info('fake /robot/store_ball service is ready')

    def handle_store(self, request, response):
        # return successful response for testing
        response.success = True                             # placeholder: replace with Gazebo storage result
        response.message = 'fake ball storage succeeded'    # placeholder response until Gazebo storage is implemented
        self.get_logger().info(response.message)
        return response


def main(args = None):
    # initialize ROS
    rclpy.init(args = args)
    # create and run fake storage service
    node = FakeStorageServer()
    rclpy.spin(node)
    # stop ROS
    node.destroy_node()
    rclpy.shutdown()