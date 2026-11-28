#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import Twist

class BumperBrake(Node):
    def __init__(self):
        super().__init__('bumper_brake')
        self.sub = self.create_subscription(
            ContactsState, '/bumper', self.bumper_callback, 10)
        self.pub = self.create_publisher(
            Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)
        self.get_logger().info('BumperBrake started')

    def bumper_callback(self, msg):
        if len(msg.states) > 0:
            brake = Twist()
            brake.linear.x = 0.0
            brake.angular.z= 0.0
            self.pub.publish(brake)
            self.get_logger().warn('CONTACT -> brake command sent')

def main(args=None):
    rclpy.init(args=args)
    node = BumperBrake()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
