#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped,PoseArray, Pose
from ament_package.templates import get_environment_hook_template_path
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import threading
import time

class CartGoalPublisher(Node):
    def __init__(self):
        super().__init__('cart_goal_publisher')
        self.publisher_cart = self.create_publisher(PoseStamped,'/cart_goal', 1)
        timer_period = 0.1
        self.timer_ = self.create_timer(timer_period, self.timer_callback)

    def publish_cart_goal(self):
        robot_state = PoseStamped()
        robot_state.header.frame_id = 'elfin_base_link'
        robot_state.header.stamp = self.get_clock().now().to_msg()
        robot_state.pose.position.x = 0.52
        robot_state.pose.position.y = 0.35
        robot_state.pose.position.z = 0.565
        robot_state.pose.orientation.x = 0.0
        robot_state.pose.orientation.y = 1.0
        robot_state.pose.orientation.z = 0.0
        robot_state.pose.orientation.w = 0.0
        
        self.publisher_cart.publish(robot_state)

    def timer_callback(self):
        self.publish_cart_goal()

def main(args=None):
    rclpy.init(args=args)
    cart_goal_publisher = CartGoalPublisher()
    rclpy.spin(cart_goal_publisher)
    cart_goal_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()