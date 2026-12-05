#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def main():
    rclpy.init()
    # Implement your BasicNavigator waypoint execution and /pause_nav interrupt handler here
    rclpy.shutdown()


if __name__ == '__main__':
    main()