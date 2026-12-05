#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        video_path = self.get_parameter('video_path').value
        self.cap = cv2.VideoCapture(video_path)
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))

        moments = cv2.moments(mask)
        cmd = Twist()

        if moments['m00'] > 500:
            cx = int(moments['m10'] / moments['m00'])
            _ = cx - (w // 2)

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = VisionControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()