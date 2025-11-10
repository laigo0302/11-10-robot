#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class AutoInitialPose(Node):
    def __init__(self):
        super().__init__('auto_initial_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('attempts', 5)
        self.declare_parameter('period', 1.0)

        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.attempt = 0
        period = float(self.get_parameter('period').value)
        self.timer = self.create_timer(period, self.publish_pose)
        # 立即发布一次
        self.publish_pose()

    def publish_pose(self):
        max_attempts = int(self.get_parameter('attempts').value)
        if self.attempt >= max_attempts:
            self.timer.cancel()
            return

        frame = self.get_parameter('frame_id').value
        base_frame = self.get_parameter('base_frame').value
        x = float(self.get_parameter('x').value)
        y = float(self.get_parameter('y').value)
        yaw = float(self.get_parameter('yaw').value)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)

        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.1
        msg.pose.covariance = cov

        self.pub.publish(msg)
        self.attempt += 1
        self.get_logger().info(
            f'自动定位：第 {self.attempt}/{max_attempts} 次发布初始位姿 (x={x:.2f}, y={y:.2f}, yaw={yaw:.2f})'
        )

        if self.attempt >= max_attempts:
            self.timer.cancel()


def main():
    rclpy.init()
    node = AutoInitialPose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


