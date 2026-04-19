#!/usr/bin/env python3
"""
Publishes initial pose to /initialpose repeatedly until AMCL
confirms localisation by publishing on /amcl_pose.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPoseSetter(Node):

    def __init__(self):
        super().__init__('initial_pose_setter')

        self._pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        # Subscribe to amcl_pose to know when localisation succeeds
        self._localised = False
        self._sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._amcl_cb,
            10)

        # Wait 12s for AMCL to reach active state, then start retrying
        self._started = False
        self.create_timer(12.0, self._start_publishing)
        self.get_logger().info('Waiting 12s for AMCL to activate...')

    def _start_publishing(self):
        """Called once after initial delay — starts the retry timer."""
        if not self._started:
            self._started = True
            # Publish immediately then retry every 3s until localised
            self._publish()
            self.create_timer(3.0, self._retry)

    def _retry(self):
        if not self._localised:
            self.get_logger().info('AMCL not yet localised — retrying...')
            self._publish()

    def _publish(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp    = self.get_clock().now().to_msg()

        msg.pose.pose.position.x    = 0.0
        msg.pose.pose.position.y    = 0.0
        msg.pose.pose.position.z    = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = 0.0
        msg.pose.pose.orientation.w = 1.0

        # Covariance — small = high confidence
        msg.pose.covariance[0]  = 0.25
        msg.pose.covariance[7]  = 0.25
        msg.pose.covariance[35] = 0.07

        self._pub.publish(msg)
        self.get_logger().info('Initial pose published to AMCL')

    def _amcl_cb(self, msg):
        if not self._localised:
            self._localised = True
            self.get_logger().info(
                'AMCL localised successfully — initial pose accepted')


def main(args=None):
    rclpy.init(args=args)
    node = InitialPoseSetter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
