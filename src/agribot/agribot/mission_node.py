#!/usr/bin/env python3
"""
Mission orchestrator — drives the robot to each waypoint,
triggers the arm pick sequence, then advances to the next.

Threading-free implementation: uses a SingleThreadedExecutor
and executor.spin_until_future_complete() throughout.
"""

import time
import math
import yaml

import rclpy
from rclpy.node             import Node
from rclpy.action           import ActionClient
from rclpy.executors        import SingleThreadedExecutor
from geometry_msgs.msg      import PoseStamped
from nav2_msgs.action       import NavigateToPose
from trajectory_msgs.msg    import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg           import Float64MultiArray
from builtin_interfaces.msg import Duration as RosDuration
from ament_index_python.packages import get_package_share_directory


# ── Arm joint positions (radians) ────────────────────────────────────
# Order: waist, shoulder, elbow, wrist
HOME_POSE   = [0.00,  0.00,  0.00,  0.00]
REACH_POSE  = [0.00,  0.40, -0.30, -0.10]   # extend toward cone top
LIFT_POSE   = [0.00,  0.20, -0.10,  0.00]   # lift after grab

GRIPPER_OPEN   = [0.025, 0.025]   # fully open  (metres)
GRIPPER_CLOSED = [0.000, 0.000]   # fully closed


class MissionNode(Node):

    def __init__(self, executor: SingleThreadedExecutor):
        super().__init__('mission_node')
        self._executor = executor

        # Nav2 action client
        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')

        # Arm trajectory publisher
        self._arm_pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10)

        # Gripper publisher
        self._grip_pub = self.create_publisher(
            Float64MultiArray,
            '/gripper_controller/commands',
            10)

        # Load waypoints
        pkg     = get_package_share_directory('agribot')
        wp_file = pkg + '/config/nav2/waypoints.yaml'
        with open(wp_file, 'r') as f:
            data = yaml.safe_load(f)
        self._waypoints = data['waypoints']
        self.get_logger().info(
            f'Loaded {len(self._waypoints)} waypoints')

    # ── Spin helper ──────────────────────────────────────────────────

    def _spin_future(self, future, timeout_sec=60.0):
        """Spin the executor until future is done or timeout."""
        self._executor.spin_until_future_complete(
            future, timeout_sec=timeout_sec)

    # ── Navigation ───────────────────────────────────────────────────

    def navigate_to(self, x, y, yaw):
        self.get_logger().info(
            f'Navigating to x={x:.2f} y={y:.2f} yaw={yaw:.2f}')

        # Wait for Nav2 action server
        self.get_logger().info('Waiting for navigate_to_pose server...')
        while not self._nav_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('...still waiting')

        # Build goal
        goal                             = NavigateToPose.Goal()
        goal.pose                        = PoseStamped()
        goal.pose.header.frame_id        = 'map'
        goal.pose.header.stamp           = self.get_clock().now().to_msg()
        goal.pose.pose.position.x        = float(x)
        goal.pose.pose.position.y        = float(y)
        goal.pose.pose.position.z        = 0.0
        goal.pose.pose.orientation.z     = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w     = math.cos(float(yaw) / 2.0)

        # Send goal
        send_future = self._nav_client.send_goal_async(goal)
        self._spin_future(send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Navigation goal rejected')
            return False

        self.get_logger().info('Goal accepted — navigating...')

        # Wait for result — allow up to 5 minutes per waypoint
        result_future = goal_handle.get_result_async()
        self._spin_future(result_future, timeout_sec=300.0)

        self.get_logger().info('Waypoint reached')
        return True

    # ── Arm helpers ──────────────────────────────────────────────────

    def _send_arm(self, positions, duration_sec=2.0):
        msg             = JointTrajectory()
        msg.joint_names = [
            'waist_joint', 'shoulder_joint',
            'elbow_joint',  'wrist_joint']
        pt                 = JointTrajectoryPoint()
        pt.positions       = [float(p) for p in positions]
        pt.time_from_start = RosDuration(sec=int(duration_sec))
        msg.points         = [pt]
        self._arm_pub.publish(msg)
        # Spin while waiting so callbacks stay alive
        self._spin_for(duration_sec + 0.5)

    def _send_gripper(self, positions):
        msg      = Float64MultiArray()
        msg.data = [float(p) for p in positions]
        self._grip_pub.publish(msg)
        self._spin_for(1.0)

    def _spin_for(self, seconds: float):
        """Spin the executor for a fixed duration."""
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.get_clock().now().nanoseconds < end:
            self._executor.spin_once(timeout_sec=0.05)

    # ── Pick sequence ────────────────────────────────────────────────

    def pick_sequence(self):
        self.get_logger().info('Starting pick sequence')
        self._send_gripper(GRIPPER_OPEN)      # 1. open gripper
        self._send_arm(REACH_POSE, 2.5)       # 2. reach to cone
        self._send_gripper(GRIPPER_CLOSED)    # 3. close gripper
        self._send_arm(LIFT_POSE,  2.0)       # 4. lift
        self._send_arm(HOME_POSE,  2.0)       # 5. return home
        self.get_logger().info('Pick sequence complete')

    # ── Mission loop ─────────────────────────────────────────────────

    def run(self):
        self.get_logger().info('Mission started')

        for wp in self._waypoints:
            self.get_logger().info(f"── Waypoint: {wp['name']} ──")

            success = self.navigate_to(wp['x'], wp['y'], wp['yaw'])
            if not success:
                self.get_logger().warn(
                    f"Navigation to {wp['name']} failed — skipping")
                continue

            # Settle before pick
            self._spin_for(1.0)
            self.pick_sequence()

        self.get_logger().info('All waypoints complete — mission done')


def main(args=None):
    rclpy.init(args=args)

    executor = SingleThreadedExecutor()
    node     = MissionNode(executor)
    executor.add_node(node)

    # Run mission — blocking, no threads needed
    node.run()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()