"""Gate Nav2, manual and velocity-following commands to the managed base.

Nav2 keeps /cmd_vel. The base in the managed robot launch consumes only
/cmd_vel_selected. Standalone base.launch.py retains its original /cmd_vel input.
"""

import json
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from drive_selector import DriveSelector


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        self.selector = DriveSelector(
            self.declare_parameter('teleop_timeout', 0.5).value,
            self.declare_parameter('following_timeout', 0.25).value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_selected', 1)
        self.mode_pub = self.create_publisher(String, '/navigation/drive_mode', latched)
        self.following_status_pub = self.create_publisher(String, '/person_following/status', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_nav2, 1)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.on_teleop, 1)
        self.create_subscription(String, '/person_following/velocity_command', self.on_following, 1)
        self.create_subscription(String, '/person_following/backend', self.on_backend, latched)
        self.create_subscription(String, '/middleman/mode', self.on_middleman_mode, 10)
        self.create_subscription(String, '/navigation/drive_mode_command', self.on_command, 10)
        self.create_subscription(String, '/navigation/cancel', self.on_cancel, 10)
        self.create_service(Trigger, '/person_following/velocity_gate_ready', self.on_ready)
        self.cancel_to_pose = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.cancel_through_poses = self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.watchdog, clock=self.steady)
        self.announce()

    def publish(self, command):
        if command is not None:
            msg = Twist()
            msg.linear.x, msg.angular.z = command
            self.cmd_pub.publish(msg)

    def announce(self):
        self.publish((0.0, 0.0))
        if self.selector.mode != 'auto':
            self.cancel_nav2_goals()
        self.mode_pub.publish(String(data=self.selector.mode))
        self.get_logger().info(f'Drive source: {self.selector.mode}; following backend: {self.selector.backend}')

    def cancel_nav2_goals(self):
        for client in (self.cancel_to_pose, self.cancel_through_poses):
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())

    def on_middleman_mode(self, msg):
        try:
            changed = self.selector.mode_command(json.loads(msg.data))
        except (ValueError, TypeError):
            self.selector.suspend()
            changed = True
        if changed:
            self.announce()

    def on_backend(self, msg):
        try:
            changed = self.selector.set_backend(msg.data)
        except ValueError:
            self.selector.suspend()
            changed = True
        if changed:
            self.announce()

    def on_command(self, msg):
        try:
            self.selector.manual_command(msg.data.strip().lower())
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return
        self.announce()

    def on_cancel(self, _msg):
        self.selector.suspend()
        self.announce()

    def on_ready(self, _request, response):
        response.success = self.cmd_pub.get_subscription_count() > 0
        response.message = 'Drive selector ready' if response.success else 'No base subscriber on /cmd_vel_selected'
        return response

    def on_nav2(self, msg):
        self.publish(self.selector.velocity('nav2', msg.linear.x, msg.angular.z, time.monotonic()))

    def on_teleop(self, msg):
        self.publish(self.selector.velocity('manual', msg.linear.x, msg.angular.z, time.monotonic()))

    def on_following(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('Velocity candidate must be an object')
            self.publish(self.selector.velocity('velocity', data.get('linear_mps'), data.get('angular_rps'),
                                                time.monotonic(), data.get('request_id')))
        except (ValueError, TypeError):
            if self.selector.mode == 'following':
                self.publish((0.0, 0.0))

    def watchdog(self):
        mode, request_id = self.selector.mode, self.selector.request_id
        command = self.selector.watchdog(time.monotonic())
        self.publish(command)
        if command is not None and mode == 'following':
            self.cancel_nav2_goals()
            self.mode_pub.publish(String(data=self.selector.mode))
            self.following_status_pub.publish(String(data=json.dumps(dict(
                request_id=request_id, state='IDLE', event='input_stale', target_id=None,
                backend='velocity', navigation='velocity', navigation_pending=False))))
            self.get_logger().error('Velocity-following command stream stopped; drive session disabled')


def main():
    rclpy.init()
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish((0.0, 0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
