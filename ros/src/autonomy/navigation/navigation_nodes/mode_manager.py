"""Decides who drives the robot: Nav2 (auto) or a teleop (manual). Started by bringup/launch/robot.launch.py.

"Pete, manual mode" switches to manual, any other mode switches back to auto. Without voice:
/navigation/drive_mode_command ("manual" or "auto"). Teleop sends to /cmd_vel_teleop, e.g. from the laptop:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
"""

# ok so the problem this solves: Nav2 and a teleop both want to send speeds to the base on /cmd_vel. Before, the only
# way to drive by hand was to start without Nav2 (teleop:=true). Now everything runs all the time, and this node is the
# switch: in auto it ignores the teleop, in manual it cancels Nav2's goals and passes the teleop's speeds to the base.

import json  # the middleman sends its mode as a JSON string
import signal  # only used at the very end, to stop cleanly

import rclpy
from action_msgs.srv import CancelGoal  # the service every ROS action has to cancel its goals
from geometry_msgs.msg import Twist  # a speed: linear.x forward, angular.z turning
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        # if the teleop goes quiet for this long (laptop unplugged...), the wheels are stopped
        self.teleop_timeout = self.declare_parameter('teleop_timeout', 0.5).value

        self.mode = 'auto'  # Nav2 drives until someone asks for manual mode
        self.last_teleop = 0.0  # when the last teleop speed came, in seconds
        self.moving = False  # whether the last speed we sent to the base wasn't zero

        # publishers: the speeds for the base, and the current mode (latched, so RViz or a late node still gets it)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/navigation/drive_mode', latched)

        # subscribers: the middleman's mode, the manual switch, and the teleop's speeds
        self.create_subscription(String, '/middleman/mode', self.on_middleman_mode, 10)
        self.create_subscription(String, '/navigation/drive_mode_command', self.on_command, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.on_teleop, 10)

        # to cancel Nav2's goals: one client for each of its two navigators. Sending an empty request cancels all the
        # goals, whoever sent them (places_node, following, the GPS layer)
        self.cancel_to_pose = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.cancel_through_poses = self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')

        # 10 times a second, check that the teleop is still talking
        self.create_timer(0.1, self.check_teleop)
        self.mode_pub.publish(String(data=self.mode))
        self.get_logger().info('Drive mode: auto. The teleop on /cmd_vel_teleop only drives in manual mode.')

    def seconds(self):
        # the time now, in seconds
        return self.get_clock().now().nanoseconds / 1e9

    def set_mode(self, mode):
        """Switch to 'auto' or 'manual'."""
        if mode == self.mode:
            return  # nothing to do
        self.mode = mode
        if mode == 'manual':
            # Nav2 has to let go of the base first, otherwise it keeps sending its own speeds
            self.cancel_nav2_goals()
        else:
            # back to auto: don't leave the wheels turning on the last key press
            self.stop_wheels()
        self.mode_pub.publish(String(data=mode))
        self.get_logger().info(f'Drive mode: {mode}')

    def cancel_nav2_goals(self):
        for client in (self.cancel_to_pose, self.cancel_through_poses):
            # if Nav2 isn't running there's nothing to cancel
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())

    def stop_wheels(self):
        # a Twist that we don't fill in is all zeros: stand still
        self.cmd_pub.publish(Twist())
        self.moving = False

    # --- topics ---

    def on_middleman_mode(self, msg):
        """The middleman's mode, JSON {"mode", "target", "stop", ...}. Manual mode -> manual, everything else -> auto."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return  # not JSON: ignore it
        if data.get('mode') == 'manual' and not data.get('stop'):
            self.set_mode('manual')
        else:
            # "take me to...", "follow me", "stop", "exit manual mode"...: Nav2 drives again
            self.set_mode('auto')

    def on_command(self, msg):
        # the same switch without voice: "manual" or "auto"
        mode = msg.data.strip().lower()
        if mode in ('manual', 'auto'):
            self.set_mode(mode)
        else:
            self.get_logger().warning(f'Unknown drive mode {msg.data!r}, use "manual" or "auto"')

    def on_teleop(self, msg):
        # outside manual mode the teleop is ignored, so a stray key press can't move the robot
        if self.mode != 'manual':
            return
        self.last_teleop = self.seconds()
        self.cmd_pub.publish(msg)
        self.moving = msg.linear.x != 0.0 or msg.angular.z != 0.0

    def check_teleop(self):
        # the wheels are turning but the teleop has gone quiet: stop them (only once, not every tick)
        if self.moving and self.seconds() - self.last_teleop > self.teleop_timeout:
            self.stop_wheels()


def main():
    rclpy.init()  # start ROS in this program
    node = ModeManager()
    try:
        rclpy.spin(node)  # keeps the node running, and calls our functions when messages and the timer come
    except BaseException:  # Ctrl+C, the launch file stopping us, or a real error
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch sends Ctrl+C a second time: ignore it
        if rclpy.ok():  # ROS is still running, so this is a real error: show it
            raise


# this runs main() when the file is started with: python3 mode_manager.py
if __name__ == '__main__':
    main()
