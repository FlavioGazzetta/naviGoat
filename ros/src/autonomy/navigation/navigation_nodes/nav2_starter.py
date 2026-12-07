"""Starts Nav2 once the robot knows where it is. Started by launch/navigation_robot.launch.py.

Nav2 needs the robot's position (map -> odom -> base_link) to start. Left to itself it waits a minute for it, gives up
and never tries again: with the base switched on later, or the lidar, every goal was rejected ("Action server is
inactive") until the launch was restarted. So the launch starts Nav2 switched off (autostart:=false), and this node
switches it on as soon as the position is there, however long that takes.
"""

import signal

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes  # Nav2's on/off switch
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class Nav2Starter(Node):
    def __init__(self):
        super().__init__('nav2_starter')
        self.asked = False  # whether Nav2 has been told to start
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.manage = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.create_timer(1.0, self.check)

    def check(self):
        """Once a second: is everything there that Nav2 needs?"""
        if self.asked:
            return
        missing = None
        if not self.tf_buffer.can_transform('odom', 'base_link', Time()):
            missing = 'the base (is it switched on?)'
        elif not self.tf_buffer.can_transform('map', 'base_link', Time()):
            missing = "the robot's position from RTAB-Map (is the lidar on?)"
        elif not self.manage.service_is_ready():
            missing = "Nav2's lifecycle manager"
        if missing:
            self.get_logger().info(f'Nav2 starts once there is {missing}', throttle_duration_sec=15.0)
            return
        self.asked = True
        self.get_logger().info('The robot knows where it is: starting Nav2.')
        request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        self.manage.call_async(request).add_done_callback(self.started)

    def started(self, future):
        if future.exception() is None and future.result().success:
            self.get_logger().info('Nav2 is running.')
        else:
            self.get_logger().error('Nav2 did not start (see its errors above). Restart the launch.')


def main():
    rclpy.init()
    node = Nav2Starter()
    try:
        rclpy.spin(node)
    except BaseException:  # Ctrl+C, the launch file stopping us, or a real error (as in map_manager.py)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
