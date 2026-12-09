#!/usr/bin/env python3
"""Makes the robot drive while following: hands person following's spots to navigation, the way object detection hands
it an object's position.

Person following (autonomy/person_following, run as a preview) works out a spot 0.7 m short of the person, relative to
the camera (about 40 cm between the robot's front and them: follow_distance in jetson2_perception.launch.py), and
publishes it on /person_following/goal_preview. This node passes each spot on to
/navigation/goto_point, where navigation's places node puts it on the map with the robot's own transforms and sends
Nav2 there; a newer spot replaces the one being driven to. When following ends (the person is lost, "stop", another
mode) it sends /navigation/cancel, so the robot does not finish the drive to the last spot.

Following goes on until "stop": the follow node ends its session by itself when it loses the person or the tracker's
results arrive late, and would then wait for a new "follow me". While the middleman's mode is still "follow", this node
switches it back on (/person_following/set_enabled), so the robot stops when it loses the person and carries on with
the nearest person as soon as someone is seen again.

Navigation does the map work on its own machine, so nothing here needs the map, Nav2 or the robot's transforms.
"""

import json

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class FollowToNavigation(Node):
    def __init__(self):
        super().__init__('follow_to_navigation')
        self.following = False  # a spot was sent and following has not ended since
        self.wanted = False  # the middleman's mode is "follow": keep following until it is anything else
        self.state = None  # the follow node's last state
        self.enable = self.create_client(SetBool, '/person_following/set_enabled')
        self.goto_pub = self.create_publisher(PointStamped, '/navigation/goto_point', 10)
        self.cancel_pub = self.create_publisher(String, '/navigation/cancel', 10)
        self.create_subscription(PoseStamped, '/person_following/goal_preview', self.on_spot, 10)
        self.create_subscription(String, '/person_following/status', self.on_status, 10)
        self.create_subscription(String, '/middleman/mode', self.on_mode, 10)
        self.create_timer(1.0, self.keep_following)
        self.get_logger().info('Following drives: its spots go to /navigation/goto_point.')

    def on_spot(self, msg):
        point = PointStamped()
        # no time in it: navigation then uses where the camera is now. The spot is at most half a second old, and a time
        # from this machine's clock would be refused if the two machines' clocks differ
        point.header.frame_id = msg.header.frame_id
        point.point.x, point.point.y = msg.pose.position.x, msg.pose.position.y
        self.following = True
        self.goto_pub.publish(point)

    def on_mode(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.wanted = data.get('mode') == 'follow' and not data.get('stop')

    def on_status(self, msg):
        try:
            self.state = json.loads(msg.data).get('state')
        except ValueError:
            return
        if self.following and self.state == 'IDLE':  # not while the person is only briefly out of sight
            self.following = False
            self.cancel_pub.publish(String(data='following ended'))
            self.get_logger().info('Following ended: told navigation to stop.')

    def keep_following(self):
        """Once a second: the session ended by itself but nobody said stop, so start a new one."""
        if self.wanted and self.state == 'IDLE' and self.enable.service_is_ready():
            self.enable.call_async(SetBool.Request(data=True))
            self.get_logger().info('Still in follow mode: looking for the person again.', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = FollowToNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
