"""Person following without Nav2, driving like the joystick: in follow mode it steers straight at the person the
camera sees and stays 40 cm behind them. Started by bringup/launch/jetson1_navigation.launch.py.

"Pete, follow the person in front of me" -> mode_manager switches to follow mode -> this node picks the closest person
within max_distance (2.5 m) and drives after them until "stop" or another mode. If it loses them it stands still and
waits, then carries on when they (or someone else within 2.5 m) are seen again. It never reverses and, like the
joystick, it doesn't steer around obstacles: the person in front walks where the robot fits.

Without voice:

    ros2 topic pub --once /navigation/drive_mode_command std_msgs/msg/String "{data: follow}"    # "auto" to stop
"""

# ok so before this, following went through Nav2: Jetson 2 turned the person into a goal twice a second and Nav2 planned
# a path to each one. That kept stopping: a person out of sight for a moment ended following, and Nav2 gave up on goals
# right next to the person (they're an obstacle in its costmap). This is the simple version, a rover ten times a
# second: turn towards the person, and drive until the front is 40 cm behind them.

import json  # the tracker sends the people it sees as a JSON string
import math
import signal  # only used at the very end, to stop cleanly

import rclpy
from geometry_msgs.msg import PointStamped, Twist  # Twist = a speed: linear.x forward, angular.z turning
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point  # moves a point from one frame into another
from tf2_ros import Buffer, TransformException, TransformListener  # TF = the thing that knows where every frame is


def ramp(current, wanted, step):
    """Go from current to wanted, at most `step` faster each time: speeding up is gradual, slowing down immediate."""
    if current * wanted < 0:
        current = 0.0  # changing direction: stop going the old way at once
    if abs(wanted) <= abs(current):
        return wanted  # slower than now (or the same): straight away
    return current + max(-step, min(step, wanted - current))


class PersonFollower(Node):
    def __init__(self):
        super().__init__('person_follower')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.gap = p('gap', 0.40)  # m between the robot's front and the person
        self.front = p('front', 0.31)  # m from the robot's centre to its front (the footprint in nav2_params.yaml)
        self.max_distance = p('max_distance', 2.5)  # m: only start following someone this close, not people far away
        self.keep_distance = p('keep_distance', 3.5)  # m: the person we follow is kept up to here, then we wait
        self.lost_after = p('lost_after', 0.7)  # s without seeing them before we stand still (the camera sees ~5 a second)
        self.max_age = p('max_age', 1.0)  # s: older pictures are ignored (usually ~0.3 s; after boot the tracker lags)
        self.max_speed = p('max_speed', 0.6)  # m/s (Nav2 goes up to 0.7)
        self.max_turn = p('max_turn', 0.8)  # rad/s (the joystick's fastest)
        self.speed_gain = p('speed_gain', 1.0)  # m/s for each metre too far: 1.0 slows down over the last 0.6 m
        self.turn_gain = p('turn_gain', 1.5)  # rad/s for each radian they're off to the side
        self.accel = p('accel', 0.8)  # m/s per second when speeding up (slowing down is immediate)
        self.turn_accel = p('turn_accel', 2.0)  # rad/s per second when turning faster

        self.odom_frame, self.base_frame, self.camera_frame = 'odom', 'base_link', 'camera_link'
        self.active = False  # whether mode_manager is in follow mode
        self.target_id = None  # the tracker's number for the person we follow
        self.person = None  # where they were last seen, (x, y) in odom
        self.seen_at = 0.0  # when that was, in seconds
        self.waiting = True  # True while there's nobody to follow (only used to log the changes)
        self.speed, self.turn = 0.0, 0.0  # the last speeds we sent

        # TF: to know where the camera was when it took the picture, and where the robot is now
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # our speeds go to mode_manager, which only passes them to the wheels in follow mode
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_follow', 10)
        # mode_manager's mode is latched: we get it even if it was sent before we started
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/navigation/drive_mode', self.on_drive_mode, latched)
        self.create_subscription(String, '/social_perception/tracks', self.on_tracks, 10)

        # 10 times a second, work out the speeds
        self.create_timer(0.1, self.drive)
        self.get_logger().info(f'Ready: in follow mode, follows the closest person within {self.max_distance} m, '
                               f'{self.gap * 100:.0f} cm behind them.')

    def seconds(self):
        # the time now, in seconds
        return self.get_clock().now().nanoseconds / 1e9

    def transform(self, target, source, stamp):
        """TF's transform from source to target at that time, the latest one if TF doesn't have it, or None."""
        # like in places_node: if that exact time is missing (a tiny bit too new), the latest one is close enough
        if not self.tf_buffer.can_transform(target, source, stamp):
            stamp = Time()
        try:
            return self.tf_buffer.lookup_transform(target, source, stamp)
        except TransformException:
            return None  # TF isn't up yet: try again with the next picture

    # --- topics ---

    def on_drive_mode(self, msg):
        active = msg.data == 'follow'
        if active and not self.active:
            # a new follow: pick someone again, the person from last time may be gone
            self.target_id, self.person, self.waiting = None, None, True
            self.get_logger().info(f'Follow mode: looking for someone within {self.max_distance} m.')
        elif self.active and not active:
            self.get_logger().info('Follow mode off.')
        self.active = active
        self.speed, self.turn = 0.0, 0.0

    def on_tracks(self, msg):
        """The people in the latest picture, relative to the camera (x forward, y left): remember the one we follow."""
        if not self.active:
            return
        try:
            data = json.loads(msg.data)
            stamp = Time(seconds=float(data['stamp_sec']))  # when the picture was taken
        except (ValueError, KeyError, TypeError):
            return
        # just after boot the tracker falls behind and sends pictures up to 15 s old: don't chase where people were then
        if self.seconds() - stamp.nanoseconds / 1e9 > self.max_age:
            return
        # the picture is ~0.3 s old by now and the robot may have turned since. So we put the people in odom using
        # where the camera was WHEN IT TOOK THE PICTURE, otherwise a turning robot would see them further round than
        # they are and overshoot
        camera = self.transform(self.odom_frame, self.camera_frame, stamp)
        robot = self.transform(self.odom_frame, self.base_frame, stamp)
        if camera is None or robot is None:
            return
        rx, ry = robot.transform.translation.x, robot.transform.translation.y

        # everyone the tracker actually saw in this picture (not the ones it only guesses), in odom, with their distance
        people = {}
        for track in data.get('tracks', []):
            if not track.get('observed'):
                continue
            point = PointStamped()
            point.point.x, point.point.y = float(track['x']), float(track['y'])
            p = do_transform_point(point, camera).point
            people[track['id']] = (p.x, p.y, math.hypot(p.x - rx, p.y - ry))

        if self.target_id in people and people[self.target_id][2] <= self.keep_distance:
            chosen = self.target_id  # the same person as before, still in range
        else:
            # the first time, or we lost them: the closest one within max_distance, if there is one
            close = [i for i in people if people[i][2] <= self.max_distance]
            if not close:
                return
            chosen = min(close, key=lambda i: people[i][2])
            if chosen != self.target_id:
                self.get_logger().info(f'Following person {chosen}, {people[chosen][2]:.1f} m away.')
        self.target_id = chosen
        self.person = people[chosen][:2]
        self.seen_at = self.seconds()

    # --- driving ---

    def drive(self):
        if not self.active:
            return  # mode_manager wouldn't pass our speeds on anyway
        speed, turn = 0.0, 0.0  # nobody to follow: stand still

        seen = self.person is not None and self.seconds() - self.seen_at < self.lost_after
        if not seen and not self.waiting:
            self.get_logger().info('Lost them: standing still until they are back.')
        self.waiting = not seen
        robot = self.transform(self.base_frame, self.odom_frame, Time()) if seen else None
        if robot is not None:
            # where the person is now relative to the robot: x ahead, y to the left
            point = PointStamped()
            point.point.x, point.point.y = self.person
            p = do_transform_point(point, robot).point
            bearing = math.atan2(p.y, p.x)  # how far to the side, in radians (left +)
            too_far = math.hypot(p.x, p.y) - self.front - self.gap  # metres more than 40 cm from the front

            # turn towards them, harder the further to the side they are. Nearly straight ahead (3 deg): don't bother
            if abs(bearing) > math.radians(3):
                turn = max(-self.max_turn, min(self.max_turn, self.turn_gain * bearing))
            # drive if they're more than 5 cm too far, slower when they're to the side, and over 40 deg to the side
            # only turn. Too close: just stop, never back up (someone may be behind)
            if too_far > 0.05 and abs(bearing) < math.radians(40):
                speed = min(self.max_speed, self.speed_gain * too_far) * math.cos(bearing)

        # speed up gently, so the robot doesn't jerk
        self.speed = ramp(self.speed, speed, self.accel * 0.1)
        self.turn = ramp(self.turn, turn, self.turn_accel * 0.1)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = self.speed, self.turn
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()  # start ROS in this program
    node = PersonFollower()
    try:
        rclpy.spin(node)  # keeps the node running, and calls our functions when messages and the timer come
    except BaseException:  # Ctrl+C, the launch file stopping us, or a real error
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch sends Ctrl+C a second time: ignore it
        if rclpy.ok():  # ROS is still running, so this is a real error: show it
            raise


# this runs main() when the file is started with: python3 person_follower.py
if __name__ == '__main__':
    main()
