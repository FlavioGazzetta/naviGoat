#!/usr/bin/env python3
"""
One node for the combined handle: vibration, touch and joystick all on one ESP32-C3 (firmware/handle/handle_combined).
Only one program can open the ESP's port, so this node does the jobs of serial_bridge.py and joystick_manualmode.py
together. Those two files are left as they are, for a handle or a joystick on its own.

To the ESP:
    /handle/vibration [side, magnitude]  ->  <l:magnitude> or <r:magnitude>     (side 0 = left, 1 = right), as serial_bridge
                                             (swap_vibration_sides:=true sends each one to the other motor, for a
                                             handle whose motors are mounted the other way round)
From the ESP:
    <t:1> / <t:0>  ->  /handle/held true / false                                                   as serial_bridge
    <j:x,y>        ->  Twist on /cmd_vel_teleop (mode_manager uses it only in manual mode)          as joystick_manualmode
    <b:1>          ->  next speed: low -> medium -> high -> low                                     as joystick_manualmode
"""

import re

import rclpy
import serial
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8MultiArray

MSG_RE = re.compile(r"<([a-z]):([^>]*)>")
SPEED_NAMES = ["low", "medium", "high"]


class HandleCombined(Node):
    def __init__(self):
        super().__init__("handle_combined")

        # ---- parameters (override with --ros-args -p name:=value) ----
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        # joystick: the same settings and defaults as joystick_manualmode.py
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_teleop")   # mode_manager's teleop input
        self.declare_parameter("stamped", False)                     # True if the base expects TwistStamped
        self.declare_parameter("linear_speeds", [0.15, 0.3, 0.5])    # m/s at full stick: low, medium, high
        self.declare_parameter("angular_speeds", [0.3, 0.5, 0.8])    # rad/s at full stick: low, medium, high
        self.declare_parameter("start_speed", 0)                     # 0 = low, 1 = medium, 2 = high
        self.declare_parameter("timeout", 0.3)                       # s without <j:..> before stopping
        self.declare_parameter("joy_max", 255)                       # full-stick value sent by the ESP
        # 270 (was 90 with reverse_forward on, copied from joystick_manualmode.py): forward and backward were right
        # but left and right came out the wrong way round. The stick is mounted a quarter turn the other way: 270 gets
        # both right without a swap. Stick forward turns left, right drives forward, back turns right, left reverses
        self.declare_parameter("stick_rotation", 270)                # degrees clockwise: 0, 90, 180 or 270
        self.declare_parameter("reverse_forward", False)             # swap forward and backward (after the turn)
        # true sends each cue to the other motor. It was on for a day (2026-12-10: a left turn was felt on the right of
        # the handle), but on 2026-12-11 the cues came out the wrong way round with it on, so it is off again: side 0
        # goes to the firmware's "l" motors. Turn it on if the motors are mounted or wired the other way round
        self.declare_parameter("swap_vibration_sides", False)

        p = lambda n: self.get_parameter(n).value
        self.port = p("port")
        self.baud = int(p("baud"))
        self.stamped = bool(p("stamped"))
        self.linear_speeds = [float(v) for v in p("linear_speeds")]
        self.angular_speeds = [float(v) for v in p("angular_speeds")]
        self.timeout = float(p("timeout"))
        self.joy_max = float(p("joy_max"))
        self.stick_turns = (int(p("stick_rotation")) // 90) % 4     # how many quarter turns clockwise
        self.reverse_forward = bool(p("reverse_forward"))
        self.swap_vibration_sides = bool(p("swap_vibration_sides"))
        self.levels = min(len(self.linear_speeds), len(self.angular_speeds))
        self.speed = max(0, min(self.levels - 1, int(p("start_speed"))))

        # ---- ROS topics ----
        msg_type = TwistStamped if self.stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, p("cmd_vel_topic"), 10)
        self.held_pub = self.create_publisher(Bool, "/handle/held", 1)
        self.create_subscription(UInt8MultiArray, "/handle/vibration", self.send_vibration, 1)

        self.ser = None
        self.buf = ""
        self.last_joy = self.get_clock().now()
        self.stopped = True

        self.create_timer(0.01, self.read_serial)   # read the ESP 100 times a second
        self.create_timer(0.05, self.watchdog)      # check the joystick is still talking
        self.create_timer(1.0, self.open_port)      # (re)open the port if it isn't open
        self.open_port()
        self.get_logger().info(
            f"Handle: vibration in on /handle/vibration, touch out on /handle/held, "
            f"joystick out on {p('cmd_vel_topic')} (speed {self.speed_name()})"
        )

    # ---------- serial ----------
    def open_port(self):
        if self.ser is not None:
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=1)
            self.buf = ""
            self.get_logger().info(f"Handle connected on {self.port}")
        except serial.SerialException:
            self.ser = None   # not plugged in yet: try again in a second, without filling the log

    def lost_port(self):
        self.get_logger().warn(f"Handle on {self.port} disconnected - stopping")
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.send_twist(0.0, 0.0)

    def read_serial(self):
        if self.ser is None:
            return
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError):
            self.lost_port()
            return
        if not data:
            return
        self.buf += data.decode(errors="ignore")
        # handle every complete <...> message, keep any partial one (up to 64 characters)
        last_end = 0
        for m in MSG_RE.finditer(self.buf):
            self.handle_message(m.group(1), m.group(2))
            last_end = m.end()
        self.buf = self.buf[last_end:][-64:]

    def handle_message(self, kind, value):
        if kind == "t":
            if value in ("0", "1"):
                self.held_pub.publish(Bool(data=(value == "1")))
        elif kind == "j":
            try:
                x, y = (int(v) for v in value.split(","))
            except ValueError:
                return
            self.last_joy = self.get_clock().now()
            m = self.joy_max
            x = max(-m, min(m, x))
            y = max(-m, min(m, y))
            # turn the stick's directions a quarter turn clockwise, once per 90 degrees of stick_rotation. After one
            # turn, forward (0, 1) becomes right (1, 0), right becomes back, back becomes left and left becomes forward
            for _ in range(self.stick_turns):
                x, y = y, -x
            lin = y / m * self.linear_speeds[self.speed]
            # only if forward and backward still come out the wrong way round after the turn (off by default)
            if self.reverse_forward:
                lin = -lin
            ang = -x / m * self.angular_speeds[self.speed]   # stick right -> turn right
            self.send_twist(lin, ang)
        elif kind == "b" and value == "1":
            self.speed = (self.speed + 1) % self.levels      # low -> medium -> high -> low
            self.get_logger().info(f"Speed {self.speed_name()}")

    # ---------- vibration out (same format as serial_bridge.py) ----------
    def send_vibration(self, message):
        if len(message.data) != 2:
            self.get_logger().warning("Expected [side, magnitude] vibration values")
            return
        side, magnitude = message.data
        if side not in (0, 1):
            self.get_logger().warning("Expected side 0 (left) or 1 (right)")
            return
        if self.ser is None:
            return   # handle not connected: nothing to vibrate
        direction = "l" if side == 0 else "r"
        if self.swap_vibration_sides:
            direction = "r" if direction == "l" else "l"   # the motors are mounted the other way round
        try:
            self.ser.write(f"<{direction}:{magnitude}>\n".encode("ascii"))
        except (serial.SerialException, OSError):
            self.lost_port()

    def speed_name(self):
        return SPEED_NAMES[self.speed] if self.speed < len(SPEED_NAMES) else str(self.speed + 1)

    # ---------- safety ----------
    def watchdog(self):
        if self.stopped:
            return
        age = (self.get_clock().now() - self.last_joy).nanoseconds / 1e9
        if age > self.timeout:
            self.get_logger().warn("Joystick messages lost - stopping")
            self.send_twist(0.0, 0.0)

    # ---------- joystick out ----------
    def send_twist(self, lin, ang):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            t = msg.twist
        else:
            msg = Twist()
            t = msg
        t.linear.x = float(lin)
        t.angular.z = float(ang)
        self.cmd_pub.publish(msg)
        self.stopped = (lin == 0.0 and ang == 0.0)

    def close(self):
        # last stop, only while ROS is still running (after Ctrl+C it may already be shut down)
        if rclpy.ok():
            try:
                self.send_twist(0.0, 0.0)
            except Exception:
                pass
        if self.ser is not None:
            self.ser.close()


def main():
    rclpy.init()
    node = HandleCombined()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
