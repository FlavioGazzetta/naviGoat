#!/usr/bin/env python3
"""
Joystick for manual mode: reads the joystick ESP over USB serial and publishes speeds for the base.

The ESP sends:
    <j:x,y>   stick position, x (right +) and y (forward +) from -joy_max to joy_max, 20 times a second
    <b:1>     stick button pressed (<b:0> released)

This node:
    - turns <j:x,y> into a Twist on /cmd_vel_teleop, all the time. Benoit's mode_manager only passes it to the
      wheels in manual mode ("Pete, manual mode"), so the joystick does nothing in auto
    - turns the stick's directions by `stick_rotation` degrees clockwise first (270 by default, for how the stick is
      mounted: a quarter turn anticlockwise): pushing it forward turns left, right drives forward, back turns right,
      left drives backward. `reverse_forward` swaps forward and backward after that (off by default)
    - cycles the speed low -> medium -> high -> low each time the button is pressed
    - sends a stop if the joystick goes quiet for `timeout` seconds
    - keeps trying to open the port if the ESP is unplugged or plugged in late

Run:
    ros2 run handle_nodes joystick_manualmode
    python3 joystick_manualmode.py --ros-args -p port:=/dev/ttyACM0      (without building)
"""

import re

import rclpy
import serial
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

MSG_RE = re.compile(r"<([a-z]):([^>]*)>")
SPEED_NAMES = ["low", "medium", "high"]


class JoystickManualMode(Node):
    def __init__(self):
        super().__init__("joystick_manualmode")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel_teleop")   
        self.declare_parameter("stamped", False)                     
        self.declare_parameter("linear_speeds", [0.15, 0.3, 0.5])    
        self.declare_parameter("angular_speeds", [0.3, 0.5, 0.8])    
        self.declare_parameter("start_speed", 0)                     # 0 = low, 1 = medium, 2 = high
        self.declare_parameter("timeout", 0.3)                       
        self.declare_parameter("joy_max", 255)
        # 270 (was 90 with reverse_forward on): with 90, forward/backward had to be swapped and then left and right
        # were still the wrong way round. The stick is mounted the other way: 270 gets both right without a swap
        self.declare_parameter("stick_rotation", 270)                # degrees clockwise: 0, 90, 180 or 270
        self.declare_parameter("reverse_forward", False)             # swap forward and backward (after the turn)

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
        levels = min(len(self.linear_speeds), len(self.angular_speeds))
        self.speed = max(0, min(levels - 1, int(p("start_speed"))))
        self.levels = levels

        msg_type = TwistStamped if self.stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, p("cmd_vel_topic"), 10)

        self.ser = None
        self.buf = ""
        self.last_joy = self.get_clock().now()
        self.stopped = True

        self.create_timer(0.01, self.read_serial)   
        self.create_timer(0.05, self.watchdog)      
        self.create_timer(1.0, self.open_port)      
        self.open_port()
        self.get_logger().info(
            f"Publishing on {p('cmd_vel_topic')}, speed {self.speed_name()} "
            "(press the stick to change speed)"
        )

    def open_port(self):
        if self.ser is not None:
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
            self.buf = ""
            self.get_logger().info(f"Joystick connected on {self.port}")
        except serial.SerialException:
            self.ser = None   # not plugged in yet: try again in a second, without filling the log

    def read_serial(self):
        if self.ser is None:
            return
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError):
            self.get_logger().warn(f"Joystick on {self.port} disconnected - stopping")
            self.ser = None
            self.send_twist(0.0, 0.0)
            return
        if not data:
            return
        self.buf += data.decode(errors="ignore")
        
        last_end = 0
        for m in MSG_RE.finditer(self.buf):
            self.handle_message(m.group(1), m.group(2))
            last_end = m.end()
        self.buf = self.buf[last_end:][-64:]

    def handle_message(self, kind, value):
        if kind == "j":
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

    def speed_name(self):
        return SPEED_NAMES[self.speed] if self.speed < len(SPEED_NAMES) else str(self.speed + 1)

    def watchdog(self):
        if self.stopped:
            return
        age = (self.get_clock().now() - self.last_joy).nanoseconds / 1e9
        if age > self.timeout:
            self.get_logger().warn("Joystick messages lost - stopping")
            self.send_twist(0.0, 0.0)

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
        if rclpy.ok():
            try:
                self.send_twist(0.0, 0.0)
            except Exception:
                pass
        if self.ser is not None:
            self.ser.close()


def main():
    rclpy.init()
    node = JoystickManualMode()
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
