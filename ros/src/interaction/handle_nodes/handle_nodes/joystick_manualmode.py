#!/usr/bin/env python3
import re

import rclpy
import serial
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from std_msgs.msg import Bool

MSG_RE = re.compile(r"<([a-z]):([^>]*)>")


class JoySerialBridge(Node):
    def __init__(self):
        super().__init__("joystick_manualmode")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("stamped", False)       # True if the base expects TwistStamped
        self.declare_parameter("max_linear", 0.3)      # m/s, matches the report's safety cap
        self.declare_parameter("max_angular", 0.6)     # rad/s
        self.declare_parameter("timeout", 0.3)         # s without <j:..> before stopping
        self.declare_parameter("start_manual", False)  # start in manual mode?
        self.declare_parameter("joy_max", 255)         # full-stick value sent by the ESP

        p = lambda n: self.get_parameter(n).value
        self.max_lin = float(p("max_linear"))
        self.max_ang = float(p("max_angular"))
        self.timeout = float(p("timeout"))
        self.stamped = bool(p("stamped"))
        self.manual = bool(p("start_manual"))
        self.joy_max = float(p("joy_max"))

        msg_type = TwistStamped if self.stamped else Twist
        self.cmd_pub = self.create_publisher(msg_type, p("cmd_vel_topic"), 10)
        self.mode_pub = self.create_publisher(Bool, "/manual_mode", 10)

        self.ser = serial.Serial(p("port"), int(p("baud")), timeout=0)
        self.buf = ""
        self.last_joy = self.get_clock().now()
        self.stopped = True

        self.create_timer(0.01, self.read_serial)   
        self.create_timer(0.05, self.watchdog)      
        self.publish_mode()
        self.get_logger().info(
            f"Listening on {p('port')}, manual mode {'ON' if self.manual else 'OFF'} "
            "(press the joystick to toggle)"
        )

    def read_serial(self):
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except serial.SerialException as e:
            self.get_logger().error(f"Serial error: {e}")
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
            if self.manual:
                m = self.joy_max
                x = max(-m, min(m, x))
                y = max(-m, min(m, y))
                lin = y / m * self.max_lin
                ang = -x / m * self.max_ang         
                self.send_twist(lin, ang)
        elif kind == "b" and value == "1":
            self.manual = not self.manual
            self.send_twist(0.0, 0.0)               
            self.publish_mode()
            self.get_logger().info(f"Manual mode {'ON' if self.manual else 'OFF'}")

    
    def watchdog(self):
        if not self.manual or self.stopped:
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

    def publish_mode(self):
        self.mode_pub.publish(Bool(data=self.manual))

    def destroy_node(self):
        try:
            self.send_twist(0.0, 0.0)
            self.ser.close()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = JoySerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
