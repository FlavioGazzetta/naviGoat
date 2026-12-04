#!/usr/bin/env python3
"""The GPS receiver's driver: reads the module on the Jetson's serial pins and publishes its position on /gps/fix
(sensor_msgs/NavSatFix), where the GPS layer (autonomy/gps) listens.

The module (a u-blox NEO board: VCC, GND, TX, RX) is wired to the 40-pin header: VCC to pin 1 (3.3 V), GND to pin 6,
its TX to pin 10 and its RX to pin 8. That UART is /dev/ttyTHS1, and the module talks at 9600 baud. It sends NMEA
sentences once a second; the GGA sentence carries the position, the number of satellites and how good the fix is.

A message goes out for every GGA sentence, also without a fix (status -1, no position), so the GPS layer can tell
"the receiver is there but sees no sky" from "no receiver". Indoors there is no fix; by a window or outside it takes a
few minutes after power-on.

    python3 gps_serial.py                       /dev/ttyTHS1 at 9600 baud
    python3 gps_serial.py --port /dev/ttyUSB0   a USB receiver
"""

import argparse
import time

import rclpy
import serial
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus

# How far off one metre of "dilution" puts the position, in metres: a plain receiver without corrections
METRES_PER_HDOP = 5.0


def checksum_ok(sentence):
    """True if the two hex digits after * match the XOR of the characters between $ and *."""
    body, star, given = sentence[1:].partition('*')
    if not star:
        return False
    value = 0
    for character in body:
        value ^= ord(character)
    try:
        return value == int(given[:2], 16)
    except ValueError:
        return False


def degrees(value, hemisphere):
    """NMEA's ddmm.mmmm (or dddmm.mmmm) as degrees, negative for south and west."""
    whole, minutes = divmod(float(value), 100.0)
    result = whole + minutes / 60.0
    return -result if hemisphere in ('S', 'W') else result


def parse_gga(sentence):
    """(has_fix, latitude, longitude, altitude, hdop, satellites) from a GGA sentence, or None if it is not one or is
    damaged. Without a fix the position values are 0."""
    if not sentence.startswith('$') or sentence[3:6] != 'GGA' or not checksum_ok(sentence):
        return None
    fields = sentence.split('*')[0].split(',')
    if len(fields) < 10:
        return None
    try:
        satellites = int(fields[7] or 0)
        if fields[6] in ('', '0') or not fields[2] or not fields[4]:
            return False, 0.0, 0.0, 0.0, 99.0, satellites
        return (True, degrees(fields[2], fields[3]), degrees(fields[4], fields[5]), float(fields[9] or 0.0),
                float(fields[8] or 99.0), satellites)
    except ValueError:
        return None


class GpsSerial(Node):
    def __init__(self, args):
        super().__init__('gps_serial')
        self.args = args
        self.port = None
        self.had_fix = None  # None until the first sentence, so the first state is always logged
        self.publisher = self.create_publisher(NavSatFix, args.topic, qos_profile_sensor_data)

    def open(self):
        """Open the serial port, waiting for it if the receiver is not there yet (a USB one plugged in later)."""
        while rclpy.ok() and self.port is None:
            try:
                self.port = serial.Serial(self.args.port, self.args.baud, timeout=2.0)
                self.get_logger().info(f'GPS receiver on {self.args.port} at {self.args.baud} baud, publishing {self.args.topic}.')
            except serial.SerialException as error:
                self.get_logger().warn(f'No GPS receiver on {self.args.port} yet ({error}).', throttle_duration_sec=30.0)
                time.sleep(2.0)

    def run(self):
        self.open()
        last_data = time.monotonic()
        while rclpy.ok():
            try:
                line = self.port.readline().decode('ascii', errors='ignore').strip()
            except serial.SerialException as error:  # unplugged: open it again
                self.get_logger().warn(f'GPS receiver lost ({error}).')
                self.port = None
                self.open()
                continue
            if not line:
                if time.monotonic() - last_data > 10.0:
                    self.get_logger().warn('The GPS receiver sends nothing: check its wiring (its TX to pin 10) and power.',
                                           throttle_duration_sec=30.0)
                continue
            last_data = time.monotonic()
            parsed = parse_gga(line)
            if parsed is not None:
                self.publish(*parsed)

    def publish(self, has_fix, latitude, longitude, altitude, hdop, satellites):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.frame
        msg.status.service = NavSatStatus.SERVICE_GPS
        if has_fix:
            msg.status.status = NavSatStatus.STATUS_FIX
            msg.latitude, msg.longitude, msg.altitude = latitude, longitude, altitude
            variance = (hdop * METRES_PER_HDOP) ** 2
            msg.position_covariance = [variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, 4.0 * variance]
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        else:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = msg.longitude = msg.altitude = float('nan')
        self.publisher.publish(msg)
        if has_fix != self.had_fix:
            self.had_fix = has_fix
            if has_fix:
                self.get_logger().info(f'GPS fix: {latitude:.5f}, {longitude:.5f} from {satellites} satellites.')
            else:
                self.get_logger().info(f'No GPS fix yet ({satellites} satellites): the receiver needs to see the sky.')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--port', default='/dev/ttyTHS1', help='the serial port the receiver is on')
    parser.add_argument('--baud', type=int, default=9600)
    parser.add_argument('--topic', default='/gps/fix')
    parser.add_argument('--frame', default='gps')
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = GpsSerial(args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
