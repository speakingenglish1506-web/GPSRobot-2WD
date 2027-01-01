#!/usr/bin/env python3
"""Read REAL UM980 NMEA GGA over serial and publish ROS 2 NavSatFix.

Read-only toward GNSS. Does not command motors, alter the receiver,
or use a simulated GPS position. Requires pyserial and ROS 2 Jazzy.
"""

import math
import time

import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Int8, Float64
from geometry_msgs.msg import Vector3Stamped


def nmea_checksum_ok(sentence):
    if not sentence.startswith('$') or '*' not in sentence:
        return False
    body, supplied = sentence[1:].rsplit('*', 1)
    if len(supplied) != 2:
        return False
    try:
        expected = int(supplied, 16)
    except ValueError:
        return False
    actual = 0
    for char in body:
        actual ^= ord(char)
    return actual == expected


def nmea_coordinate(value, hemisphere, is_latitude):
    if not value or hemisphere not in (('N', 'S') if is_latitude else ('E', 'W')):
        raise ValueError('Missing coordinate or invalid hemisphere')
    degrees_digits = 2 if is_latitude else 3
    if len(value) < degrees_digits + 3:
        raise ValueError('Short coordinate')
    degrees = int(value[:degrees_digits])
    minutes = float(value[degrees_digits:])
    if not math.isfinite(minutes) or minutes < 0.0 or minutes >= 60.0:
        raise ValueError('Invalid minutes')
    coordinate = degrees + minutes / 60.0
    limit = 90 if is_latitude else 180
    if coordinate > limit or (coordinate == limit and minutes > 0.0):
        raise ValueError('Coordinate out of range')
    return -coordinate if hemisphere in ('S', 'W') else coordinate


def parse_gga(sentence):
    """Return (latitude, longitude, ellipsoid_alt_m, quality, sats, hdop), or None."""
    if not nmea_checksum_ok(sentence):
        return None
    fields = sentence[1:sentence.index('*')].split(',')
    if len(fields) < 13 or not fields[0].endswith('GGA'):
        return None
    try:
        quality = int(fields[6] or '0')
        satellites = int(fields[7] or '0')
        hdop = float(fields[8]) if fields[8] else float('nan')
        if quality not in (1, 2, 4, 5):
            return (float('nan'), float('nan'), float('nan'), quality, satellites, hdop)
        lat = nmea_coordinate(fields[2], fields[3], True)
        lon = nmea_coordinate(fields[4], fields[5], False)
        # GGA altitude is above mean sea level; NavSatFix requires WGS84 ellipsoid.
        altitude = float('nan')
        if fields[9] and fields[10] == 'M' and fields[11] and fields[12] == 'M':
            altitude = float(fields[9]) + float(fields[11])
        return (lat, lon, altitude, quality, satellites, hdop)
    except (ValueError, IndexError, OverflowError):
        return None


def parse_rmc(sentence):
    if not nmea_checksum_ok(sentence):
        return None

    fields = sentence[1:sentence.index('*')].split(',')

    if len(fields) < 9 or not fields[0].endswith('RMC'):
        return None

    if fields[2] != 'A':
        return None

    if len(fields) > 12 and fields[12] == 'N':
        return None

    try:
        speed = float(fields[7]) * 0.514444

        if not math.isfinite(speed) or speed < 0:
            return None

        course = float(fields[8])

        if not math.isfinite(course) or not 0 <= course <= 360:
            return None

        yaw = math.radians(90.0 - course)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        return speed, yaw

    except (ValueError, IndexError):
        return None


class Um980NmeaNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_um980_nmea_real')
        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('gps_topic', '/gps/fix')
        self.declare_parameter('frame_id', 'gps_antenna')
        self.port = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        topic = str(self.get_parameter('gps_topic').value)
        if 'sim' in topic.lower():
            raise ValueError('Refusing to publish REAL GNSS to a SIM topic')
        # Reliable publisher matches the existing REAL Firebase bridge subscriber.
        self.fix_publisher = self.create_publisher(NavSatFix, topic, 10)
        self.quality_publisher = self.create_publisher(Int8, '/gpsrobot/real/gnss_quality', 10)
        self.speed_publisher = self.create_publisher(
            Float64, '/gpsrobot/real/gps_speed', 10)

        self.course_publisher = self.create_publisher(
            Float64, '/gpsrobot/real/gps_course_enu', 10)

        self.velocity_publisher = self.create_publisher(
            Vector3Stamped, '/gpsrobot/real/gps_velocity_enu', 10)

        self.device = None
        self.buffer = bytearray()
        self.last_connect_attempt = -10.0
        self.last_log = 0.0
        self.last_quality = None
        self.seen_nmea = set()
        self.create_timer(0.05, self.poll_serial)
        self.get_logger().info(
            f'REAL UM980 -> {topic}; port={self.port}, baud={self.baud}; motors not controlled'
        )

    def connect(self):
        now = time.monotonic()
        if now - self.last_connect_attempt < 2.0:
            return
        self.last_connect_attempt = now
        try:
            self.device = serial.Serial(self.port, self.baud, timeout=0)
            self.buffer.clear()
            self.get_logger().info(f'Serial opened: {self.port}')
        except (serial.SerialException, OSError) as exc:
            self.get_logger().warning(f'Cannot open GNSS port: {type(exc).__name__}: {exc}')

    def poll_serial(self):
        if self.device is None:
            self.connect()
            return
        try:
            waiting = self.device.in_waiting
            if not waiting:
                return
            self.buffer.extend(self.device.read(min(waiting, 8192)))
            if len(self.buffer) > 32768:
                self.buffer.clear()
                self.get_logger().warning('GNSS receive buffer overflow; dropped incomplete data')
                return
            lines = 0
            while b'\n' in self.buffer and lines < 100:
                data, _, tail = self.buffer.partition(b'\n')
                self.buffer = bytearray(tail)
                lines += 1
                if len(data) > 256:
                    continue
                sentence = data.decode('ascii', errors='ignore').strip()
                if nmea_checksum_ok(sentence):
                    name = sentence.split(',')[0]
                    if name not in self.seen_nmea:
                        self.seen_nmea.add(name)
                        self.get_logger().info(f'NMEA DETECTED: {name}')

                if sentence.startswith('$') and sentence[3:6] == 'GGA':
                    parsed = parse_gga(sentence)
                    if parsed is not None:
                        self.publish_gga(parsed)

                elif sentence.startswith('$') and sentence[3:6] == 'RMC':
                    parsed = parse_rmc(sentence)
                    if parsed is not None:
                        self.publish_rmc(parsed)
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'GNSS serial disconnected: {type(exc).__name__}: {exc}')
            try:
                self.device.close()
            except Exception:
                pass
            self.device = None
            self.buffer.clear()

    def publish_rmc(self, parsed):
        speed, yaw = parsed

        speedMsg = Float64()
        speedMsg.data = speed
        self.speed_publisher.publish(speedMsg)

        courseMsg = Float64()
        courseMsg.data = yaw
        self.course_publisher.publish(courseMsg)

        velocity = Vector3Stamped()
        velocity.header.stamp = self.get_clock().now().to_msg()
        velocity.header.frame_id = 'map'
        velocity.vector.x = speed * math.cos(yaw)
        velocity.vector.y = speed * math.sin(yaw)
        velocity.vector.z = 0.0
        self.velocity_publisher.publish(velocity)

    def publish_gga(self, parsed):
        lat, lon, alt, quality, satellites, hdop = parsed
        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self.frame_id
        fix.status.service = 0  # Mixed GN constellation; service combination not inferred.
        valid = quality in (1, 2, 4, 5) and math.isfinite(lat) and math.isfinite(lon)
        fix.status.status = NavSatStatus.STATUS_FIX if valid else NavSatStatus.STATUS_NO_FIX
        fix.latitude = lat if valid else float('nan')
        fix.longitude = lon if valid else float('nan')
        fix.altitude = alt if valid else float('nan')
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.fix_publisher.publish(fix)
        qmsg = Int8()
        qmsg.data = quality
        self.quality_publisher.publish(qmsg)
        now = time.monotonic()
        if quality != self.last_quality or now - self.last_log >= 5.0:
            state = {1: 'SINGLE', 2: 'DGPS', 4: 'RTK_FIXED', 5: 'RTK_FLOAT'}.get(quality, 'NO_FIX')
            if valid:
                self.get_logger().info(
                    f'REAL GPS lat={lat:.8f}, lon={lon:.8f}, '
                    f'GGA={quality}({state}), satellites={satellites}, HDOP={hdop:.2f}'
                )
            else:
                self.get_logger().warning(f'GNSS no valid fix: GGA={quality}')
            self.last_log = now
            self.last_quality = quality

    def close(self):
        if self.device is not None:
            self.device.close()
            self.device = None


def main():
    rclpy.init()
    node = None
    try:
        node = Um980NmeaNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
