import os
from auto_guard import auto_limits
import math
import time

import serial
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String



# Fixed, shared staged limits; fail closed if launch does not select a valid stage.
SPEED_STAGE = os.environ.get('GPSROBOT_SPEED_STAGE', '1')
STAGE_LIMITS = {'1': (25, 60), '2': (50, 80), '3': (75, 100), '4': (100, 120)}
if SPEED_STAGE not in STAGE_LIMITS:
    raise RuntimeError('Invalid speed stage')
V_LIMIT, W_LIMIT = STAGE_LIMITS[SPEED_STAGE]

class GpsRobotSerialBridge(Node):
    def __init__(self):
        super().__init__('gpsrobot_serial_bridge')

        self.declare_parameter('port', '/dev/gpsrobot_esp32')
        self.declare_parameter('enable_motors', False)
        self.declare_parameter('manual_stand', False)
        self.manual_stand = self.get_parameter('manual_stand').value
        if self.manual_stand and not self.get_parameter('enable_motors').value:
            raise RuntimeError('Manual stand requires explicit motor authorization')
        self.command_topic = '/gpsrobot/control/manual_stand_cmd' if self.manual_stand else '/gpsrobot/real/cmd_vel'
        self.last_state = None
        self.firmware_verified = False
        self.auto_firmware = False
        self.auto_cmd = False
        self.auto_topic = "/gpsrobot/control/auto_guarded_cmd"
        self.seen_zero = False

        self.enable_motors = self.get_parameter('enable_motors').value
        port = self.get_parameter('port').value

        self.status_pub = self.create_publisher(
            String, '/gpsrobot/real/esp32_status', 10
        )

        self.firmware_pub = self.create_publisher(String, "/gpsrobot/real/firmware_id", QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.command = None
        self.last_command_time = 0.0
        self.last_stamp = -1
        self.last_status_time = 0.0
        self.armed = False
        self.fault = False
        self.rx_buffer = bytearray()

        self.esp = serial.Serial(
            port, 115200, timeout=0, write_timeout=0.2
        )

        time.sleep(2)
        self.esp.reset_input_buffer()

        self.send('STOP')
        self.send('PING')

        # Subscribe only after serial initialization and STOP/PING.
        self.create_subscription(
            TwistStamped,
            self.command_topic,
            self.on_velocity,
            1
        )

        self.create_subscription(TwistStamped, self.auto_topic, lambda m: self.on_velocity(m, True), 1)
        self.create_timer(0.1, self.on_timer)

        self.get_logger().info(
            f'ESP32 port={port} enable_motors={self.enable_motors}'
        )

        if not self.enable_motors:
            self.get_logger().info(
                'SAFE MODE: motor commands disabled'
            )

    def send(self, command):
        self.esp.write((command + '\n').encode('ascii'))
        self.esp.flush()

    def stop_stand(self, reason=None):
        self.command = (0.0, 0.0)
        if reason:
            self.fault = True
            self.get_logger().error('STAND LOCK | ' + reason + ' | restart required')
        if self.armed or reason:
            self.send('STOP')
            self.armed = False

    def on_velocity(self, message, auto=False):
        v = float(message.twist.linear.x)
        w = float(message.twist.angular.z)

        left = v - 0.5 * 0.389 * w
        right = v + 0.5 * 0.389 * w

        valid = (
            math.isfinite(v)
            and math.isfinite(w)
            and (auto or v == 0.0 or w == 0.0)
            and abs(v) <= V_LIMIT/100
            and abs(w) <= W_LIMIT/100
            and abs(left) <= V_LIMIT/100
            and abs(right) <= V_LIMIT/100
        )

        if self.manual_stand:
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            age = self.get_clock().now().nanoseconds - stamp
            valid = (valid and message.header.frame_id == 'base_link'
                     and (v,w) in ({(0.,0.)} | {(sign*n/100,0.) for sign in (-1,1) for n in range(8,V_LIMIT+1)} | {(0.,sign*n/100) for sign in (-1,1) for n in range(20,W_LIMIT+1)})
                     and all(x == 0.0 for x in (message.twist.linear.y, message.twist.linear.z, message.twist.angular.x, message.twist.angular.y)))
            if auto:
                valid = (self.auto_firmware and auto_limits(v,w) and message.header.frame_id == "base_link"
                         and all(x == 0.0 for x in (message.twist.linear.y,message.twist.linear.z,message.twist.angular.x,message.twist.angular.y)))
            if not valid:
                self.stop_stand(f'invalid command v={v!r} w={w!r} frame={message.header.frame_id!r}')
                return
            if not 0 <= age <= 200_000_000:
                # A late STOP while already idle cannot authorize movement.
                # Require a new, fresh zero before accepting any nonzero command.
                if (age > 200_000_000 and (v,w) == (0.,0.)
                        and not self.armed and self.command in (None, (0.,0.))):
                    self.seen_zero = False
                    self.stop_stand()
                    self.get_logger().warning(
                        f'STAND IDLE | discarded stale zero age_ms={age/1e6:.1f}; waiting fresh STOP',
                        throttle_duration_sec=2.0)
                    return
                self.stop_stand(f'stale or future command age_ms={age/1e6:.1f} v={v!r} w={w!r}')
                return
            if stamp <= self.last_stamp:
                return
            self.last_stamp = stamp
            if (v,w) == (0.,0.):
                self.seen_zero = True
                self.last_command_time = time.monotonic()
                self.stop_stand()
                return
            if self.fault:
                return
            if not self.firmware_verified or not self.seen_zero or self.last_state is None or time.monotonic()-self.last_state > 2.5:
                self.stop_stand('no initial zero or fresh ESP32 status')
                return
            if self.armed and time.monotonic()-self.last_command_time >= .25:
                self.stop_stand('bridge command watchdog')
                return
        if not valid:
            self.fault = True
            self.get_logger().error(
                'Invalid velocity: motion locked'
            )
            return

        if not self.enable_motors and self.command != (v, w):
            self.get_logger().info(f'BRIDGE DRY RX | v={v:+.3f} w={w:+.3f} | motors disabled')
        if (v,w) != (0.,0.) and self.armed and auto != self.auto_cmd:
            self.stop_stand("mode changed without STOP"); return
        self.auto_cmd = auto
        self.command = (v, w)
        self.last_command_time = time.monotonic()

    def receive(self):
        size = min(self.esp.in_waiting, 1024)

        if size:
            self.rx_buffer.extend(self.esp.read(size))

        if len(self.rx_buffer) > 4096:
            self.rx_buffer.clear()
            self.get_logger().warning(
                'ESP32 input buffer overflow'
            )

        while b'\n' in self.rx_buffer:
            line, _, rest = self.rx_buffer.partition(b'\n')
            self.rx_buffer = bytearray(rest)

            text = line.decode(
                errors='replace'
            ).strip()

            if not text:
                continue

            if text in ('PONG GPSROBOT_MANUAL_SPEED_S2','PONG GPSROBOT_S2_DUAL_V2'):
                self.firmware_verified = True
                self.auto_firmware = text.endswith('S2_DUAL_V2')
                identity=String(); identity.data=text; self.firmware_pub.publish(identity)
            elif text.startswith('PONG'):
                self.firmware_verified = False
                self.auto_firmware = False
                identity=String(); identity.data=text; self.firmware_pub.publish(identity)
                self.stop_stand('wrong firmware; SPEED S2 required')
            if text.startswith('STATE,mode='):
                self.last_state = time.monotonic()
            message = String()
            message.data = text
            self.status_pub.publish(message)

            if text.startswith((
                'PONG', 'STATE', 'FAULT', 'WATCHDOG', 'ERR'
            )):
                self.get_logger().info('ESP32: ' + text)

            if text.startswith((
                'FAULT', 'WATCHDOG', 'ERR'
            )):
                self.fault = True

    def on_timer(self):
        try:
            self.receive()
            now = time.monotonic()

            if self.manual_stand and not self.fault:
                sources = self.get_publishers_info_by_topic(self.command_topic)
                auto_sources = self.get_publishers_info_by_topic(self.auto_topic)
                if any(len(a) != 1 or a[0].node_name != "gpsrobot_manual_mode_manager" for a in (sources,auto_sources)):
                    if self.armed or self.command not in (None, (0.,0.)):
                        self.stop_stand('unexpected or missing command publisher')
                    else:
                        self.command = (0.,0.)
                if self.armed and (self.last_state is None or now-self.last_state > 2.5 or now-self.last_command_time >= .25):
                    self.stop_stand('bridge status or command watchdog')
            if self.enable_motors:
                fresh = (
                    self.command is not None
                    and now - self.last_command_time < 0.25
                )

                zero = self.command is not None and self.command == (0.0, 0.0)
                if self.fault or not fresh or zero:
                    if self.armed:
                        self.send('STOP')
                        self.armed = False
                else:
                    if not self.armed:
                        self.send('ARM_AUTO' if self.auto_cmd else 'ARM')
                        self.armed = True

                    v, w = self.command
                    self.send(f'{"A" if self.auto_cmd else "V"}={v:.4f},{w:.4f}')

            if now - self.last_status_time >= 1.0:
                self.send('STATUS')
                self.last_status_time = now

        except (serial.SerialException, OSError) as error:
            self.fault = True
            self.armed = False
            self.get_logger().error(
                f'USB connection lost: {error}'
            )
            raise

    def close(self):
        if self.esp.is_open:
            try:
                self.send('STOP')
            except (serial.SerialException, OSError):
                pass

            self.esp.close()


def main():
    rclpy.init()
    node = None

    try:
        node = GpsRobotSerialBridge()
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
