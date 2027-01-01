#!/usr/bin/env python3
"""DRY-only manual gate with session, sequence and press identity."""
import json
import math
import os
import re
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from gpsrobot_line_odom_v5 import LineOdomV5


# Fixed, shared staged limits; fail closed if launch does not select a valid stage.
SPEED_STAGE = os.environ.get('GPSROBOT_SPEED_STAGE', '1')
STAGE_LIMITS = {'1': (25, 60), '2': (50, 80), '3': (75, 100), '4': (100, 120)}
if SPEED_STAGE not in STAGE_LIMITS:
    raise RuntimeError('Invalid speed stage')
V_LIMIT, W_LIMIT = STAGE_LIMITS[SPEED_STAGE]

class ManualGate:
    SPEEDS = {'STOP': (0,0), 'FORWARD': (1,0), 'BACK': (-1,0), 'LEFT': (0,1), 'RIGHT': (0,-1)}
    def __init__(self):
        self.command = (0.0, 0.0)
        self.received = None
        self.session = None
        self.retired = set()
        self.seq = -1
        self.press = 0
        self.blocked_press = 0
        self.needs_release = True
        self.locked = False
        self.event = None
        self.speed = 8
        self.turn = 40

    def stop(self, lock=False, reason=None):
        self.command = (0.0, 0.0)
        self.received = None
        self.blocked_press = max(self.blocked_press, self.press)
        self.needs_release = True
        self.locked = self.locked or lock
        if reason and self.session is not None:
            self.event = {'session': self.session, 'press': self.press, 'reason': reason}

    def expire(self, now):
        if self.received is not None and now - self.received >= 250_000_000:
            self.stop(reason='request watchdog')

    def accept(self, data, now):
        self.expire(now)
        if self.locked:
            return
        try:
            session, seq, press = data['session'], data['seq'], data['press']
            direction, released, stamp = data['dir'], data['released'], data['stamp_ns']
            speed, turn = data['speed'], data['turn']
            valid = (isinstance(session, str) and re.fullmatch(r'[0-9a-f]{32}', session)
                     and type(seq) is int and 1 <= seq <= 2**53-1
                     and type(press) is int and 0 <= press <= 2**53-1
                     and isinstance(direction, str) and direction in self.SPEEDS
                     and type(speed) is int and 8 <= speed <= V_LIMIT
                     and type(turn) is int and 20 <= turn <= W_LIMIT
                     and type(released) is bool and (not released or direction == 'STOP')
                     and type(stamp) is int and stamp >= 0)
        except (KeyError, TypeError):
            valid = False
        if not valid:
            self.stop(True, 'invalid request')
            return
        if session in self.retired:
            return
        fresh = 0 <= now-stamp <= 200_000_000
        if session != self.session:
            # No new peer may start by sending a movement command.
            if direction != 'STOP' or not fresh:
                self.stop(reason='unexpected session')
                return
            if self.session is not None:
                self.retired.add(self.session)
            self.stop()
            self.session, self.seq, self.press, self.blocked_press = session, -1, 0, 0
        if seq <= self.seq or press < self.press:
            return
        previous_press = self.press
        self.seq, self.press = seq, press
        if direction == 'STOP':
            self.stop()
            if released and fresh:
                self.needs_release = False
            return
        if not fresh:
            self.stop(reason='stale request')
            return
        if self.needs_release or press <= self.blocked_press:
            self.stop(reason='rearm required')
            return
        if press == previous_press and (speed != self.speed or turn != self.turn):
            calibration_session = os.environ.get(
                'GPSROBOT_V4_CALIBRATION_SESSION', ''
            )

            allowed = (
                bool(calibration_session)
                and session == calibration_session
                and direction == 'FORWARD'
                and self.command[0] > 0.0
                and self.command[1] == 0.0
                and turn == self.turn
                and 8 <= speed <= 30
            )

            if not allowed:
                self.stop(reason='speed changed during press')
                return
        self.speed, self.turn = speed, turn
        v,w = self.SPEEDS[direction]
        self.command = (v*speed/100, w*turn/100)
        self.received = now

    def output(self, now):
        self.expire(now)
        return (0.0, 0.0) if self.locked else self.command

class ManualManager(Node):
    def __init__(self):
        super().__init__('gpsrobot_manual_mode_manager')
        self.gate = ManualGate()

        # Heading PD - provisional test parameters.
        self.line_odom = LineOdomV5()
        self.line_ky = 0.5
        self.line_state = None
        self.line_rx = 0.0
        self.line_key = None
        self.line_last_rx = 0.0

        self.create_subscription(
            String,
            '/gpsrobot/real/esp32_status',
            self.on_line_state,
            10
        )

        self.heading_kp = 0.6
        self.heading_kd = 0.20
        self.heading_wmax = 0.10
        self.heading_vmax = 0.30
        self.imu_timeout = 0.25

        self.imu = None
        self.imu_rx = 0.0
        self.heading_ref = None
        self.heading_key = None
        self.heading_generation = None

        self.create_subscription(
            String,
            '/gpsrobot/real/imu_status',
            self.on_imu,
            1
        )
        self.last = None
        self.ground = os.environ.get('GPSROBOT_MANUAL_GROUND') == '1'
        self.live = (os.environ.get('GPSROBOT_MANUAL_GROUND_LIVE') == '1' if self.ground else os.environ.get('GPSROBOT_MANUAL_STAND_TEST') == '1')
        self.label = ('MODE MANUAL GROUND LIVE' if self.live else 'MODE MANUAL GROUND DRY') if self.ground else ('MODE MANUAL STAND LIVE' if self.live else 'MODE MANUAL DRY')
        self.pub = self.create_publisher(TwistStamped, '/gpsrobot/control/manual_stand_cmd' if self.live else '/gpsrobot/real/cmd_vel', 1)
        self.guard = self.create_publisher(String, '/gpsrobot/control/manual_guard', 10)
        self.create_subscription(String, '/gpsrobot/control/manual_speed_request_v1', self.on_manual, 10)
        self.create_subscription(String, '/gpsrobot/control/stop_request', self.on_stop, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().warning(self.label + ' | press guard v2 | AUTO isolated')
    def on_imu(self, msg):
        try:
            d = json.loads(msg.data)
            now = time.monotonic()

            if d.get('valid') is not True or d.get('hold') is not False:
                raise ValueError('IMU invalid or HOLD')

            yaw = float(d['yaw_relative_rad'])
            rate = float(d['yaw_rate_rad_s'])
            stamp = float(d['sample_monotonic_s'])
            generation = d['generation']

            if not all(math.isfinite(x) for x in (yaw, rate, stamp)):
                raise ValueError('IMU nonfinite')

            if not 0.0 <= now-stamp <= self.imu_timeout:
                raise ValueError('IMU stale')

            if self.heading_ref is not None:
                if generation != self.heading_generation:
                    raise ValueError('IMU reset')
                if self.imu is None or now-self.imu_rx > self.imu_timeout:
                    raise ValueError('IMU interrupted')
                if stamp <= self.imu[2]:
                    raise ValueError('IMU timestamp invalid')

            self.imu = (yaw, rate, stamp, generation)
            self.imu_rx = now

        except (ValueError, TypeError, KeyError, OverflowError):
            self.imu = None
            if self.heading_ref is not None:
                self.gate.stop(reason='IMU invalid')
                self.tick()

    def on_line_state(self, msg):
        if not msg.data.startswith('STATE,'):
            return

        try:
            d = dict(
                item.split('=', 1)
                for item in msg.data.split(',')[1:]
                if '=' in item
            )

            self.line_state = (
                int(d['count1']),
                int(d['count2'])
            )

            self.line_rx = time.monotonic()

        except (ValueError, KeyError):
            self.line_state = None

    def heading_control(self, v, w):
        if v == 0.0 or w != 0.0:
            self.line_key = None
            self.heading_ref = None
            self.heading_key = None
            self.heading_generation = None
            return v, w

        now = time.monotonic()

        if (self.imu is None
                or now-self.imu_rx > self.imu_timeout
                or not 0.0 <= now-self.imu[2] <= self.imu_timeout):
            self.gate.stop(reason='IMU unavailable')
            self.heading_ref = None
            self.heading_key = None
            self.heading_generation = None
            return 0.0, 0.0

        yaw, rate, stamp, generation = self.imu

        key = (
            self.gate.session,
            self.gate.press,
            1 if v > 0 else -1
        )

        if self.heading_ref is None or key != self.heading_key:
            self.heading_ref = yaw
            self.heading_key = key
            self.heading_generation = generation
            self.get_logger().info(
                f'PD REF = {math.degrees(yaw):.3f} deg'
            )

        error = math.atan2(
            math.sin(self.heading_ref-yaw),
            math.cos(self.heading_ref-yaw)
        )

        calibration_session = os.environ.get(
            'GPSROBOT_V4_CALIBRATION_SESSION', ''
        )

        line_enabled = (
            bool(calibration_session)
            and self.gate.session == calibration_session
            and v > 0.0
        )

        if line_enabled:

            if (
                self.line_state is None
                or now-self.line_rx > 0.30
            ):
                self.gate.stop(reason='V5 encoder stale')
                self.line_key = None
                return 0.0, 0.0

            n1, n2 = self.line_state

            if self.line_key != key:
                self.line_odom.reset(
                    n1, n2, self.heading_ref
                )
                self.line_key = key
                self.line_last_rx = self.line_rx

            elif self.line_rx != self.line_last_rx:
                self.line_odom.update(n1, n2, yaw)
                self.line_last_rx = self.line_rx

            x = self.line_odom.x
            y = self.line_odom.y

            if abs(y) > 0.25:
                self.gate.stop(
                    reason='V5 lateral deviation'
                )
                return 0.0, 0.0

            lateral_weight = max(
                0.0, min(1.0, (v-0.10)/0.20)
            )

            heading_offset = -math.atan(
                self.line_ky * y
            )

            offset_limit = math.radians(3.0)

            heading_offset = lateral_weight * max(
                -offset_limit,
                min(offset_limit, heading_offset)
            )

            desired_yaw = (
                self.heading_ref + heading_offset
            )

            error = math.atan2(
                math.sin(desired_yaw-yaw),
                math.cos(desired_yaw-yaw)
            )

            self.get_logger().info(
                f'V5 LINE | X={x:+.3f} m '
                f'Y={y:+.3f} m '
                f'offset={math.degrees(heading_offset):+.2f} deg',
                throttle_duration_sec=0.5
            )

        correction = (
            self.heading_kp * error
            - self.heading_kd * rate
        )

        correction = max(
            -self.heading_wmax,
            min(self.heading_wmax, correction)
        )

        v = math.copysign(
            min(abs(v), self.heading_vmax), v
        )

        self.get_logger().info(
            f'PD | error={math.degrees(error):+.3f} deg '
            f'v={v:+.3f} w={correction:+.4f}',
            throttle_duration_sec=1.0
        )

        return v, correction

    def on_manual(self,msg):
        try:
            data = json.loads(msg.data) if len(msg.data) <= 512 else None
        except (ValueError, TypeError):
            data = None
        self.gate.accept(data, time.monotonic_ns())
        self.tick()
    def on_stop(self,msg):
        self.gate.stop(True, 'global stop')
        self.get_logger().warning('GLOBAL STOP latched; restart dry launch to re-enable')
        self.tick()
    def tick(self):
        v,w=self.gate.output(time.monotonic_ns())
        v,w=self.heading_control(v,w)
        msg=TwistStamped()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='base_link'
        msg.twist.linear.x=v
        msg.twist.angular.z=w
        self.pub.publish(msg)
        if self.gate.event is not None:
            event=self.gate.event
            self.gate.event=None
            feedback=String()
            feedback.data=json.dumps(event)
            self.guard.publish(feedback)
            self.get_logger().warning('MANUAL GUARD STOP | '+event['reason']+' | release and new press required')
        if self.last != (v,w):
            self.last=(v,w)
            self.get_logger().info(f'{self.label} | v={v:+.3f} w={w:+.3f}')

def main():
    rclpy.init()
    node=ManualManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.gate.stop(True)
            node.tick()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
