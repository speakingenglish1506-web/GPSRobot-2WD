#!/usr/bin/env python3
"""Manual integration dry gate. AUTO output is never routed here."""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String

class ManualGate:
    def __init__(self):
        self.command = (0.0, 0.0)
        self.received = -math.inf
        self.locked = False
    def stop(self, lock=False):
        self.command = (0.0, 0.0)
        self.received = -math.inf
        self.locked = self.locked or lock
    def accept(self, v, w, age, now):
        if self.locked or not all(math.isfinite(x) for x in (v,w,age)) or not -0.05 <= age <= 0.20:
            self.stop()
            return
        if (v,w) not in ((0.0,0.0),(0.08,0.0),(-0.08,0.0),(0.0,0.2),(0.0,-0.2)):
            # Permit only floating-point roundoff in the two turn rates.
            if not (v == 0.0 and abs(abs(w)-0.2) < 1e-9):
                self.stop(True)
                return
        self.command = (v,w)
        self.received = now
    def output(self, now):
        if self.locked or now-self.received >= 0.25:
            return (0.0,0.0)
        return self.command

class ManualManager(Node):
    def __init__(self):
        super().__init__('gpsrobot_manual_mode_manager')
        self.gate = ManualGate()
        self.last = None
        self.pub = self.create_publisher(TwistStamped, '/gpsrobot/real/cmd_vel', 1)
        self.create_subscription(TwistStamped, '/gpsrobot/control/manual_request', self.on_manual, 1)
        self.create_subscription(String, '/gpsrobot/control/stop_request', self.on_stop, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().warning('MODE MANUAL DRY | AUTO isolated | no motor authorization')
    def on_manual(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        if msg.header.frame_id != 'base_link':
            self.gate.stop(True)
        else:
            self.gate.accept(msg.twist.linear.x,msg.twist.angular.z,age,time.monotonic())
        self.tick()
    def on_stop(self,msg):
        self.gate.stop(True)
        self.get_logger().warning('GLOBAL STOP latched; restart dry launch to re-enable')
        self.tick()
    def tick(self):
        v,w=self.gate.output(time.monotonic())
        msg=TwistStamped()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='base_link'
        msg.twist.linear.x=v
        msg.twist.angular.z=w
        self.pub.publish(msg)
        if self.last != (v,w):
            self.last=(v,w)
            self.get_logger().info(f'MODE MANUAL DRY | v={v:+.3f} w={w:+.3f}')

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
