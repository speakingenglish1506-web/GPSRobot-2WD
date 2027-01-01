#!/usr/bin/env python3
"""Manual S2 live; autonomous commands are diagnostic only. Sole motor publisher."""
import json, time, os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from manual_gate import ManualGate
from fallback_core import Fallback, gps_health

def permitted(mode, fault, video, state, now):
    return (mode == 'MANUAL' and not fault and video is not None and state is not None
            and 0 <= now-video < .45 and 0 <= now-state < 1.8)

class Manager(Node):
    def __init__(self):
        super().__init__('gpsrobot_manual_mode_manager')
        self.declare_parameter('mode','MANUAL')
        self.gate=ManualGate(); self.fallback=Fallback()
        self.gps=None; self.video=None; self.state=None; self.fault=False
        self.last_log=0.; self.last_save=0.
        self.path=Path.home()/'GPSRobot_AI/gps_fallback_preview.json'
        self.pub=self.create_publisher(TwistStamped,'/gpsrobot/control/manual_stand_cmd',1)
        self.guard=self.create_publisher(String,'/gpsrobot/control/manual_guard',10)
        self.status=self.create_publisher(String,'/gpsrobot/diagnostics/mode_live',10)
        self.create_subscription(String,'/gpsrobot/diagnostics/sensor_http',self.sensor,10)
        self.create_subscription(CompressedImage,'/gpsrobot/camera/image_raw/compressed',self.image,qos_profile_sensor_data)
        self.create_subscription(String,'/gpsrobot/real/esp32_status',self.esp,10)
        self.create_subscription(String,'/gpsrobot/control/manual_speed_request_v1',self.manual,10)
        self.create_subscription(String,'/gpsrobot/control/stop_request',self.stop_request,10)
        self.create_timer(.05,self.tick)
        self.get_logger().warning('MANUAL LIVE only. AUTO remains locked. Release then new press.')
    def sensor(self,m):
        try:
            d=json.loads(m.data)
            ns=d['stamp_sec']*10**9+d['stamp_nanosec']
            if not 0<=self.get_clock().now().nanoseconds-ns<800_000_000:raise ValueError()
            self.gps=(time.monotonic(),d)
        except (ValueError,TypeError,KeyError,AttributeError):self.gps=None
    def image(self,m):
        ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if len(m.data)>16 and 0<=self.get_clock().now().nanoseconds-ns<350_000_000:
            self.video=time.monotonic()
        else:self.video=None
    def esp(self,m):
        if m.data.startswith('STATE,mode='):self.state=time.monotonic()
        if m.data.startswith(('FAULT','WATCHDOG','ERR')) or (m.data.startswith('PONG') and m.data!='PONG GPSROBOT_MANUAL_SPEED_S2'):
            self.fault=True; self.gate.stop(True,'ESP32 fault')
    def stop_request(self,m):
        self.fault=True;self.gate.stop(True,'global stop')
        self.set_parameters([Parameter('mode',value='STOP')])
        self.tick()
    def allowed(self,now):
        return permitted(self.fallback.mode,self.fault or self.gate.locked,self.video,self.state,now)
    def manual(self,m):
        if not self.allowed(time.monotonic()):return
        try:d=json.loads(m.data) if len(m.data)<=512 else None
        except (ValueError,TypeError):d=None
        self.gate.accept(d,time.monotonic_ns())
        self.tick()
    def tick(self):
        now=time.monotonic()
        good,cause=gps_health(self.gps,now)
        req=self.get_parameter('mode').value
        changed,stable=self.fallback.update(req,good,cause,now)
        if changed:self.gate.stop(reason='mode changed; release and new press')
        ok=self.allowed(now)
        if not ok and (self.gate.command!=(0.,0.) or not self.gate.needs_release):
            self.gate.stop(reason='mode/video/status interlock')
        v,w=self.gate.output(time.monotonic_ns()) if ok and not changed else (0.,0.)
        # Enforce the original S2 discrete axis-only protocol and speed stage.
        if self.fallback.mode!='MANUAL' or changed or not ok:v=w=0.
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='base_link';msg.twist.linear.x=v;msg.twist.angular.z=w
        self.pub.publish(msg)
        if self.gate.event is not None:
            x=String();x.data=json.dumps(self.gate.event);self.guard.publish(x);self.gate.event=None
        mode='STOP' if self.fault or self.gate.locked else self.fallback.mode
        reason=('FAULT_LATCHED' if mode=='STOP' and (self.fault or self.gate.locked) else
                'AUTO_NOT_AUTHORIZED' if mode=='AUTO' else 'STOP_SELECTED' if mode=='STOP' else
                'MANUAL_WAIT_VIDEO_OR_ESP' if not ok else 'MANUAL_READY' if (v,w)==(0.,0.) else 'MANUAL_COMMAND')
        d=dict(mode=mode,requested_mode=req,reason=reason,gps_ok=good,gps_reason=cause,gps_stable=stable,
               fallback_latched=self.fallback.latched,fallback_event=self.fallback.event,fallback_cause=self.fallback.cause,
               preview_only=False,motor_enabled=bool(ok),auto_live=False,manual_live=True,command_v=v,command_w=w)
        s=String();s.data=json.dumps(d,allow_nan=False);self.status.publish(s)
        if changed or now-self.last_save>=.2:
            self.last_save=now
            tmp=self.path.with_suffix('.live.tmp')
            try:
                tmp.write_text(json.dumps(dict(d,monotonic=now)));os.chmod(tmp,0o600);os.replace(tmp,self.path)
            except OSError as e:
                self.get_logger().error(str(e),throttle_duration_sec=5.)
        if changed or now-self.last_log>=2:
            self.last_log=now;self.get_logger().info(s.data)
    def shutdown(self):
        self.fault=True;self.gate.stop(True)
        if rclpy.ok():self.tick()
        try:self.path.unlink(missing_ok=True)
        except OSError:pass

def main():
    rclpy.init();n=Manager()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:n.shutdown();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
