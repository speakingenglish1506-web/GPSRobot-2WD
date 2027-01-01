#!/usr/bin/env python3
"""Sole guarded mode arbiter; AUTO interlocked pending physical validation."""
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
from mode_lease import ModeLease
from route_binding import ROUTE_TTL_SEC # ROUTE_TIMING_V5_2
from fallback_core import Fallback, gps_health
from auto_guard import candidate, authorization
from nav_msgs.msg import Path as RosPath
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

def permitted(mode, fault, video, state, now):
    return (mode == 'MANUAL' and not fault and video is not None and state is not None
            and 0 <= now-video < .45 and 0 <= now-state < 1.8)

class Manager(Node):
    def __init__(self):
        super().__init__('gpsrobot_manual_mode_manager')
        self.declare_parameter('mode','MANUAL')
        self.auto_config=json.loads(Path(__file__).with_name('auto_authorization.json').read_text())
        # Explicit local operator attestation, only for this launcher session.
        if os.environ.get('GPSROBOT_TRIAL_ATTESTED')=='1':
            self.auto_config={k:True for k in self.auto_config}
        self.lease=ModeLease();self.auto_started=False # MAP_START_V5
        self.route_health=None; self.path_ns=None; self.path_end=None; self.origin=None; self.active_route_id=None; self.arm_route_id=None
        self.auto_firmware=False;self.auto_candidate=None;self.route=None;self.arm_route=None
        self.idle_at=None;self.transition_at=time.monotonic();self.auto_fault=False
        self.gate=ManualGate(); self.fallback=Fallback()
        self.gps=None; self.video=None; self.state=None; self.fault=False
        self.last_log=0.; self.last_save=0.
        self.path=Path.home()/'GPSRobot_AI/gps_fallback_preview.json'
        self.pub=self.create_publisher(TwistStamped,'/gpsrobot/control/manual_stand_cmd',1)
        self.auto_pub=self.create_publisher(TwistStamped,'/gpsrobot/control/auto_guarded_cmd',1)
        self.guard=self.create_publisher(String,'/gpsrobot/control/manual_guard',10)
        self.status=self.create_publisher(String,'/gpsrobot/diagnostics/mode_live',10)
        self.create_subscription(String,'/gpsrobot/diagnostics/sensor_http',self.sensor,10)
        self.create_subscription(CompressedImage,'/gpsrobot/camera/image_raw/compressed',self.image,qos_profile_sensor_data)
        self.create_subscription(String,'/gpsrobot/real/esp32_status',self.esp,10)
        self.create_subscription(String,'/gpsrobot/real/firmware_id',self.esp,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String,'/gpsrobot/control/manual_speed_request_v1',self.manual,10)
        self.create_subscription(String,'/gpsrobot/control/stop_request',self.stop_request,10)
        self.create_subscription(String,'/gpsrobot/control/mode_request_v3',self.mode_request,10)
        self.create_subscription(String,'/gpsrobot/diagnostics/full_integration',self.local,10)
        self.create_subscription(RosPath,'/gpsrobot/real/processed_path',self.path_input,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(String,'/gpsrobot/diagnostics/route_preview_health',self.route_update,10)
        self.create_timer(.05,self.tick)
        self.get_logger().warning('S2 MANUAL preserved. AUTO requires measured authorization, new firmware, fresh valid route and perception. Release then new press.')
    def route_update(self,m):
        try:
            d=json.loads(m.data)
            from route_binding import health_ok
            origin=json.loads((Path.home()/'GPSRobot_Project/localization/enu_origin.json').read_text())
            self.origin=origin
            self.route_health=(time.monotonic(),d) if health_ok(d,self.get_clock().now().nanoseconds) else None
        except (OSError,ValueError,TypeError,KeyError):self.route_health=None;self.origin=None
    def bound_route(self,now):
        from route_binding import bound_id, endpoint_ok
        rid=bound_id(self.route_health,self.path_ns,now,self.get_clock().now().nanoseconds)
        return rid if rid and endpoint_ok(self.origin,self.route_health[1],self.path_end) else None
    def mode_request(self,m):
        try: d=json.loads(m.data)
        except (ValueError,TypeError):return
        # Check route binding before touching the lease. No request may start an old route.
        if not isinstance(d,dict):return
        if d.get('mode')=='AUTO':
            rid=self.bound_route(time.monotonic())
            if rid is None or d.get('route_id')!=rid:return
        mode=self.lease.receive(d,time.monotonic_ns())
        if mode is None:return
        # AUTO requires STOP then a new selection, no repeated AUTO rearm.
        if mode=='AUTO' and (self.get_parameter('mode').value=='AUTO' or self.fallback.latched or self.auto_fault):return
        if mode=='AUTO' and not authorization(self.auto_config):
            self.get_logger().warning('AUTO not authorized for this session; request ignored')
            return
        self.active_route_id=d.get('route_id') if mode=='AUTO' else None
        self.set_parameters([Parameter('mode',value=mode)])
        self.tick()
    def local(self,m):
        try:
            d=json.loads(m.data);ns=d['stamp_sec']*10**9+d['stamp_nanosec']; age=(self.get_clock().now().nanoseconds-ns)/1e9
            self.auto_candidate=(time.monotonic(),candidate(d,age))
        except (ValueError,TypeError,KeyError):self.auto_candidate=None
    def path_input(self,m):
        age=(self.get_clock().now().nanoseconds-m.header.stamp.sec*10**9-m.header.stamp.nanosec)/1e9
        if m.header.frame_id!='map' or not 0<=age<ROUTE_TTL_SEC or len(m.poses)<2:self.route=None;self.path_ns=None;self.path_end=None;return
        self.path_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        self.path_end=(m.poses[-1].pose.position.x,m.poses[-1].pose.position.y)
        signature=tuple((p.pose.position.x,p.pose.position.y) for p in m.poses)
        if self.route is None or self.route[1]!=signature:self.route=(time.monotonic(),signature)
    def auto_ready(self,now,good,stable):
        return (authorization(self.auto_config) and self.auto_firmware and good and stable and not self.fault and not self.gate.locked and not self.auto_fault
                and self.gps is not None and self.gps[1].get('imu') is True and self.gps[1].get('imu_warning') is False and self.gps[1].get('imu_hold') is not True
                and self.video is not None and 0<=now-self.video<.45 and self.state is not None and 0<=now-self.state<1.8
                and self.route is not None and 0<=now-self.route[0]<ROUTE_TTL_SEC and self.arm_route==self.route
                and self.arm_route_id is not None and self.arm_route_id==self.bound_route(now)
                and self.auto_candidate is not None and self.auto_candidate[0]>=self.transition_at and 0<=now-self.auto_candidate[0]<.45 and self.auto_candidate[1] is not None)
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
        if m.data.startswith('STATE,mode='):
            self.state=time.monotonic()
            try:
                z=dict(p.split('=',1) for p in m.data.split(',')[1:]); idle=int(z['mode'])==0 and abs(float(z['rpm1']))<.7 and abs(float(z['rpm2']))<.7 and int(z['pwm1'])==int(z['pwm2'])==0
            except (ValueError,KeyError):idle=False
            if idle:self.idle_at=self.state
        if m.data.startswith('PONG '):self.auto_firmware=m.data=='PONG GPSROBOT_S2_DUAL_V2'
        if m.data.startswith(('FAULT','WATCHDOG','ERR')) or (m.data.startswith('PONG') and m.data not in ('PONG GPSROBOT_MANUAL_SPEED_S2','PONG GPSROBOT_S2_DUAL_V2')):
            self.fault=True; self.gate.stop(True,'ESP32 fault')
    def stop_request(self,m):
        self.fault=True;self.gate.stop(True,'global stop')
        self.set_parameters([Parameter('mode',value='STOP')])
        self.tick()
    def allowed(self,now):
        return permitted(self.fallback.mode,self.fault or self.gate.locked,self.video,self.state,now) and self.idle_at is not None and self.idle_at>=self.transition_at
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
        if req=='AUTO' and not self.lease.fresh(time.monotonic_ns()):
            req='MANUAL' if self.fallback.latched and self.fallback.mode=='MANUAL' else 'STOP'
            self.set_parameters([Parameter('mode',value=req)])
        changed,stable=self.fallback.update(req,good,cause,now)
        if changed:
            self.auto_started=False
            self.gate.stop(reason='mode changed; release and new press');self.transition_at=now
            self.arm_route=self.route if self.fallback.mode=='AUTO' else None
            self.arm_route_id=self.active_route_id if self.fallback.mode=='AUTO' else None
            if self.fallback.mode=='STOP':self.auto_fault=False
        ok=self.allowed(now)
        if not ok and (self.gate.command!=(0.,0.) or not self.gate.needs_release):
            self.gate.stop(reason='mode/video/status interlock')
        v,w=self.gate.output(time.monotonic_ns()) if ok and not changed else (0.,0.)
        # Enforce the original S2 discrete axis-only protocol and speed stage.
        if self.fallback.mode!='MANUAL' or changed or not ok:v=w=0.
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='base_link';msg.twist.linear.x=v;msg.twist.angular.z=w
        auto_ok=(self.fallback.mode=='AUTO' and not changed and self.idle_at is not None and self.idle_at>=self.transition_at and self.auto_ready(now,good,stable))
        if self.fallback.mode=='AUTO' and not changed and not auto_ok and (self.auto_started or now-self.transition_at>2.0 or self.auto_fault):self.auto_fault=True
        if auto_ok:
            self.auto_started=True
            v,w=self.auto_candidate[1];msg.twist.linear.x=v;msg.twist.angular.z=w;self.auto_pub.publish(msg)
        else:self.pub.publish(msg)
        if self.gate.event is not None:
            x=String();x.data=json.dumps(self.gate.event);self.guard.publish(x);self.gate.event=None
        mode='STOP' if self.fault or self.gate.locked else self.fallback.mode
        reason=('FAULT_LATCHED' if mode=='STOP' and (self.fault or self.gate.locked) else
                ('AUTO_COMMAND' if auto_ok else 'AUTO_BLOCKED_REARM_REQUIRED' if self.auto_fault else 'AUTO_WAIT_INTERLOCK') if mode=='AUTO' else 'STOP_SELECTED' if mode=='STOP' else
                'MANUAL_WAIT_VIDEO_OR_ESP' if not ok else 'MANUAL_READY' if (v,w)==(0.,0.) else 'MANUAL_COMMAND')
        blockers=[k for k in ('camera_on_vehicle_verified','absolute_heading_verified','physical_stop_verified','closed_course_verified','corridor_verified') if self.auto_config.get(k) is not True]
        if not self.auto_firmware:blockers.append('S2_DUAL_FIRMWARE_NOT_PRESENT')
        if not stable:blockers.append('GPS_NOT_STABLE')
        if not self.lease.fresh(time.monotonic_ns()):blockers.append('NO_AUTO_OPERATOR_LEASE')
        if self.route is None or now-self.route[0]>=ROUTE_TTL_SEC or self.bound_route(now) is None:blockers.append('NO_FRESH_ROUTE')
        if self.route is not None and self.route_health is not None and self.bound_route(now) is None:blockers.append('ROUTE_BINDING_OR_ENDPOINT_MISMATCH')
        if self.auto_candidate is None or self.auto_candidate[1] is None or now-self.auto_candidate[0]>=.45:blockers.append('NO_FRESH_LOCAL_PATH')
        d=dict(mode=mode,requested_mode=req,reason=reason,gps_ok=good,gps_reason=cause,gps_stable=stable,auto_blockers=blockers,
               fallback_latched=self.fallback.latched,fallback_event=self.fallback.event,fallback_cause=self.fallback.cause,
               route_id=self.bound_route(now),preview_only=False,motor_enabled=bool(ok or auto_ok),auto_live=bool(auto_ok),manual_live=True,command_v=v,command_w=w)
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
