#!/usr/bin/env python3
"""Heading V6: Doppler/relative gyro calibration, held-out position cross-check.

No motor publisher or serial commands. A same-receiver position check is NOT
an independent external heading verification. External reference is optional,
explicit, and must be a genuinely known true-north azimuth of the test line.
"""
import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

ROOT=Path.home()/"GPSRobot_Project"
STATUS="/gpsrobot/real/heading_enu_status_v4"
POSE="/gpsrobot/real/heading_enu_pose_v4"
MIN_BASELINE=8.
MAX_CHECK_ANGLE=10. # provisional preview acceptance, not measured sensor specification
MAX_REFERENCE_ERROR=5.
MAX_VERIFIED_AGE=120. # trial only; not a release for long-range navigation

def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def deg(x):return math.degrees(x)
def cmean(xs):return math.atan2(sum(math.sin(x) for x in xs),sum(math.cos(x) for x in xs))
def angle_stats(xs):
    m=cmean(xs); return m,math.sqrt(sum(wrap(x-m)**2 for x in xs)/len(xs))
def finite(*xs):
    try:return all(type(x) in (float,int) and math.isfinite(x) for x in xs)
    except OverflowError:return False

@dataclass(frozen=True)
class Sample:
    epoch:float
    t:float
    yaw:float
    wz:float
    speed:float
    sd:float
    course:float
    vx:float
    x:float
    y:float
    sigma_e:float
    sigma_n:float
    def quality(self):
        return (finite(self.epoch,self.t,self.yaw,self.wz,self.speed,self.sd,
                       self.course,self.vx,self.x,self.y,self.sigma_e,self.sigma_n)
            and self.speed>=.20 and self.vx>=.18
            and 0<self.sd<=min(.05,.10*self.speed)
            and abs(self.vx-self.speed)<=max(.05,.20*self.speed)
            and abs(self.wz)<=.05 and self.sigma_e>0 and self.sigma_n>0)

@dataclass(frozen=True)
class Reference:
    bearing:float  # compass degrees clockwise from geographic north
    uncertainty:float
    source:str
    def __post_init__(self):
        if not (finite(self.bearing,self.uncertainty) and 0<=self.bearing<360
                and 0<self.uncertainty<MAX_REFERENCE_ERROR and isinstance(self.source,str)
                and len(self.source.strip())>=4):
            raise ValueError("Provide a known true bearing, its uncertainty (0..5 deg), and source")
    @property
    def enu(self):return wrap(math.radians(90-self.bearing))

class HeadingCheck:
    def __init__(self,reference=None):
        self.reference=reference
        self.generation=None
        self.reset("WAIT_FORWARD")
    def reset(self,reason):
        self.offset=None;self.cal_yaw=None;self.cal_course=None;self.cal_end=None
        self.last_epoch=None;self.last=None;self.rows=deque();self.endrows=deque()
        self.start_window=None;self.start_travel=None;self.travel=0.
        self.position_crosschecked=False;self.independently_verified=False
        self.checked_at=None;self.reason=reason;self.details={}
    def generation_changed(self,g):
        if g!=self.generation:
            self.generation=g;self.reset("IMU_GENERATION_CHANGED")
    def break_straight(self,reason="WAIT_QUALITY"):
        # Not yet verified: require contiguous fresh forward samples for the test.
        if not self.position_crosschecked:self.reset(reason)
    def expire(self,now):
        if self.checked_at is not None and now-self.checked_at>MAX_VERIFIED_AGE:
            self.reset("TRIAL_VALIDITY_EXPIRED")
        elif self.cal_end is not None and self.checked_at is None and now-self.cal_end>180:
            self.reset("CALIBRATION_WINDOW_EXPIRED")
    def observe(self,s):
        self.expire(s.t)
        if self.position_crosschecked:
            # Fail closed on a large disagreement during a later qualified straight sample.
            # No correction or re-arming is done automatically.
            if s.quality():
                err=abs(deg(wrap(s.course-s.yaw-self.offset)))
                if err>15.:
                    self.reset("HEADING_DOPPLER_DISAGREEMENT")
            return
        if not s.quality():
            self.break_straight("WAIT_GNSS_WHEEL_QUALITY")
            return
        if self.last_epoch is not None:
            dt=s.epoch-self.last_epoch
            if dt==0:return
            if dt<0 or dt>.35 or not 0<s.t-self.last.t<=.45:
                self.break_straight("GNSS_SAMPLE_GAP")
        if self.last is not None and self.last_epoch is not None:
            self.travel+=.5*(self.last.vx+s.vx)*(s.t-self.last.t)
        self.last=s;self.last_epoch=s.epoch
        if self.offset is None:
            self.rows.append(s)
            while self.rows and s.epoch-self.rows[0].epoch>4.:self.rows.popleft()
            span=s.epoch-self.rows[0].epoch;n=len(self.rows)
            self.reason="CALIBRATING_DOPPLER"
            self.details=dict(calibration_samples=n,calibration_seconds=round(span,2))
            if span<3. or n<25:return
            delta,sd1=angle_stats([wrap(r.course-r.yaw) for r in self.rows])
            course,sd2=angle_stats([r.course for r in self.rows])
            yaw,sd3=angle_stats([r.yaw for r in self.rows])
            if max(deg(sd1),deg(sd2),deg(sd3))>3.:
                self.reason="CALIBRATION_UNSTABLE";return
            self.offset=delta;self.cal_yaw=yaw;self.cal_course=course;self.cal_end=s.t
            self.details=dict(offset_deg=deg(delta),offset_std_deg=deg(sd1),course_std_deg=deg(sd2),calibration_samples=n)
            self.rows.clear();self.reason="CALIBRATED_WAIT_POSITION_CHECK"
            return
        # All position validation samples are subsequent to calibration, same straight leg.
        if abs(deg(wrap(s.yaw-self.cal_yaw)))>5. or abs(deg(wrap(s.course-self.cal_course)))>8.:
            self.reset("STRAIGHT_LINE_LOST")
            return
        if s.t-self.cal_end<.5:return
        self.endrows.append(s)
        while self.endrows and s.t-self.endrows[0].t>1.2:self.endrows.popleft()
        if len(self.endrows)<8 or s.t-self.endrows[0].t<.8:return
        def window():
            a=list(self.endrows)
            return (sum(r.x for r in a)/len(a),sum(r.y for r in a)/len(a),
                    max(math.hypot(r.sigma_e,r.sigma_n) for r in a),
                    cmean([r.yaw for r in a]),sum(r.t for r in a)/len(a))
        w=window()
        # Use fixed beginning window; end window advances. No overlapping calibration data.
        if self.start_window is None:
            self.start_window=w;self.start_travel=self.travel-s.vx*(s.t-w[4])
            self.reason="VERIFYING_POSITION_BASELINE";return
        a=self.start_window
        dx=w[0]-a[0];dy=w[1]-a[1]
        baseline=math.hypot(dx,dy)
        wheel_distance=self.travel-s.vx*(s.t-w[4])-self.start_travel
        uncertainty_radius=2.*(a[2]+w[2])
        # Conservative screening heuristic: not a statistically certified 95% interval.
        bound=deg(math.asin(min(1.,uncertainty_radius/max(baseline,1e-9))))
        chord=math.atan2(dy,dx)
        yaw_mid=cmean([a[3],w[3]])
        estimate=wrap(yaw_mid+self.offset)
        residual=abs(deg(wrap(chord-estimate)))
        self.details.update(baseline_m=round(baseline,3),wheel_distance_m=round(wheel_distance,3),
            position_course_enu_deg=round(deg(chord),3),position_error_deg=round(residual,3),
            position_uncertainty_screen_deg=round(bound,3),
            position_uncertainty_radius_m=round(uncertainty_radius,3))
        self.reason="VERIFYING_POSITION_BASELINE"
        if baseline<MIN_BASELINE:return
        if abs(baseline-wheel_distance)>max(1.5,.20*max(wheel_distance,0.)):
            self.reason="POSITION_WHEEL_DISTANCE_MISMATCH";return
        if bound+residual>MAX_CHECK_ANGLE:
            self.reason="POSITION_ANGLE_UNCERTAIN";return
        self.position_crosschecked=True;self.checked_at=s.t
        self.reason="SENSOR_CROSSCHECK_PASS" if self.reference is None else "POSITION_CROSSCHECK_PASS_EXTERNAL_REFERENCE_PENDING"
        if self.reference is not None:
            referror=abs(deg(wrap(estimate-self.reference.enu)))
            self.details.update(reference_bearing_deg=self.reference.bearing,
                reference_uncertainty_deg=self.reference.uncertainty,
                reference_source=self.reference.source,
                reference_error_deg=round(referror,3))
            if referror+self.reference.uncertainty<=MAX_REFERENCE_ERROR:
                self.independently_verified=True
                self.reason="EXTERNAL_REFERENCE_PASS"
            else:self.reason="EXTERNAL_REFERENCE_MISMATCH"
    def report(self,now,yaw=None,wz=None,stamp=None):
        self.expire(now)
        valid=self.offset is not None and finite(yaw,wz,stamp) and 0<=now-stamp<=.25
        result=dict(valid=bool(valid),aligned=bool(valid),generation=self.generation,
            independently_verified=bool(valid and self.independently_verified),
            position_crosschecked=bool(valid and self.position_crosschecked),
            verification_method="HELD_OUT_GNSS_POSITION_SAME_RECEIVER",
            reason=self.reason,preview_only=True,**self.details)
        result["sensor_crosscheck_pass"] = bool(valid and self.position_crosschecked and self.reference is None)
        if valid:result.update(yaw_enu_rad=wrap(yaw+self.offset),yaw_enu_deg=deg(wrap(yaw+self.offset)),
            yaw_rate_rad_s=wz,offset_rad=self.offset,sample_monotonic_s=stamp)
        return result

def self_test():
    # Synthetic test data represents a straight eastbound leg, not actual GNSS measurements.
    def run(ref=None,sigma=.05,turn=False,wrong=False):
        c=HeadingCheck(ref);c.generation_changed(1)
        for i in range(650):
            t=100+i*.1
            yaw=-.4 if not turn or i<120 else -.4+.2*math.sin(i*.1)
            pos=.028*i
            s=Sample(t,t,yaw,0. if not turn or i<120 else .2,.28,.015,0.,.28,
                pos if not wrong else 0.,pos if wrong else 0.,sigma,sigma)
            c.observe(s)
            if c.position_crosschecked:break
        return c,t
    c,t=run()
    assert c.position_crosschecked and not c.independently_verified,c.details
    assert c.report(t,-.4,0.,t)["independently_verified"] is False
    print("PASS held-out GNSS position cross-check; external verification remains false")
    c,t=run(Reference(90.,1.,"synthetic reference"))
    assert c.independently_verified and c.report(t,-.4,0.,t)["independently_verified"]
    c.generation_changed(2); assert not c.independently_verified and c.offset is None
    print("PASS explicit external reference agreement and IMU generation reset")
    c,t=run(Reference(270.,1.,"synthetic opposite reference"))
    assert c.position_crosschecked and not c.independently_verified and c.reason=="EXTERNAL_REFERENCE_MISMATCH"
    c,t=run(sigma=3.)
    assert not c.position_crosschecked
    c,t=run(wrong=True);assert not c.position_crosschecked
    c,t=run(turn=True);assert not c.position_crosschecked
    print("PASS wrong reference, high uncertainty, position/course conflict, turning rejected")
    c,t=run(Reference(90.,1.,"synthetic reference"));c.expire(t+121)
    assert not c.independently_verified and c.offset is None
    print("PASS verified trial expiry")
    c=HeadingCheck()
    for i in range(100):
        t=i*.1;c.observe(Sample(t,t,0.,0.,.003,.02,0.,0.,0.,0.,.2,.2))
    assert c.offset is None
    print("PASS no calibration at standstill")
    print("HEADING V6 CORE: PASS")


# NATIVE_INTERVAL_SYNC_V7
# Native wheel twist is a preceding-interval observation. Pair *historical*
# GNSS epochs with a completed wheel interval; never hold a previous wheel
# speed as if it were a fresh motor-control measurement. All output is still
# HeadingCheck's diagnostic candidate, and independent verification is unchanged.
class NativeIntervalSync:
    MAX_WHEEL_INTERVAL=1.6
    CLOSE_HOLDBACK=.18
    MAX_CLOSE_AGE=.65
    MAX_IMU_SKEW=.12

    def __init__(self, check):
        self.check=check
        self.imu=deque(maxlen=240)
        self.gps=deque(maxlen=150)
        self.intervals=deque(maxlen=40)
        self.generation=None
        self.wheel=None
        self.wheel_stamp=None
        self.last_gps_epoch=None
        self.last_gps_rx=None
        self.last_wheel_rx=None
        self.last_interval=None
        self.last_delay=None
        self.last_imu_skew=None
        self.last_matched_epoch=None
        self.reason="WAIT_NATIVE_INPUTS"
        self.counts={}
        self.rejects={}

    def count(self,k):
        self.counts[k]=self.counts.get(k,0)+1

    def reject(self,k):
        self.rejects[k]=self.rejects.get(k,0)+1

    def clear_buffers(self):
        self.imu.clear();self.gps.clear();self.intervals.clear()
        self.wheel=None;self.wheel_stamp=None
        self.last_gps_rx=None;self.last_gps_epoch=None;self.last_wheel_rx=None
        self.last_interval=None;self.last_delay=None;self.last_imu_skew=None
        self.last_matched_epoch=None

    def imu_fault(self,reason):
        self.clear_buffers();self.check.reset(reason);self.reason=reason
        self.reject(reason)

    def add_imu(self,g,t,yaw,wz,now):
        if (type(g) is not int or not finite(t,yaw,wz,now)
                or not 0<=now-t<=.25):
            self.imu_fault("IMU_INVALID")
            return False
        if g!=self.generation:
            self.clear_buffers()
            self.check.generation_changed(g);self.generation=g
        if self.imu and t<=self.imu[-1][0]:
            if t==self.imu[-1][0]:return True
            self.imu_fault("IMU_TIME_REVERSED")
            return False
        self.imu.append((t,yaw,wz))
        while self.imu and now-self.imu[0][0]>3.:
            self.imu.popleft()
        return True

    def gps_fault(self,reason):
        self.gps.clear()
        self.last_gps_rx=None;self.last_gps_epoch=None
        self.check.break_straight(reason);self.reason=reason
        self.reject(reason)

    def add_gps(self,d,now):
        if (d.get("valid") is not True or d.get("doppler_valid") is not True
                or d.get("transport_version")!="GNSS_FRESHNESS_V1"
                or d.get("epoch_ready") is not True):
            self.gps_fault("GNSS_TRANSPORT_OR_DOPPLER_INVALID");return
        keys=("sample_monotonic_s","gnss_epoch_s","speed","doppler_sd",
              "course_enu_rad","x","y","sigma_e","sigma_n","epoch_lag_growth_s")
        if not all(k in d for k in keys) or not finite(*(d[k] for k in keys),now):
            self.gps_fault("GNSS_DATA_INVALID");return
        t=d["sample_monotonic_s"];epoch=d["gnss_epoch_s"]
        if not 0<=now-t<=.30 or not 0<=d["epoch_lag_growth_s"]<=.35:
            self.gps_fault("GNSS_STALE_OR_BACKLOG");return
        if not self.imu or not 0<=now-self.imu[-1][0]<=.25:
            self.gps_fault("WAIT_FRESH_IMU");return
        if self.last_gps_epoch is not None:
            if epoch==self.last_gps_epoch:
                self.count("duplicate_gnss");return
            if epoch<self.last_gps_epoch or (self.gps and t<=self.gps[-1]["sample_monotonic_s"]):
                self.gps_fault("GNSS_TIME_REVERSED")
                self.check.reset("GNSS_TIME_REVERSED");return
        self.last_gps_epoch=epoch;self.last_gps_rx=now
        if len(self.gps)>=self.gps.maxlen:
            self.gps_fault("GNSS_QUEUE_OVERFLOW");return
        self.gps.append(dict(d))
        self.count("gps_fresh_epochs")

    def wheel_fault(self,reason):
        self.gps.clear();self.intervals.clear()
        self.wheel=None;self.wheel_stamp=None;self.last_wheel_rx=None
        self.last_interval=None
        self.check.break_straight(reason);self.reason=reason
        self.reject(reason)

    def add_wheel(self,stamp_key,t,vx,now):
        if not finite(t,vx,now) or not 0<=now-t<=.5:
            self.wheel_fault("WHEEL_BAD_STAMP");return
        if self.wheel_stamp is not None:
            if stamp_key==self.wheel_stamp:
                self.count("duplicate_wheel");return
            if stamp_key<self.wheel_stamp:
                self.wheel_fault("WHEEL_TIME_REVERSED");return
        prior=self.wheel;self.wheel=t;self.wheel_stamp=stamp_key
        self.last_wheel_rx=now
        if prior is None:
            self.reason="WAIT_SECOND_NATIVE_WHEEL"
            return
        dt=t-prior
        if not .04<=dt<=self.MAX_WHEEL_INTERVAL:
            self.wheel_fault("WHEEL_INTERVAL_GAP");return
        if len(self.intervals)>=self.intervals.maxlen:
            self.wheel_fault("WHEEL_QUEUE_OVERFLOW");return
        self.intervals.append((prior,t,vx))
        self.last_interval=dt;self.count("closed_wheel_intervals")

    @staticmethod
    def quality_reason(s):
        # Exact existing V6 quality bounds, separated for troubleshooting.
        if s.speed<.20:return "GNSS_SPEED_LOW"
        if s.vx<.18:return "WHEEL_SPEED_LOW"
        if not 0<s.sd<=min(.05,.10*s.speed):return "DOPPLER_SIGMA_HIGH"
        if abs(s.vx-s.speed)>max(.05,.20*s.speed):return "GNSS_WHEEL_SPEED_MISMATCH"
        if abs(s.wz)>.05:return "TURNING"
        if not (s.sigma_e>0 and s.sigma_n>0):return "GNSS_POSITION_SIGMA_INVALID"
        if not s.quality():return "OTHER_V6_QUALITY"
        return None

    def drain(self,now):
        if not self.imu or not 0<=now-self.imu[-1][0]<=.25:
            self.imu_fault("IMU_STALE_OR_INVALID");return
        if self.last_wheel_rx is not None and now-self.last_wheel_rx>self.MAX_WHEEL_INTERVAL:
            self.wheel_fault("WHEEL_STREAM_GAP")
        if self.last_gps_rx is not None and now-self.last_gps_rx>.5:
            self.gps_fault("GNSS_STREAM_GAP")
        while self.gps and now-self.gps[0]["sample_monotonic_s"]>2.5:
            self.gps.popleft();self.reject("UNMATCHED_GNSS_EXPIRED")
            self.check.break_straight("UNMATCHED_GNSS_EXPIRED")
        while self.intervals and now>=self.intervals[0][1]+self.CLOSE_HOLDBACK:
            a,b,vx=self.intervals.popleft()
            if now-b>self.MAX_CLOSE_AGE:
                self.wheel_fault("WHEEL_INTERVAL_PROCESSING_LATE");return
            matched=0
            while self.gps and self.gps[0]["sample_monotonic_s"]<=b:
                d=self.gps.popleft();t=d["sample_monotonic_s"]
                if t<=a:
                    self.reject("GNSS_OUTSIDE_COMPLETED_WHEEL_INTERVAL")
                    continue
                # Real historical IMU time association, not latest IMU at processing.
                if not self.imu:
                    self.reject("NO_HISTORICAL_IMU");self.check.break_straight("NO_HISTORICAL_IMU");continue
                q=min(self.imu,key=lambda x:abs(x[0]-t));skew=abs(q[0]-t)
                if skew>self.MAX_IMU_SKEW:
                    self.reject("IMU_GNSS_TIME_SKEW");self.check.break_straight("IMU_GNSS_TIME_SKEW");continue
                s=Sample(d["gnss_epoch_s"],t,q[1],q[2],d["speed"],d["doppler_sd"],
                    d["course_enu_rad"],vx,d["x"],d["y"],d["sigma_e"],d["sigma_n"])
                self.count("matched_epochs");matched+=1
                self.last_delay=now-t;self.last_imu_skew=skew
                self.last_matched_epoch=s.epoch
                why=self.quality_reason(s)
                if why:self.reject(why);self.reason=why
                else:self.count("qualified_epochs");self.reason="MATCHED_VALID_EPOCH"
                self.check.observe(s)
            if not matched and b-a>=.35:
                self.reject("EMPTY_NATIVE_INTERVAL")
                self.check.break_straight("EMPTY_NATIVE_INTERVAL");self.reason="EMPTY_NATIVE_INTERVAL"

    def summary(self):
        return dict(version="NATIVE_INTERVAL_SYNC_V7",
                    mode="RETROSPECTIVE_DIAGNOSTIC_NOT_LIVE_COMMAND",
                    reason=self.reason,native_wheel_interval_s=self.last_interval,
                    historical_processing_delay_s=self.last_delay,imu_gnss_skew_s=self.last_imu_skew,
                    last_matched_gnss_epoch=self.last_matched_epoch,
                    counts=dict(self.counts),rejects=dict(self.rejects))


def run_node(reference):
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped

    class NodeV6(Node):
        def __init__(self):
            super().__init__("gpsrobot_heading_enu_v6_verify")
            self.check=HeadingCheck(reference)
            self.imu=None;self.sync=NativeIntervalSync(self.check)
            self.heading_sent=False;self.last_offset=None
            self.output=ROOT/"localization/heading_enu_v6_verify.json"
            self.log_at=0.;self.last_reason=None
            self.status=self.create_publisher(String,STATUS,10)
            self.pose=self.create_publisher(PoseWithCovarianceStamped,POSE,10)
            self.create_subscription(String,"/gpsrobot/real/imu_status",self.on_imu,20)
            self.create_subscription(Odometry,"/gpsrobot/real/wheel_odom_v3",self.on_odom,20)
            self.create_subscription(String,"/gpsrobot/real/gps_status_v3",self.on_gps,20)
            self.create_timer(.1,self.tick)
            self.get_logger().info("V7 NATIVE INTERVAL HEADING | NO MOTOR COMMANDS | physical verification pending")
        def on_imu(self,msg):
            try:
                d=json.loads(msg.data)
                if d.get("valid") is not True or d.get("hold") is not False:raise ValueError()
                g=d["generation"];t=d["sample_monotonic_s"];yaw=d["yaw_relative_rad"];wz=d["yaw_rate_rad_s"]
                if not self.sync.add_imu(g,t,yaw,wz,time.monotonic()):raise ValueError()
                self.imu=(t,yaw,wz)
            except (ValueError,TypeError,KeyError,AttributeError):
                self.imu=None;self.sync.imu_fault("IMU_INVALID")
        def on_odom(self,msg):
            now=time.monotonic()
            key=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            age=(self.get_clock().now().nanoseconds-key)/1e9
            vx=msg.twist.twist.linear.x
            if (msg.header.frame_id!="odom" or msg.child_frame_id!="base_link"
                    or not finite(vx,age) or not -.1<=age<=.5):
                self.sync.wheel_fault("WHEEL_INVALID");return
            self.sync.add_wheel(key,now-max(0.,age),vx,now)
        def on_gps(self,msg):
            try:
                d=json.loads(msg.data)
                if not isinstance(d,dict):raise ValueError()
                self.sync.add_gps(d,time.monotonic())
            except (ValueError,TypeError,KeyError,AttributeError,OverflowError):
                self.sync.gps_fault("GNSS_DATA_INVALID")
        def tick(self):
            now=time.monotonic()
            if self.imu is None or not 0<=now-self.imu[0]<=.25:
                self.sync.imu_fault("IMU_STALE_OR_INVALID");self.imu=None
            else:self.sync.drain(now)
            if self.check.offset!=self.last_offset:
                self.heading_sent=False;self.last_offset=self.check.offset
            t,yaw,wz=self.imu if self.imu else (None,None,None)
            r=self.check.report(now,yaw,wz,t)
            if self.check.offset is None:self.heading_sent=False
            # Prevent feeding unverified calibration into integrated global EKF.
            # Same-receiver cross-check remains diagnostic only.
            if (r["valid"] and (r["independently_verified"] or r["sensor_crosscheck_pass"]) and not self.heading_sent
                    and self.pose.get_subscription_count()>0):
                m=PoseWithCovarianceStamped()
                m.header.stamp=(self.get_clock().now()-Duration(seconds=now-t)).to_msg()
                m.header.frame_id="map"
                y=r["yaw_enu_rad"];m.pose.pose.orientation.z=math.sin(y/2);m.pose.pose.orientation.w=math.cos(y/2)
                cov=[0.]*36
                for i in (0,7,14,21,28):cov[i]=1e6
                cov[35]=math.radians(10. if r["sensor_crosscheck_pass"] else 5.)**2;m.pose.covariance=cov
                self.pose.publish(m);self.heading_sent=True
            r["heading_sent_to_global_ekf"]=self.heading_sent
            if not r["valid"] and self.sync.reason not in ("MATCHED_VALID_EPOCH","WAIT_NATIVE_INPUTS"):
                r["sync_blocker"]=self.sync.reason
            r["sync"]=self.sync.summary()
            msg=String();msg.data=json.dumps(r,allow_nan=False);self.status.publish(msg)
            if now-self.log_at>=2. or self.last_reason!=r["reason"]:
                self.log_at=now;self.last_reason=r["reason"]
                self.get_logger().info(msg.data)
                # A log snapshot is not a persistent calibration credential; never loaded.
                try:
                    tmp=self.output.with_suffix(".tmp");tmp.write_text(json.dumps(r,indent=2));tmp.replace(self.output)
                except OSError:self.get_logger().warn("Could not write heading diagnostic file")
    rclpy.init();node=NodeV6()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

def pids_for(path):
    out=[]
    for p in Path("/proc").iterdir():
        if not p.name.isdigit() or int(p.name)==os.getpid():continue
        try:
            if p.stat().st_uid!=os.getuid():continue
            args=(p/"cmdline").read_bytes().split(b"\0")
            if not args or "python" not in Path(os.fsdecode(args[0])).name:continue
            cwd=(p/"cwd").resolve()
            if any((Path(os.fsdecode(a)) if Path(os.fsdecode(a)).is_absolute() else cwd/Path(os.fsdecode(a))).resolve()==path.resolve()
                   for a in args[1:] if a and not a.startswith(b"-")):out.append(int(p.name))
        except (OSError,ValueError,RuntimeError):pass
    return out

def install(reference):
    self_test()
    if os.environ.get("ROS_DOMAIN_ID")!="77" or not shutil.which("ros2"):
        raise SystemExit("Source ROS Jazzy and export ROS_DOMAIN_ID=77")
    d=ROOT/"sensors";d.mkdir(exist_ok=True)
    dest=d/"gpsrobot_heading_enu_v6_verify.py"
    files=[d/"gpsrobot_heading_enu_v4.py",d/"gpsrobot_heading_enu_v5_trial.py",dest]
    names={"/gpsrobot_heading_enu_v4","/gpsrobot_heading_enu_v5_trial","/gpsrobot_heading_enu_v6_verify"}
    def nodes():return subprocess.check_output(["ros2","node","list"],text=True,timeout=15).splitlines()
    pids=list(dict.fromkeys(p for f in files for p in pids_for(f)))
    current=[n for n in nodes() if n in names]
    if len(pids)>1 or len(current)>1 or (current and not pids):
        raise SystemExit("Cannot uniquely identify old heading process. Nothing changed.")
    if dest.exists() and dest.read_bytes()!=Path(__file__).read_bytes():
        backup=ROOT/"backups"/("HEADING_V6_"+str(time.time_ns()));backup.mkdir(parents=True)
        shutil.copy2(dest,backup/dest.name)
    if dest.resolve()!=Path(__file__).resolve():
        tmp=dest.with_suffix(".tmp");shutil.copy2(__file__,tmp);tmp.replace(dest)
    for p in pids:
        try:os.kill(p,signal.SIGTERM)
        except ProcessLookupError:pass
    until=time.monotonic()+15
    while time.monotonic()<until:
        if not any(pids_for(f) for f in files) and not (set(nodes())&names):break
        time.sleep(.3)
    else:raise SystemExit("Old heading still running. No duplicate started.")
    log=ROOT/"logs"/"heading_enu_v6_verify.log";log.parent.mkdir(exist_ok=True)
    argv=[sys.executable,"-u",str(dest),"--run"]
    if reference:argv+=["--reference-bearing",str(reference.bearing),"--reference-uncertainty",str(reference.uncertainty),"--reference-source",reference.source]
    with log.open("ab") as f:
        p=subprocess.Popen(argv,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if p.poll() is not None:raise SystemExit("Heading V6 exited; see "+str(log))
        if "/gpsrobot_heading_enu_v6_verify" in nodes():break
        time.sleep(.3)
    else:raise SystemExit("Heading V6 node not discovered")
    print("HEADING V6 STARTED | PID:",p.pid,flush=True)
    try:subprocess.run(["ros2","topic","echo",STATUS,"--once","--full-length"],timeout=10,check=True)
    except (subprocess.TimeoutExpired,subprocess.CalledProcessError):print("No status yet:",log)
    print("Other ROS nodes, App, Firebase, MANUAL and ESP32 unchanged. No motor commands.")
    print("Diagnostic log:",log)

if __name__=="__main__":
    a=argparse.ArgumentParser()
    g=a.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true");g.add_argument("--install",action="store_true");g.add_argument("--run",action="store_true")
    a.add_argument("--reference-bearing",type=float)
    a.add_argument("--reference-uncertainty",type=float)
    a.add_argument("--reference-source")
    o=a.parse_args()
    vals=(o.reference_bearing,o.reference_uncertainty,o.reference_source)
    if any(v is not None for v in vals) and not all(v is not None for v in vals):a.error("Supply all 3 reference fields or none")
    ref=Reference(*vals) if all(v is not None for v in vals) else None
    if o.self_test:self_test()
    elif o.install:install(ref)
    else:run_node(ref)
