from firebase_credentials import load_firebase_credentials
#!/usr/bin/env python3
"""GPSRobot Jazzy/Gazebo-only Firebase command bridge.

Default: STOP and WAYPOINTS only. START is always rejected unless --enable-start.
This is NOT a physical safety controller or emergency-stop mechanism.
Do not run alongside firebase_ros_stop.py or firebase_command_monitor.py.
"""
import argparse
import hashlib
import json
import math
import re
import struct
import uuid

# LIVE_PREVIEW_ACK_V5
import getpass
import time
import urllib.error

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String
from nav_msgs.msg import Path as RosPath

from firebase_command_monitor import Firebase, validate

COMMAND_PATH = 'robot/command'
RESULT_PATH = 'robot/real_preview_result_v4'


def route_digest(points):
    if not isinstance(points,(list,tuple)) or not 4<=len(points)<=2000 or len(points)%2:
        raise ValueError("invalid route size")
    h=hashlib.sha256()
    for i,value in enumerate(points):
        if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>(90 if i%2==0 else 180):
            raise ValueError("invalid waypoint")
        h.update(struct.pack("!d",float(value) if value else 0.0))
    return h.hexdigest()

def validate_preview(cmd,now):
    if not isinstance(cmd,dict):return "INVALID_OBJECT"
    try:
        if (cmd.get("mode")!="REAL_PREVIEW_V5" or
            cmd.get("action") not in ("PREVIEW_ROUTE_V5","PREVIEW_START_V5","PREVIEW_STOP_V5") or
            str(uuid.UUID(cmd["id"]))!=cmd["id"] or
            not isinstance(cmd.get("route_id"),str) or not re.fullmatch("[0-9a-f]{32}",cmd["route_id"])):
            return "INVALID_PREVIEW_REQUEST"
        stamp=cmd["created_at"]
        if type(stamp) not in (int,float) or not math.isfinite(stamp) or not -2<=now-stamp/1000<=12:
            return "EXPIRED_PREVIEW_REQUEST"
    except (KeyError,ValueError,TypeError,AttributeError,OverflowError):return "INVALID_PREVIEW_REQUEST"
    return "VALID"

def correlated_route(cmd,cloud):
    if not isinstance(cloud,dict) or cloud.get("mode")!="PREVIEW_ONLY" or cloud.get("active") is not True or cloud.get("route_id")!=cmd["route_id"]:
        raise ValueError("ROUTE_ID_MISMATCH")
    return route_digest(cloud.get("waypoints"))

def rpp_matches(rpp,digest,now):
    stamp=rpp.get("sample_monotonic_s")
    return (rpp.get("route_ready") is True and rpp.get("route_digest")==digest
            and type(stamp) in (int,float) and math.isfinite(stamp) and 0<=now-stamp<=.5)

def start_result(rpp,supervisor,digest,now):
    b=[]
    if not rpp_matches(rpp,digest,now):b.append("ROUTE_NOT_CONFIRMED")
    if not supervisor:b.append("SUPERVISOR_STALE")
    if rpp.get("state") not in ("ALIGN","ALIGN_WAIT_STOP","TRACK","BRAKE_CORNER","TURN_CORNER","BRAKE_GOAL","WAIT_STOP"):
        b.append(str(rpp.get("state","RPP_STALE")))
    if rpp.get("rearm_required") is not False:b.append("RPP_REARM_REQUIRED")
    if supervisor:
        listed=supervisor.get("blockers")
        if not isinstance(listed,list):b.append("SUPERVISOR_INVALID")
        else:
            for x in listed:
                if isinstance(x,str) and x not in ("LIVE_INTERFACE_NOT_APPROVED","AUTO_AUTH_PROTOCOL_NOT_CONNECTED"):
                    b.append(x)
        if supervisor.get("manual_moving") is not False:b.append("MANUAL_ACTIVE_OR_UNKNOWN")
    b=list(dict.fromkeys(b))
    return ("PREVIEW_START_BLOCKED" if b else "PREVIEW_START_READY_MOTOR_DISABLED",b)


class CommandNode(Node):
    def __init__(self):
        super().__init__('gpsrobot_firebase_real_preview_v4')
        self.route_pub = self.create_publisher(
            Float64MultiArray,
            '/gpsrobot/nav/waypoints', 10)
        self.started_here = False
        self.preview_status = {}
        self.create_subscription(String, "/gpsrobot/diagnostics/rpp_real_status_v4", lambda m:self.on_preview_status("rpp",m), 10)
        self.create_subscription(String, "/gpsrobot/diagnostics/mode_supervisor_v1", lambda m:self.on_preview_status("supervisor",m), 10)

    def on_preview_status(self,key,msg):
        try:
            d=json.loads(msg.data)
            if not isinstance(d,dict) or d.get("motor_enabled") is not False: raise ValueError()
            self.preview_status[key]=(time.monotonic(),d)
        except (ValueError,TypeError):
            self.preview_status.pop(key,None)

    def current_preview(self,key,limit=.5):
        item=self.preview_status.get(key)
        return item[1] if item and 0<=time.monotonic()-item[0]<=limit else {}

    def preview_request(self,cmd,fb):
        check=validate_preview(cmd,time.time())
        detail=dict(route_id=cmd.get("route_id"),motor_enabled=False)
        def answer(code,message,blockers=None):
            detail["message"]=message
            detail["blockers"]=blockers or []
            return check,code,detail
        if check!="VALID":
            return answer("REJECTED_"+check,"Yêu cầu LIVE không hợp lệ hoặc hết hạn; AUTO vẫn khóa")
        action=cmd["action"]
        if action=="PREVIEW_STOP_V5":
            # Do not clear a newer route confirmed by a different request.
            try:
                current=fb.get("robot/route_preview_v1")
                if (isinstance(current,dict) and current.get("active") is True
                        and current.get("route_id")!=cmd["route_id"]):
                    return answer("PREVIEW_STOP_ROUTE_CHANGED","Tuyến đã thay đổi; AUTO vẫn khóa")
            except Exception:
                pass # fail closed: clearing the preview is safe
            sent=time.monotonic()
            self.stop() # clears preview route only, never the live MANUAL STOP latch
            end=sent+2.
            while time.monotonic()<end:
                self.pump(.1)
                r=self.current_preview("rpp")
                stamp=r.get("sample_monotonic_s")
                if (type(stamp) in (int,float) and sent<=stamp<=time.monotonic()
                        and r.get("route_ready") is False and r.get("route_digest") is None):
                    return answer("PREVIEW_STOPPED","RPP đã xác nhận xóa tuyến LIVE; AUTO vẫn khóa")
            return answer("PREVIEW_STOP_UNCONFIRMED","Đã gửi STOP xem thử; chưa nhận xác nhận RPP, AUTO vẫn khóa")
        try:
            cloud=fb.get("robot/route_preview_v1")
            digest=correlated_route(cmd,cloud)
        except (ValueError,TypeError,KeyError,OverflowError):
            return answer("PREVIEW_ROUTE_REJECTED","Tuyến LIVE không khớp; xác nhận lại tuyến")
        except Exception:
            return answer("PREVIEW_ROUTE_READ_FAILED","Không đọc được tuyến Firebase; AUTO vẫn khóa")
        if action=="PREVIEW_ROUTE_V5":
            if not rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):
                if self.waypoints(cloud["waypoints"])!="ROUTE_SENT_REAL_PREVIEW":
                    return answer("PREVIEW_ROUTE_REJECTED","Không có đúng một node nhận waypoint")
                end=time.monotonic()+2.0
                while time.monotonic()<end:
                    self.pump(.1)
                    if rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):break
            if not rpp_matches(self.current_preview("rpp"),digest,time.monotonic()):
                return answer("PREVIEW_ROUTE_NOT_CONFIRMED","RPP chưa xác nhận đúng tuyến; AUTO vẫn khóa")
            return answer("PREVIEW_ROUTE_CONFIRMED","RPP đã xác nhận tuyến LIVE. START chỉ kiểm tra AUTO.")
        self.pump(.1)
        rpp=self.current_preview("rpp")
        supervisor=self.current_preview("supervisor",.8)
        outcome,blockers=start_result(rpp,supervisor,digest,time.monotonic())
        labels={"ROUTE_NOT_CONFIRMED":"RPP chưa xác nhận tuyến",
                "GPS_INVALID":"GPS chưa hợp lệ","GNSS_INVALID_OR_STALE":"GPS mất hoặc dữ liệu cũ",
                "HEADING_NOT_ALIGNED":"Hướng ENU chưa căn chỉnh",
                "HEADING_NOT_ALIGNED_OR_STALE":"Hướng ENU chưa sẵn sàng",
                "HEADING_NOT_INDEPENDENTLY_VERIFIED":"Hướng tuyệt đối chưa kiểm chứng",
                "IMU_INVALID_OR_STALE":"IMU mất hoặc dữ liệu cũ",
                "IMU_INVALID":"IMU chưa hợp lệ",
                "SUPERVISOR_STALE":"Mất trạng thái bộ phân quyền",
                "MANUAL_ACTIVE_OR_UNKNOWN":"MANUAL chưa dừng",
                "RPP_REARM_REQUIRED":"Cần xác nhận tuyến mới"}
        reasons=list(dict.fromkeys(labels.get(b,labels.get(b.removeprefix("RPP_"),b)) for b in blockers))
        message=("AUTO chưa sẵn sàng: "+", ".join(reasons)) if blockers else "Kiểm tra AUTO đạt điều kiện xem thử"
        return answer(outcome,message+". Động cơ AUTO vẫn khóa.",blockers)
    def pump(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def stop(self):
        msg = Float64MultiArray()
        msg.data = []
        self.route_pub.publish(msg)
        return 'PREVIEW_ROUTE_CLEARED'

    def waypoints(self, points):
        if self.route_pub.get_subscription_count() != 1:
            return 'REJECTED_SUBSCRIBER_COUNT'
        msg = Float64MultiArray()
        msg.data = [float(p) for p in points]
        self.route_pub.publish(msg)
        return 'ROUTE_SENT_REAL_PREVIEW'

    def start(self):
        return 'REJECTED_REAL_MOTOR_DISABLED'


def main():
    parser = argparse.ArgumentParser(description='Gazebo-only Firebase ROS2 commands')
    parser.add_argument('--enable-start', action='store_true',
                        help='Allow START only after a route was processed in this session')
    args = parser.parse_args()
    print('GPSROBOT REAL PREVIEW V5 | START CHECK ONLY | MOTOR DISABLED')
    key, email, password = load_firebase_credentials()
    try:
        fb = Firebase(key, email, password)
        initial = fb.get(COMMAND_PATH)
    except Exception as exc:
        print('[LOI] Dang nhap / doc lenh:', type(exc).__name__)
        return
    finally:
        del password
    seen = initial.get('id') if isinstance(initial, dict) else None
    print('[OK] Bo qua lenh cu; theo doi lenh moi')
    rclpy.init()
    node = CommandNode()
    last_ok = time.monotonic()
    try:
        while rclpy.ok():
            node.pump(0.1)
            try:
                cmd = fb.get(COMMAND_PATH)
                last_ok = time.monotonic()
            except (urllib.error.HTTPError, OSError, TimeoutError) as exc:
                print('[CANH BAO] Firebase khong truy cap duoc:', type(exc).__name__, flush=True)
                if True:
                    print('[AN TOAN] Mat ket noi -> gui STOP vao ROS 2', flush=True)
                    node.stop()
                node.pump(1.0)
                continue
            if not isinstance(cmd, dict) or cmd.get('id') == seen:
                node.pump(0.4)
                continue
            seen = cmd.get('id')
            action = cmd.get('action')
            detail = {}
            if isinstance(action,str) and action in ("PREVIEW_ROUTE_V5","PREVIEW_START_V5","PREVIEW_STOP_V5"):
                check, outcome, detail = node.preview_request(cmd, fb)
            else:
                check = validate(cmd)
                if check != 'VALID':
                    outcome = 'REJECTED_' + check
                elif action == 'STOP':
                    outcome = node.stop()
                elif action == 'WAYPOINTS':
                    outcome = node.waypoints(cmd['waypoints'])
                elif action == 'START':
                    outcome = 'REJECTED_REAL_MOTOR_DISABLED'
                else:
                    outcome = 'REJECTED_ACTION' 
            print('LENH:', action, '|', check, '|', outcome, flush=True)
            try:
                fb.put(RESULT_PATH, {
                    'id': seen, 'action': action, 'validation': check,
                    'outcome': outcome,
                    'executed': False,
                    'updated_at': {'.sv': 'timestamp'},
                    **detail,
                })
            except Exception as exc:
                print('[CANH BAO] Khong ghi duoc phan hoi:', type(exc).__name__, flush=True)
            node.pump(0.2)
    except KeyboardInterrupt:
        print('\nDa dung cau noi.')
    finally:
        # INTEGRATED_REPAIR_V1_PREVIEW_SHUTDOWN
        try:
            if rclpy.ok():
                try:
                    node.stop()
                except Exception:
                    # Shutdown may race with the preview publication. Never
                    # suppress a publication failure while the context is live.
                    if rclpy.ok():
                        raise
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
