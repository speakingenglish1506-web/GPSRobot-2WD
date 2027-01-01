import cv2
import json
import time
import threading
import numpy as np
import rclpy

from array import array
from pathlib import Path
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image, CompressedImage
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ultralytics import YOLO

ROOT = Path.home() / "GPSRobot_AI"

class GPSRobotPerception(Node):

    def __init__(self):
        super().__init__("gpsrobot_perception_preview")

        self.obstacle = YOLO(
            str(ROOT / "models/best_vatcan.pt")
        )

        self.road = YOLO(
            str(ROOT / "models/best_landuong.pt")
        )

        self.pub_objects = self.create_publisher(
            String, "/gpsrobot/ai/obstacles", 1
        )

        self.pub_road = self.create_publisher(
            Image, "/gpsrobot/ai/road_mask", 1
        )

        self.pub_pothole = self.create_publisher(
            Image, "/gpsrobot/ai/pothole_mask", 1
        )

        self.pub_preview = self.create_publisher(
            Image, "/gpsrobot/ai/preview", 1
        )

        self.pub_status = self.create_publisher(
            String, "/gpsrobot/ai/status", 1
        )

        self.cap = None
        self.camera_path = "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_AEEA355F-video-index0"
        self.camera_retry_at = 0.0
        self.camera_offline = False

        # RAW_VIDEO_V1: single USB reader; latest-frame buffer, no inference in capture thread.
        self.raw_pub = self.create_publisher(CompressedImage,
            '/gpsrobot/camera/image_raw/compressed',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.capture_stop = threading.Event()
        self.capture_lock = threading.Lock()
        self.capture_latest = None
        self.capture_seq = 0
        self.capture_thread = None
        self.frame_id = 0

        print("MODEL 1:", self.obstacle.names)
        print("MODEL 2:", self.road.names)
        print("PREVIEW MODE - NO MOTOR CONTROL")

    def publish_image(
        self, publisher, image, encoding, stamp
    ):
        image = np.ascontiguousarray(image)

        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = "camera_optical_frame"
        msg.height = image.shape[0]
        msg.width = image.shape[1]
        msg.encoding = encoding
        msg.is_bigendian = 0
        msg.step = image.strides[0]
        msg.data = array("B", image.tobytes())

        publisher.publish(msg)

    def publish_json(self, publisher, payload):
        msg = String()
        msg.data = json.dumps(payload)
        publisher.publish(msg)

    def close_camera(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def camera_frame(self):
        if self.cap is None:
            if time.monotonic() < self.camera_retry_at:
                return None
            self.camera_retry_at = time.monotonic() + 2.0
            if not Path(self.camera_path).exists():
                return None
            try:
                self.cap = cv2.VideoCapture(self.camera_path, cv2.CAP_V4L2)
                if not self.cap.isOpened():
                    self.close_camera()
                    return None
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                self.cap.set(cv2.CAP_PROP_FPS, 15)
            except (cv2.error, OSError):
                self.close_camera()
                return None
        try:
            ok, frame = self.cap.read()
        except (cv2.error, OSError):
            ok, frame = False, None
        if not ok or frame is None or frame.size == 0:
            self.close_camera()
            self.camera_retry_at = time.monotonic() + 2.0
            return None
        if frame.shape[:2] != (480, 640):
            self.close_camera()
            self.camera_retry_at = time.monotonic() + 2.0
            return None
        return frame

    def capture_loop(self):
        try:
            while not self.capture_stop.is_set() and rclpy.ok():
                frame = self.camera_frame()
                if self.capture_stop.is_set():
                    break
                if frame is None:
                    with self.capture_lock:
                        self.capture_latest = None
                    self.capture_stop.wait(.15)
                    continue
                stamp = self.get_clock().now().to_msg()
                captured = time.monotonic()
                self.capture_seq += 1
                # AI uses a copy. JPEG is encoded from unmodified camera pixels.
                with self.capture_lock:
                    self.capture_latest = (self.capture_seq, captured, stamp, frame.copy())
                try:
                    ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                    if ok and not self.capture_stop.is_set() and rclpy.ok() and time.monotonic()-captured < .35:
                        msg = CompressedImage()
                        msg.header.stamp = stamp
                        msg.header.frame_id = 'camera_optical_frame'
                        msg.format = 'jpeg'
                        msg.data = jpg.tobytes()
                        self.raw_pub.publish(msg)
                except (cv2.error, ValueError) as e:
                    self.get_logger().warning('Raw JPEG failed: '+str(e), throttle_duration_sec=2.)
        except Exception as e:
            if not self.capture_stop.is_set() and rclpy.ok():
                self.get_logger().error('Capture worker stopped: '+str(e))
        finally:
            self.close_camera()
            with self.capture_lock:
                self.capture_latest = None

    def stop_capture(self):
        self.capture_stop.set()
        if self.capture_thread is not None:
            self.capture_thread.join(timeout=3.)
        else:
            self.close_camera()

    def report_camera_offline(self):
        stamp = self.get_clock().now().to_msg()
        self.publish_json(self.pub_status, {
            "mode": "PREVIEW", "camera_ok": False,
            "road_detected": False, "reason": "CAMERA_RECONNECTING",
            "frame": self.frame_id, "stamp_sec": stamp.sec,
            "stamp_nanosec": stamp.nanosec
        })
        if not self.camera_offline:
            self.get_logger().warning("C920 offline; retrying USB. NO MOTOR CONTROL.")
            self.camera_offline = True
        # Local window only: never send artificial or old images to AI/WebRTC.
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.putText(blank, "C920 OFFLINE - RECONNECTING", (25, 240),
                    cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 255), 2)
        cv2.imshow("GPSRobot Perception V1", blank)
        rclpy.spin_once(self, timeout_sec=0.0)

    def run(self):

        self.capture_thread = threading.Thread(target=self.capture_loop, name='c920-raw-capture', daemon=True)
        self.capture_thread.start()
        print('RAW VIDEO V1: independent camera JPEG -> WebRTC; AI preview remains separate', flush=True)
        last_seq = -1
        while rclpy.ok():
            start = time.perf_counter()
            with self.capture_lock:
                sample = self.capture_latest
            if sample is None or time.monotonic()-sample[1] > .8:
                self.report_camera_offline()
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
                time.sleep(.15)
                continue
            seq, captured, stamp, frame = sample
            if seq == last_seq:
                if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                    break
                time.sleep(.01)
                continue
            last_seq = seq
            if self.camera_offline:
                self.get_logger().info("C920 recovered; PREVIEW ONLY.")
                self.camera_offline = False

            self.frame_id += 1

            h, w = frame.shape[:2]

            # MODEL 1 - OBSTACLES
            r1 = self.obstacle.predict(
                frame,
                imgsz=416,
                conf=0.25,
                device="cpu",
                verbose=False
            )[0]

            # MODEL 2 - ROAD
            r2 = self.road.predict(
                frame,
                imgsz=640,
                conf=0.25,
                device="cpu",
                retina_masks=True,
                verbose=False
            )[0]

            # OBSTACLE DATA
            objects = []

            if r1.boxes is not None:

                for box in r1.boxes:

                    cid = int(box.cls.item())

                    objects.append({
                        "class_id": cid,
                        "class": r1.names[cid],
                        "confidence": float(
                            box.conf.item()
                        ),
                        "xyxy": box.xyxy[0].tolist()
                    })

            # ROAD AND POTHOLE MASKS
            road_mask = np.zeros(
                (h, w), dtype=np.uint8
            )

            pothole_mask = np.zeros(
                (h, w), dtype=np.uint8
            )

            if r2.masks is not None:

                masks = (
                    r2.masks.data
                    .cpu().numpy()
                )

                classes = (
                    r2.boxes.cls
                    .cpu().numpy()
                    .astype(int)
                )

                for mask, cid in zip(
                    masks, classes
                ):

                    name = r2.names[cid].lower()

                    if mask.shape != (h, w):
                        raise RuntimeError(
                            "Unexpected mask size"
                        )

                    if name == "road":
                        road_mask[mask > 0.5] = 255

                    elif name == "pothole":
                        pothole_mask[mask > 0.5] = 255

            # PREVIEW COLORS
            overlay = frame.copy()

            overlay[road_mask > 0] = (
                0, 255, 0
            )

            overlay[pothole_mask > 0] = (
                0, 0, 255
            )

            output = cv2.addWeighted(
                frame, 0.65,
                overlay, 0.35, 0
            )

            output = r1.plot(img=output)

            elapsed = time.perf_counter() - start
            fps = 1.0 / max(elapsed, 0.001)

            road_ratio = float(
                np.count_nonzero(road_mask)
                / road_mask.size
            )

            timing = {
                "frame": self.frame_id,
                "stamp_sec": stamp.sec,
                "stamp_nanosec": stamp.nanosec
            }

            # PUBLISH ROS2 DATA
            self.publish_json(
                self.pub_objects,
                {
                    **timing,
                    "width": w,
                    "height": h,
                    "objects": objects
                }
            )

            self.publish_image(
                self.pub_road,
                road_mask,
                "mono8",
                stamp
            )

            self.publish_image(
                self.pub_pothole,
                pothole_mask,
                "mono8",
                stamp
            )

            cv2.putText(
                output,
                f"PREVIEW | FPS: {fps:.1f}",
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (255, 255, 255), 2
            )

            cv2.putText(
                output,
                f"Road: {road_ratio*100:.1f}%"
                f" | Objects: {len(objects)}",
                (10, 55),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65, (255, 255, 255), 2
            )

            self.publish_image(
                self.pub_preview,
                output,
                "bgr8",
                stamp
            )

            self.publish_json(
                self.pub_status,
                {
                    **timing,
                    "mode": "PREVIEW",
                    "camera_ok": True,
                    "road_detected": bool(
                        np.any(road_mask)
                    ),
                    "road_ratio": road_ratio,
                    "obstacle_count": len(objects),
                    "processing_ms": elapsed * 1000,
                    "estimated_fps": fps
                }
            )

            cv2.imshow(
                "GPSRobot Perception V1",
                output
            )

            rclpy.spin_once(
                self, timeout_sec=0.0
            )

            if cv2.waitKey(1) & 0xFF in (
                27, ord("q")
            ):
                break


def main():

    rclpy.init()
    node = None

    try:
        node = GPSRobotPerception()
        node.run()

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:
            node.stop_capture()
            node.destroy_node()

        cv2.destroyAllWindows()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
