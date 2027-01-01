import cv2
import time
from pathlib import Path
from ultralytics import YOLO

ROOT = Path.home() / "GPSRobot_AI"

# MODEL 1 - VAT CAN
obstacle = YOLO(
    str(ROOT / "models/best_vatcan.pt")
)

# MODEL 2 - MAT DUONG
road = YOLO(
    str(ROOT / "models/best_landuong.pt")
)

print("MODEL 1:", obstacle.names)
print("MODEL 2:", road.names)

cap = cv2.VideoCapture(0)

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

if not cap.isOpened():
    raise RuntimeError("Khong mo duoc camera")

print("GPSRobot Dual AI Started")

try:
    while True:

        start = time.perf_counter()

        ret, frame = cap.read()

        if not ret:
            print("Camera read failed")
            break

        # MODEL 1
        r1 = obstacle.predict(
            frame,
            imgsz=416,
            conf=0.25,
            device="cpu",
            verbose=False
        )[0]

        # MODEL 2
        r2 = road.predict(
            frame,
            imgsz=640,
            conf=0.25,
            device="cpu",
            verbose=False
        )[0]

        # Hien thi mask mat duong
        output = r2.plot(boxes=False)

        # Hien thi vat can tren cung anh
        output = r1.plot(img=output)

        # Toc do xu ly
        elapsed = time.perf_counter() - start
        fps = 1.0 / max(elapsed, 0.001)

        cv2.putText(
            output,
            f"GPSRobot Dual AI | FPS: {fps:.1f}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 0),
            2
        )

        cv2.imshow("GPSRobot - Dual AI", output)

        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break

finally:
    cap.release()
    cv2.destroyAllWindows()
