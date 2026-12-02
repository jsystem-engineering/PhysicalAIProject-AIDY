
import cv2
import csv
import time
import statistics
from ultralytics import YOLO
from picamera2 import Picamera2

TARGET = "remote"
N = 10

model = YOLO("yolov8s.pt")
cam = Picamera2(0)

config = cam.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)}
)
cam.configure(config)
cam.start()
time.sleep(2)

results = []

try:
    for i in range(N):
        frame = cam.capture_array()
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        pred = model(
            frame, imgsz=640, conf=0.15, verbose=False
        )[0]

        found = False

        for box in pred.boxes:
            name = model.names[int(box.cls[0])]
            if name != TARGET:
                continue

            x1, y1, x2, y2 = map(int, box.xyxy[0])
            cx = (x1 + x2) / 2
            cy = (y1 + y2) / 2
            conf = float(box.conf[0])

            ex = cx - frame.shape[1] / 2
            ey = cy - frame.shape[0] / 2

            results.append([i + 1, cx, cy, ex, ey, conf])
            print(
                f"{i+1:02d}: center=({cx:.1f},{cy:.1f}) "
                f"X={ex:.1f} Y={ey:.1f} conf={conf:.2f}"
            )
            found = True
            break

        if not found:
            print(f"{i+1:02d}: NOT DETECTED")

        time.sleep(0.2)

finally:
    cam.stop()
    cam.close()


if results:
    xs = [r[3] for r in results]
    ys = [r[4] for r in results]

    print("\n===== Measurement Summary =====")
    print(f"Detection rate: {len(results)}/{N}")
    print(f"Mean X error: {statistics.mean(xs):.2f} px")
    print(f"Mean Y error: {statistics.mean(ys):.2f} px")
    print(f"X SD: {statistics.stdev(xs) if len(xs)>1 else 0:.2f} px")
    print(f"Y SD: {statistics.stdev(ys) if len(ys)>1 else 0:.2f} px")
