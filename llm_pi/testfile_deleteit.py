import cv2
import numpy as np
from picamera2 import Picamera2
from ultralytics import YOLO

# 1. Camera Configurations
WIDE_CAM_INDEX = 1  # USB Wide Camera (Body)
FRAME_WIDTH = 320
FRAME_HEIGHT = 240
TARGET_OBJECT = "bottle"

# 2. Initialize YOLO Model
model = YOLO("yolov8n.pt")

# 3. Initialize USB Wide Camera
cap_wide = cv2.VideoCapture(WIDE_CAM_INDEX)
cap_wide.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
cap_wide.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

# 4. Initialize CSI Gripper Camera using Picamera2
picam2 = Picamera2()
picam2_config = picam2.create_preview_configuration(
    main={"format": "RGB888", "size": (FRAME_WIDTH, FRAME_HEIGHT)}
)
picam2.configure(picam2_config)
picam2.start()

if not cap_wide.isOpened():
  print("[Error] Failed to open USB Wide Camera.")
  exit(1)

print("\n=== Dual Camera Test Running (USB + Picamera2) ===")
print("- Press 'w': Run YOLO detection on Wide camera (Body)")
print("- Press 'g': Run YOLO detection on Gripper camera (PIN/CSI)")
print("- Press 'q': Quit test\n")

active_cam = "wide"

try:
  while True:
    # Read USB Wide camera frame
    ret_w, frame_w = cap_wide.read()
    if not ret_w:
      continue

    # Capture CSI Gripper camera frame
    frame_g_rgb = picam2.capture_array()
    frame_g = cv2.cvtColor(frame_g_rgb, cv2.COLOR_RGB2BGR)

    frame_w = cv2.resize(frame_w, (FRAME_WIDTH, FRAME_HEIGHT))

    # Select target frame for YOLO inference
    if active_cam == "wide":
      target_frame = frame_w
    else:
      target_frame = frame_g

    # Run YOLO inference
    results = model(target_frame, verbose=False)

    for result in results:
      for box in result.boxes:
        cls_id = int(box.cls[0])
        name = model.names[cls_id]
        conf = float(box.conf[0])

        if name == TARGET_OBJECT and conf >= 0.5:
          x1, y1, x2, y2 = map(int, box.xyxy[0])
          cx = (x1 + x2) // 2
          cy = (y1 + y2) // 2

          cv2.rectangle(target_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
          cv2.circle(target_frame, (cx, cy), 4, (0, 0, 255), -1)
          cv2.putText(
              target_frame,
              f"{name} {conf:.2f}",
              (x1, max(15, y1 - 8)),
              cv2.FONT_HERSHEY_SIMPLEX,
              0.5,
              (0, 255, 0),
              2,
          )
          print(
              f"[{active_cam.upper()}] Found {name} at Center=({cx}, {cy}),"
              f" Conf={conf:.2f}"
          )

    # Label feeds
    cv2.putText(
        frame_w,
        "WIDE (Body)",
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255) if active_cam == "wide" else (180, 180, 180),
        2,
    )
    cv2.putText(
        frame_g,
        "GRIPPER (CSI)",
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255) if active_cam == "grip" else (180, 180, 180),
        2,
    )

    # Display side-by-side
    combined_view = np.hstack((frame_w, frame_g))
    cv2.imshow("Dual Camera Test - Left: Wide | Right: Gripper", combined_view)

    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
      break
    elif key == ord("w"):
      active_cam = "wide"
      print(">> Switched YOLO target to WIDE camera")
    elif key == ord("g"):
      active_cam = "grip"
      print(">> Switched YOLO target to GRIPPER camera")

except KeyboardInterrupt:
  print("\nTest interrupted by user.")

finally:
  picam2.stop()
  cap_wide.release()
  cv2.destroyAllWindows()
  print("All camera resources released.")
