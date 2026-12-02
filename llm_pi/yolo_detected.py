from ultralytics import YOLO
import cv2
import atexit

model = YOLO("yolov8n.pt")

def detect_object(cap, target):
  """Detects the target object from the given camera object (cap)

  and returns the result with the highest confidence.
  """
  if cap is None or not cap.isOpened():
    print("[Error] Camera is not opened.")
    return None

  # Clear camera buffer and grab the latest frame (to prevent latency on Raspberry Pi)
  ret = False
  frame = None
  for _ in range(5):
    ret, frame = cap.read()

  if not ret or frame is None:
    print("[Error] Failed to read frame from camera.")
    return None
    
  results = model(frame, verbose=False)

  best = None
  best_conf = 0

  for r in results:
    for box in r.boxes:
      cls = int(box.cls[0])
      name = model.names[cls]
      conf = float(box.conf[0])

      # Skip if not the target object or confidence is too low
      if name != target or conf < 0.5:
        continue

      # Select the object with the highest confidence
      if conf > best_conf:
        x1, y1, x2, y2 = map(int, box.xyxy[0])
        cx = (x1 + x2) // 2
        cy = (y1 + y2) // 2

        best = {
            "center_x": cx,
            "center_y": cy,
            "confidence": conf,
            "box": (x1, y1, x2, y2),
            "frame": frame,  # Include frame for potential LLM analysis later
        }
        best_conf = conf

  return best
