from ultralytics import YOLO
import cv2
import numpy as np
from Lidar_Function import get_xy, init_lidar, stop_lidar

TARGET_OBJECT = "bottle"

# Load YOLO model once
model = YOLO("yolov8n.pt")

# Initialize LiDAR
init_lidar()

# Camera Index Settings (Adjust if indices are inverted)
WIDE_CAM_INDEX = 1   # Body Wide Camera (USB)
GRIP_CAM_INDEX = 0   # Gripper Regular Camera (PIN)

cap_wide = cv2.VideoCapture(WIDE_CAM_INDEX)
cap_grip = cv2.VideoCapture(GRIP_CAM_INDEX)

# Active camera mode: 'wide' or 'grip'
active_mode = "wide"

try:
    while True:
        # 1. Read frames from both cameras to flush hardware buffers
        ret_w, frame_w = cap_wide.read()
        ret_g, frame_g = cap_grip.read()

        if not ret_w or not ret_g:
            print("[Error] Failed to read from one or both cameras.")
            break

        # 2. Select target frame based on active mode
        if active_mode == "wide":
            target_frame = frame_w
            mode_label = "Mode: WIDE (Body USB)"
        else:
            target_frame = frame_g
            mode_label = "Mode: GRIPPER (Pin)"

        # 3. YOLO inference on the active camera only (saves Raspberry Pi CPU)
        results = model(target_frame, verbose=False)
        found = False

        for result in results:
            for box in result.boxes:
                class_id = int(box.cls[0])
                name = model.names[class_id]
                confidence = float(box.conf[0])

                if name == TARGET_OBJECT and confidence >= 0.5:
                    found = True

                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    center_x = (x1 + x2) // 2
                    center_y = (y1 + y2) // 2

                    # Draw Bounding Box & Center Point
                    cv2.rectangle(target_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.circle(target_frame, (center_x, center_y), 5, (0, 0, 255), -1)

                    text = f"{name} {confidence:.2f} center=({center_x},{center_y})"
                    cv2.putText(target_frame, text, (x1, y1 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                    # Calculate real coordinates using LiDAR (primarily used in wide mode)
                    real_x, real_y = get_xy(center_x, target_frame.shape[1])
                    print(f"[{active_mode.upper()}] Coordinates: ({real_x}, {real_y}) | Found: {name} ({confidence:.2f})")

        if not found:
            cv2.putText(target_frame, f"Searching {TARGET_OBJECT}...", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        # Overlay active mode information
        cv2.putText(target_frame, mode_label, (20, target_frame.shape[0] - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("Dual Camera Tracking", target_frame)

        # 4. Keyboard controls
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("w"):   # Switch to Body Wide Camera
            active_mode = "wide"
            print("\n[Switch] Switched to WIDE Camera (Global Search)")
        elif key == ord("g"):   # Switch to Gripper Regular Camera
            active_mode = "grip"
            print("\n[Switch] Switched to GRIPPER Camera (Precision Inspection)")

except KeyboardInterrupt:
    print("\nProgram stopped by user.")

finally:
    # Release all resources safely
    stop_lidar()
    cap_wide.release()
    cap_grip.release()
    cv2.destroyAllWindows()
    print("All cameras and LiDAR safely closed.")
