import cv2
import time
from ultralytics import YOLO
from picamera2 import Picamera2
from Lidar_Function import init_lidar, stop_lidar, get_xy
from llm_bridge import parse_command

# Configuration Constants
WIDE_CAM_INDEX = 1        # Body Wide Camera (USB)
FRAME_WIDTH = 640
FRAME_HEIGHT = 480
TARGET_CONFIDENCE = 0.5

# Initialize YOLO model once
model = YOLO("yolov8n.pt")


def detect_from_frame(frame, target_object):
    """
    Runs YOLO inference on a single frame and returns the highest confidence detection.
    """
    results = model(frame, verbose=False)
    best = None
    best_conf = 0

    for r in results:
        for box in r.boxes:
            cls_id = int(box.cls[0])
            name = model.names[cls_id]
            conf = float(box.conf[0])

            if name != target_object or conf < TARGET_CONFIDENCE:
                continue

            if conf > best_conf:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2

                best = {
                    "name": name,
                    "confidence": conf,
                    "center_x": cx,
                    "center_y": cy,
                    "box": (x1, y1, x2, y2),
                    "frame": frame
                }
                best_conf = conf

    return best


def main():
    # 1. Initialize Hardware (LiDAR, USB Wide Camera, CSI Gripper Camera)
    init_lidar()
    
    cap_wide = cv2.VideoCapture(WIDE_CAM_INDEX)
    cap_wide.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap_wide.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    picam2 = Picamera2()
    picam2_config = picam2.create_preview_configuration(
        main={"format": "RGB888", "size": (FRAME_WIDTH, FRAME_HEIGHT)}
    )
    picam2.configure(picam2_config)
    picam2.start()

    if not cap_wide.isOpened():
        print("[Error] Failed to open USB Wide Camera.")
        return

    print("\n[System Ready] Sensors and cameras initialized successfully.")

    try:
        while True:
            user_input = input("\nEnter Command (Type 'exit' to quit): ")
            if user_input.strip() == "exit":
                break

            # 2. Natural Language Parsing via LLM
            command = parse_command(user_input)
            if not command or command.get("action") != "find":
                print("[Error] Invalid or unrecognized command.")
                continue

            target_object = command.get("object")
            print(f"\n[Target Object] {target_object}")

            # -----------------------------------------------------------------
            # Step 1: Global Search via Wide Camera (Body USB) + LiDAR
            # -----------------------------------------------------------------
            print("[Step 1] Scanning workspace with Wide Camera...")
            wide_detection = None

            # Flush buffer and attempt detection over a short frame sequence
            for _ in range(15):
                ret_w, frame_w = cap_wide.read()
                if not ret_w:
                    continue
                wide_detection = detect_from_frame(frame_w, target_object)
                if wide_detection:
                    break
                time.sleep(0.05)

            if wide_detection is None:
                print(f"[YOLO] '{target_object}' not found in Wide Camera view.")
                continue

            cx = wide_detection["center_x"]
            real_x, real_y = get_xy(cx, FRAME_WIDTH)

            if real_x is None:
                print("[LiDAR] Failed to compute 2D/3D physical coordinates.")
                continue

            print(f"[Step 1 Complete] Target found at physical coords: X={real_x:.1f}, Y={real_y:.1f}")

            # -----------------------------------------------------------------
            # Step 2: Robot Arm Approach (Movement Execution)
            # -----------------------------------------------------------------
            print(f"[Step 2] Moving robot arm to approach position (X={real_x:.1f}, Y={real_y:.1f})...")
            # TODO: Insert robot arm motor movement code here
            # 예: robot_arm.move_to(real_x, real_y, approach_z=150)
            time.sleep(1.0)  # Simulated movement delay

            # -----------------------------------------------------------------
            # Step 3: Precision Targeting via Gripper Camera (Picamera2)
            # -----------------------------------------------------------------
            print("[Step 3] Verifying target alignment with Gripper Camera...")
            grip_detection = None

            for _ in range(10):
                frame_g_rgb = picam2.capture_array()
                frame_g = cv2.cvtColor(frame_g_rgb, cv2.COLOR_RGB2BGR)
                
                grip_detection = detect_from_frame(frame_g, target_object)
                if grip_detection:
                    break
                time.sleep(0.05)

            if grip_detection is None:
                print("[Warning] Object not aligned in Gripper Camera. Fine adjustment required.")
                continue

            print(f"[Step 3 Complete] Target confirmed! Gripper Center: ({grip_detection['center_x']}, {grip_detection['center_y']})")

            # -----------------------------------------------------------------
            # Step 4: Object Analysis & Grasping
            # -----------------------------------------------------------------
            print("[Step 4] Ready for material analysis and grasping execution.")
            # grip_detection['frame'] 이미지를 LLM에 전달하여 재질 및 파지력을 추론한 뒤 집기 수행

    except KeyboardInterrupt:
        print("\n[Terminated] Process stopped by user.")

    finally:
        # Safe release of all hardware resources
        stop_lidar()
        cap_wide.release()
        picam2.stop()
        cv2.destroyAllWindows()
        print("[Shutdown] All sensors and cameras released safely.")


if __name__ == "__main__":
    main()
