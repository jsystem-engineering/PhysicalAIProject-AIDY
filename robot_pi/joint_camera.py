import cv2
import time
import threading

from gripper_servo import set_gripper_angle, GRIPPER_ANGLES


# ===== setting =====
CAMERA_INDEX = 0
GRIPPER_CLOSE_START = 0     
GRIP_FORCE = "medium"       # soft | medium | firm (see gripper_servo.GRIPPER_ANGLES)
GRIPPER_CLOSE_END = GRIPPER_ANGLES[GRIP_FORCE]
ANGLE_STEP = 2              
MOVE_INTERVAL = 0.08        
STABLE_FRAMES = 5           

# ===== current =====
current_angle = GRIPPER_CLOSE_START
gripper_running = False
grasped = False
camera_thread = None
object_seen = threading.Event()   # set once the camera sees the object


# ===== control gripper =====
def stop_gripper():
    global gripper_running

    gripper_running = False
    set_gripper_angle(current_angle) 
    print(f"[GRIPPER] STOP - angle = {current_angle}")


def close_gripper():
    global current_angle, gripper_running, grasped

    grasped = False

    # keep the gripper open at GRIPPER_CLOSE_START until the camera sees the object
    set_gripper_angle(current_angle)
    print(f"[GRIPPER] Holding open at {current_angle} until object is seen...")
    while not object_seen.wait(0.2):
        if camera_thread is not None and not camera_thread.is_alive():
            print("[GRIPPER] Camera stopped before object was seen - staying open")
            return

    gripper_running = True
    print("[GRIPPER] Object seen - Closing...")

    while gripper_running and current_angle < GRIPPER_CLOSE_END:
        current_angle = min(current_angle + ANGLE_STEP, GRIPPER_CLOSE_END)

        set_gripper_angle(current_angle)
        print(f"[GRIPPER] angle = {current_angle}")

        time.sleep(MOVE_INTERVAL)

        
    gripper_running = False
    print("[GRIPPER] Maximum angle reached")


# ===== detect object =====
def detect_object(frame):
    height, width = frame.shape[:2]

    # only center frame
    x1, x2 = int(width * 0.25), int(width * 0.75)
    y1, y2 = int(height * 0.25), int(height * 0.75)

    gray = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)

    
    _, binary = cv2.threshold(gray, 80, 255, cv2.THRESH_BINARY)
    contours, _ = cv2.findContours(
        binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    
    detected = any(cv2.contourArea(c) > 1500 for c in contours)

    return detected, (x1, y1, x2, y2)


# ===== Camera =====
def draw_text(frame, text, y, color, scale=0.7, thickness=2):
    cv2.putText(
        frame, text, (20, y),
        cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness
    )


def camera_loop():
    global grasped

    cap = cv2.VideoCapture(CAMERA_INDEX)

    if not cap.isOpened():
        print("[ERROR] Camera open failed")
        return

    stable_count = 0

    print("[CAMERA] Camera started")

    while True:
        ret, frame = cap.read()

        if not ret:
            print("[ERROR] Camera frame failed")
            break

        detected, (x1, y1, x2, y2) = detect_object(frame)

        # ROI
        cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 0, 0), 2)

        if detected:
            stable_count += 1
            draw_text(
                frame,
                f"OBJECT DETECTED {stable_count}/{STABLE_FRAMES}",
                40, (0, 255, 0)
            )
        else:
            stable_count = 0
            draw_text(frame, "NO OBJECT", 40, (0, 0, 255))

      
        if stable_count >= STABLE_FRAMES:
            if not object_seen.is_set():
                print("[VISION] Object detected - start closing")
                object_seen.set()
            grasped = True
            draw_text(frame, "GRASPED!", 80, (0, 255, 0), scale=1.0, thickness=3)

        cv2.imshow("Gripper Camera", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()


# ===== System Execute =====
if __name__ == "__main__":
    print("==============================")
    print(" Gripper Vision System")
    print("==============================")

    camera_thread = threading.Thread(target=camera_loop)
    camera_thread.start()

    close_gripper()

    camera_thread.join()

    print("[SYSTEM] Finished")
