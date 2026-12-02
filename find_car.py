from ultralytics import YOLO 
import cv2, os, json, re, socket, time, math, base64, requests 
from openai import OpenAI 
from Lidar_Function import * 
from picamera2 import Picamera2 
 
 
 
# 1. API & Model reset 
 
api_key = os.getenv("KEY") 
if not api_key: 
    raise RuntimeError("KEY environment variable NOT FOUND.") 
 
client = OpenAI( 
    api_key=api_key, 
    base_url="https://factchat-cloud.mindlogic.ai/v1/gateway",
)

model = YOLO("yolov8s.pt") 
init_lidar(start=False)   # LiDAR stays OFF until the target is centered

WIDE_CAM_INDEX = 0 # USB index for the wide-angle (body) camera

CAR_HOST = "192.168.0.60"
CAR_PORT = 5001

ROBOT_API_URL = "http://192.168.0.60:5000/move"
GRIPPER_API_URL = "http://192.168.0.60:5000/grip"

STOP_DISTANCE_CM = 37.5   # was 40: car needs to stop 2.5 cm closer
BRAKE_MARGIN_CM = 10.0      # stop early to compensate for braking lag
ARM_FORWARD_OFFSET_CM = 2.0  # extend arm 2 cm further forward
CENTER_TOLERANCE_PX = 40    # was 70: wide deadband let the car stop off-center (drift to the left)
APPROACH_TOLERANCE_PX = 60  # while driving forward, re-center only if error exceeds this
HEARTBEAT_SEC = 0.5         # re-send the active command this often (car watchdog limit is 1.5 s)
STEER_PULSE_SEC = 0.08      # brief steering nudge while driving; FORWARD resumes right after (no STOP)
STOP_TRIGGER_CM = STOP_DISTANCE_CM + BRAKE_MARGIN_CM   # 47.5 cm: only here is STOP sent while approaching
DIR_CHANGE_STOP_SEC = 0.15  # pause when reversing rotation direction
SEARCH_TURN_DIR = "ROTATE_RIGHT"   # rotate direction while searching (car only understands LEFT/RIGHT/FORWARD/STOP)
TURN_PULSE_SEC = 0.3        # duration of one centering move before STOP
SEARCH_PULSE_SEC = 0.3      # duration of one search rotation step before STOP
APPROACH_BURST_SEC = 1.0    # drive forward this long, then STOP and re-measure (must stay < 1.5 s watchdog)
STEP_PAUSE_SEC = 2.0        # stop this long after every centering move
SETTLE_SEC = 0.15          # wait after a turn pulse so the image is not motion-blurred
HFOV_DEG = 70.0             # wide camera horizontal FOV
LOST_STOP_SEC = 1.5         # stop if target not seen for this long
SEARCH_TIMEOUT_SEC = 60     # long enough for a full 360-degree sweep

# 2. Communication and LLM Parsing Functions

def send_car_command(car_socket, command):
    try:
        car_socket.sendall((command + "\n").encode("utf-8"))
        print(f"[CAR] Command sent: {command}")
        return True
    except OSError as e:
        print(f"[CAR ERROR] {e}")
        return False

def listen():
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", 5000))
    server.listen(1)
    print("Waiting for voice command on port 5000...")
    conn, addr = server.accept()
    text = conn.recv(1024).decode("utf-8")
    conn.close()
    server.close()
    print("Voice:", text)
    return text

def parse(text):
    if not text:
        return None
    try:
        res = client.chat.completions.create(
            model="claude-sonnet-5",
            messages=[
                {"role": "system", "content": "Change object to the YOLO COCO class to find object in Korean command."},
                {"role": "user", "content": f'{text}\nexample: {{"action":"find","object":"cup"}}'}
            ],
            temperature=0
        )
        reply = res.choices[0].message.content.strip()
        print("[LLM Parse]:", reply)

        match = re.search(r'\{.*\}', reply, re.DOTALL)
        if match:
            return json.loads(match.group(0))
    except Exception as e:
        print("LLM/JSON Error:", e)
    return None
    
# 3. Vision-LLM (Image Analysis -> Material & Grip Force Inference)

def find_object_with_gripper_camera(target, picam2):
    """
    집게에 장착된 PIN 카메라로 물체를 다시 탐색한다.
    반환값:
        cx, cy, frame_width, frame_height
    """

    print(f"\n[Phase 2] Gripper camera searching for '{target}'...")

    for _ in range(30):
        frame_rgb = picam2.capture_array()
        frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)

        result = model(
            frame_bgr,
            imgsz=640,
            conf=0.15,
            verbose=False
        )[0]

        for box in result.boxes:
            name = model.names[int(box.cls[0])]
            conf = float(box.conf[0])

            if name == target and conf > 0.15:
                x1, y1, x2, y2 = map(int, box.xyxy[0])

                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2

                h, w = frame_bgr.shape[:2]

                print(
                    f"[Gripper Camera] Found {target} "
                    f"conf={conf:.2f}, center=({cx},{cy})"
                )

                return cx, cy, w, h

    print(f"[Gripper Camera] Could not find '{target}'")
    return None

def analyze_material_and_force(frame_bgr):
    """Encodes the gripper frame to Base64, sends it to the LLM,

    and analyzes the material and recommended grip force.
    """
    print(">> Analyzing object material and required grip force via LLM...")
    
    # Encode OpenCV BGR frame to JPG binary, then convert to Base64
    _, buffer = cv2.imencode('.jpg', frame_bgr)
    base64_image = base64.b64encode(buffer).decode('utf-8')
    
    prompt = """
    Analyze the object in the image and return ONLY a JSON format.
    Do not include any markdown formatting like ```json.
    Format exactly like this:
    {
        "material": "plastic/glass/metal/paper/etc",
        "estimated_weight_category": "light/medium/heavy",
        "recommended_grip_force": "soft/medium/firm"
    }
    """
    
    try:
        response = client.chat.completions.create(
            model="claude-sonnet-5",
            messages=[
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": prompt},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{base64_image}"}}
                    ]
                }
            ],
            temperature=0
        )
        reply = response.choices[0].message.content.strip()
        
        # Clean response and parse JSON
        match = re.search(r'\{.*\}', reply, re.DOTALL)
        if match:
            return json.loads(match.group(0))
    except Exception as e:
        print("Vision LLM Error:", e)
    
    return None



# 4. Full Control Pipeline (Wide Search -> Move -> Gripper Analysis)

LIFT_POSITION = {       #fix
    "x": 0.0,
    "y": 0.0,
    "z": 0.30
}

HOME_POSITION = [90, 90, 90, 90, 90]

def read_fresh_frame(cap, flush=4):
    """Drop buffered (stale) frames so detection reflects the current scene."""
    for _ in range(flush):
        cap.grab()
    return cap.read()


def read_distance(retries=3):
    """Measure LiDAR Y distance (cm). LiDAR is switched on only when this is needed."""
    lidar_on()
    for _ in range(retries):
        d = get_distance()
        if d is not None:
            return d
        time.sleep(0.02)
    return None


def execute_pipeline(target, cap_wide, picam2):
    print(f"\n[Phase 1] Starting Global Search for '{target}' using Wide Camera...")

    start_time = time.time()
    found = False
    car_socket = None
    current_command = None
    last_seen = 0.0

    try:
        car_socket = socket.create_connection(
            (CAR_HOST, CAR_PORT), timeout=5
        )
        print("[CAR] Connected to car server.")
    except OSError as e:
        print(f"[CAR ERROR] {e}")
        return

    last_sent = 0.0

    def drive(command, force=False):
        """Send a command. Same command is skipped unless `force` (heartbeat)."""
        nonlocal current_command, last_sent
        if command == current_command and not force:
            return True
        ok = send_car_command(car_socket, command)
        if ok:
            current_command = command
            last_sent = time.time()
        return ok

    def heartbeat():
        """Keep the car watchdog fed: re-send the active command before 1.5 s elapse."""
        if current_command in ("FORWARD", "LEFT", "RIGHT") \
                and time.time() - last_sent >= HEARTBEAT_SEC:
            drive(current_command, force=True)

    def hold(command):
        """Keep rotating/driving in `command` without stopping.
        STOP is inserted only when the rotation direction actually reverses."""
        if current_command in ("LEFT", "RIGHT") and command in ("LEFT", "RIGHT") \
                and command != current_command:
            drive("STOP")
            time.sleep(DIR_CHANGE_STOP_SEC)
        drive(command)

    def stop_and_settle():
        drive("STOP")
        time.sleep(SETTLE_SEC)   # let car/camera settle so the next frame is sharp

    # State machine: SEARCH (rotate until the USB camera sees the target)
    #                 -> CENTER (turn until it is on the image center = LiDAR line)
    #                 -> APPROACH (drive forward, re-centering whenever it drifts)
    #                 -> arrived (LiDAR distance valid because the target is centered)
    search_dir = SEARCH_TURN_DIR
    state = "SEARCH"

    while time.time() - start_time < SEARCH_TIMEOUT_SEC:
        # --- LiDAR: checked every iteration; the ONLY thing that ends the approach ---
        if state == "APPROACH":
            d = read_distance(10)
            if d is not None and d <= STOP_TRIGGER_CM:
                stop_and_settle()
                print(f"[CAR] LiDAR stop at {d:.1f} cm (<= {STOP_TRIGGER_CM} cm).")
                state = "CENTER"   # verify centering at standstill, then hand off to the arm
        heartbeat()   # keep the watchdog fed while holding LEFT/RIGHT/FORWARD

        ret, frame_w = read_fresh_frame(cap_wide)
        if not ret:
            heartbeat()
            continue

        result = model(frame_w, imgsz=320, verbose=False)[0]

        # Pick the most confident target box
        best = None
        for box in result.boxes:
            name = model.names[int(box.cls[0])]
            conf = float(box.conf[0])
            if name == target and conf > 0.30 and (best is None or conf > best[0]):
                best = (conf, box)

        if best is None:
            if state == "APPROACH":
                # Keep driving straight through brief detection dropouts; heartbeat keeps the car alive
                heartbeat()
                if time.time() - last_seen > LOST_STOP_SEC:
                    drive("STOP")
                    print("[STATE] Target lost while driving -> SEARCH")
                    state = "SEARCH"
                    lidar_off()
                continue
            if state != "SEARCH":
                print("[STATE] Target lost -> SEARCH")
                state = "SEARCH"
                lidar_off()
            # Step-search: short turn, then STOP 2 s so the image is sharp and the car
            # cannot sweep past the object before YOLO has looked.
            drive(search_dir, force=True)
            time.sleep(SEARCH_PULSE_SEC)
            drive("STOP")
            time.sleep(STEP_PAUSE_SEC)
            continue

        last_seen = time.time()
        x1, y1, x2, y2 = map(int, best[1].xyxy[0])
        cx = (x1 + x2) // 2
        img_width = frame_w.shape[1]
        img_center = img_width / 2
        offset_px = cx - img_center
        search_dir = "ROTATE_RIGHT" if offset_px > 0 else "ROTATE_LEFT"   # if lost, rotate back this way
        steer = "LEFT" if offset_px < 0 else "RIGHT"

        if state == "APPROACH":
            # Driving: keep FORWARD, nudge the heading if the target drifts off-center
            if abs(offset_px) > APPROACH_TOLERANCE_PX:
                drive(steer)
                time.sleep(STEER_PULSE_SEC)
            # Short burst, then STOP 2 s and re-measure, so the car cannot overshoot STOP distance
            drive("FORWARD", force=True)
            time.sleep(APPROACH_BURST_SEC)
            drive("STOP")
            time.sleep(STEP_PAUSE_SEC)
            continue

        # Not approaching yet: keep rotating toward the target until it reaches the image
        # center (the line the LiDAR measures). No STOP until centered or direction reverses.
        if abs(offset_px) > CENTER_TOLERANCE_PX:
            if state != "CENTER":
                print(f"[STATE] Target seen, off-center by {offset_px:.0f}px -> CENTER")
                state = "CENTER"
            # Step-turn: one move, then STOP for 2 s, then re-check; repeats every loop
            drive(steer, force=True)
            time.sleep(TURN_PULSE_SEC)
            drive("STOP")
            time.sleep(STEP_PAUSE_SEC)
            continue

        if current_command in ("LEFT", "RIGHT"):
            # Just reached the center: stop once, then verify on a sharp frame
            stop_and_settle()
            print("[STATE] Target on image center -> STOP rotation")
            continue

        distance = read_distance(40)   # sensor was just switched on: allow ~1 s for the first sample
        if distance is None:
            print("Warning: Distance Sensor failed.")
            drive("STOP")
            lidar_off()
            car_socket.close()
            return

        if distance > STOP_TRIGGER_CM:
            print("[STATE] Centered -> APPROACH (continuous FORWARD)")
            state = "APPROACH"
            drive("FORWARD", force=True)
            continue

        drive("STOP")
        print("[CAR] Target is centered and close enough.")
        found = True

        # Reached: send the target to the robot arm
        # LiDAR distance is in centimeters (cm); assume ~70 deg wide camera HFOV
        offset_pixel = cx - img_center
        # Pinhole model: tan(angle) is linear in pixels (the old linear-angle mapping
        # underestimated the lateral offset away from the center).
        tan_angle = (offset_pixel / img_center) * math.tan(math.radians(HFOV_DEG / 2))
        angle = math.degrees(math.atan(tan_angle))

        x_cm = distance * tan_angle
        y_cm = distance

        # Convert cm to meters (m)
        robot_x = (y_cm + ARM_FORWARD_OFFSET_CM) / 100.0
        robot_y = -x_cm / 100.0
        robot_z = 0.15  # 15 cm = 0.15 m

        print(f"[DEBUG] Image center: {cx}, image width: {img_width}")
        print(f"[DEBUG] LiDAR distance: {distance:.2f} cm")
        print(f"[DEBUG] Angle: {angle:.2f} deg")
        print(f"[DEBUG] x_cm={x_cm:.2f}, y_cm={y_cm:.2f}")
        print(f"✅ Found! Distance: {distance:.1f}cm | Sending to Robot -> X:{robot_x:.3f}, Y:{robot_y:.3f}, Z:{robot_z:.3f}")

        # Send movement command to robot arm
        try:
            print("[GRIPPER] Open")
            grip_response = requests.post(
                GRIPPER_API_URL,
                json={"force": "open"},
                timeout=5
            )
            print("[GRIPPER]", grip_response.json())

            payload = {"x": robot_x, "y": robot_y, "z": robot_z, "gripper": "open"}
            req_res = requests.post(ROBOT_API_URL, json=payload, timeout=3)
            if req_res.status_code == 200:
                print(">> Robot Move Command Sent Successfully.")
            else:
                print(f"Move API Error: {req_res.status_code}")
        except Exception as e:
            print(f"Robot Connect Error: {e}")

        break

    lidar_off()
    if not found:
        print(f"Could not find '{target}' within timeout.")
        send_car_command(car_socket, "STOP")
        car_socket.close()
        return
    car_socket.close()

    # Wait for the robot arm to reach the target position (adjust based on hardware speed)   
    print("Waiting for the robot arm to reach the target...")
    time.sleep(2)

    try:
        # PIN 카메라로 물체 재탐색
        gripper_result = find_object_with_gripper_camera(
            target,
            picam2
        )

        if gripper_result is None:
            print("Gripper camera could not find the target.")
        else:
            cx_g, cy_g, img_w_g, img_h_g = gripper_result
            
            print(
                f"[Gripper Alignment] "
                f"X error: {cx_g - img_w_g / 2:.1f}, "
                f"Y error: {cy_g - img_h_g / 2:.1f}"
            )
    
    

    
        # Gripper camera (Picamera2) verification & image analysis
        print(f"\n[Phase 2] Activating Gripper Camera for material analysis...")
    
        # Drop a few frames to clear the buffer
        for _ in range(3):
            picam2.capture_array()
        
        frame_g_rgb = picam2.capture_array()
        frame_g_bgr = cv2.cvtColor(frame_g_rgb, cv2.COLOR_RGB2BGR)
    
        # Send gripper camera frame to Vision LLM to analyze material
        analysis_result = analyze_material_and_force(frame_g_bgr)
    
    
        
        if not analysis_result:
            print("Failed to analyze object properties via LLM.")
        else:
            print("\n===== Object Physical Analysis =====")
            print("Material:", analysis_result.get("material", "Unknown"))
            print("Weight:", analysis_result.get("estimated_weight_category", "Unknown"))

            grip_force = analysis_result.get("recommended_grip_force")

            if grip_force not in ("soft", "medium", "firm"):
                grip_force = "medium"

            # 1. 물체 잡기
            print(f"[GRIPPER] Grip: {grip_force}")
            grip_res = requests.post(
                GRIPPER_API_URL,
                json={"force": grip_force},
                timeout=5
            )
            grip_res.raise_for_status()

            time.sleep(5)
    except Exception as e:
        print(f"[PIPELINE ERROR] {e}")
        
    finally:
        # 6. 원위치 복귀 시도
        print("[ROBOT] Returning to home position...")

        try:
            HOME_API_URL = "http://192.168.0.60:5000/home"

            home_res = requests.post(
                HOME_API_URL,
                json={},
                timeout=10
            )

            print("[HOME] Status:", home_res.status_code)
            print("[HOME] Response:", home_res.text)
            home_res.raise_for_status()


            print("[ROBOT] Home command sent successfully.")

        except requests.RequestException as e:
            print(f"[HOME ERROR] {e}")
            


 
# Main Loop (Resource Initialization and Listening) 
 
def main(): 
    
    print("Initializing hardware...")

    cap_wide = None
    picam2 = None

    try:
        # 1. Pi camera for close-up verification and material analysis
        print("[CAMERA] Initializing Pi camera...")
        picam2 = Picamera2(0)

        camera_config = picam2.create_preview_configuration(
            main={"format": "RGB888", "size": (640, 480)}
        )
        picam2.configure(camera_config)
        picam2.start()
        print("[CAMERA] Pi camera started.")

        # 2. USB camera for YOLO object search
        print("[CAMERA] Initializing USB camera...")
        cap_wide = cv2.VideoCapture(WIDE_CAM_INDEX)

        if not cap_wide.isOpened():
            raise RuntimeError(
                f"USB camera open failed. WIDE_CAM_INDEX={WIDE_CAM_INDEX}"
            )

        cap_wide.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        cap_wide.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap_wide.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        print("[CAMERA] USB camera started.")

    except Exception as e:
        print(f"[CAMERA ERROR] Initialization failed: {e}")

        if cap_wide is not None:
            cap_wide.release()

        if picam2 is not None:
            try:
                picam2.stop()
            except Exception:
                pass
            picam2.close()

        return

    try:
        while True:
            cmd = listen()
            data = parse(cmd)

            if not data or data.get("action") != "find":
                print("Command Interpretation Failed or Action is not 'find'")
                continue

            target = data["object"]

            if target not in model.names.values():
                print(f"'{target}' is not a valid YOLO COCO class.")
                continue

           
 
            # Execute pipeline 
            execute_pipeline(target, cap_wide, picam2) 
            print("Pipeline finished. Waiting for next command...\n") 
 
    except KeyboardInterrupt: 
        print("\nProcess interrupted by user.") 
     
    finally: 
        stop_lidar() 
        cap_wide.release() 
        picam2.stop() 
        cv2.destroyAllWindows() 
        print("Hardware resources released.") 
 
if __name__ == "__main__": 
    main() 
