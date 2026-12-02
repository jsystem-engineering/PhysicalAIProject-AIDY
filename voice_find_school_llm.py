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
init_lidar()

WIDE_CAM_INDEX = 0  # USB index for the wide-angle (body) camera
ROBOT_API_URL = "http://192.168.0.60:5000/move"
GRIPPER_API_URL = "http://192.168.0.60:5000/grip"


# 2. Communication and LLM Parsing Functions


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

def search_until_found(target, cap_wide):
    car = None
    failed_reads = 0  

    try:
        while True:
            ok, frame = cap_wide.read()
            if not ok or frame is None:
                failed_reads += 1
                if failed_reads >= 5:
                    print("[SEARCH] 카메라 읽기 5회 연속 실패, 탐색 종료")
                    return None
                time.sleep(0.1)
                continue

            failed_reads = 0

            result = model(frame, imgsz=640, conf=0.15, verbose=False)[0]

            labels = [
                f"{model.names[int(box.cls[0])]}({float(box.conf[0]):.2f})"
                for box in result.boxes
            ]
            print(f"[SEARCH] 목표={target!r} | 검출={', '.join(labels) or '없음'}")

            for box in result.boxes:
                name = model.names[int(box.cls[0])]
                conf = float(box.conf[0])

                if name == target and conf > 0.30:
                    print(f"[SEARCH] {target} 발견")
                    return frame, result

            if car is None:
                car = socket.create_connection(
                    ("192.168.0.60", 5001), timeout=2
                )
                print(f"[SEARCH] {target} 찾을 때까지 오른쪽 회전")

            car.sendall(b"ROTATE_RIGHT\n")

    except OSError as e:
        print(f"[SEARCH] 자동차 통신 오류: {e}")
        return None

    finally:
        if car is not None:
            try:
                car.sendall(b"STOP\n")
            except OSError:
                pass
            finally:
                car.close()

def execute_pipeline(target, cap_wide, picam2):
    print(f"\n[Phase 1] Starting Global Search for '{target}' using Wide Camera...")
    
    found = False

    while not found:
        detection = search_until_found(target, cap_wide)
        if detection is None:
            return
        frame_w, result = detection
        
        boxes = result.boxes

        if boxes is not None and len(boxes) > 0:
            candidates = []

            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()

                center_x = (x1 + x2) / 2
                bottom_y = y2

                candidates.append((bottom_y, center_x))

            # 화면 아래쪽에 있는 물체를 우선 선택
            candidates.sort(reverse=True)

            _, target_center_x = candidates[0]

            x, y = get_xy(target_center_x, frame_w.shape[1])

            if x is not None and y is not None:
                print(f"선택 물체 좌표: x={x:.1f}cm, y={y:.1f}cm")
        
        detected_summary = []
        for box in result.boxes:
            n = model.names[int(box.cls[0])]
            c = float(box.conf[0])
            if c > 0.20:
              detected_summary.append(f"{n}({c:.2f})")
        if detected_summary:
            print(f"[Detecting...] {', '.join(detected_summary)}")

         
        for box in result.boxes:
            name = model.names[int(box.cls[0])]
            conf = float(box.conf[0])
            
            if name == target and conf > 0.30:
                
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cx = (x1 + x2) // 2
                img_width = frame_w.shape[1]
                
                # Measure distance using LiDAR (retry 3 times)
                distance = None
                for _ in range(3):
                    distance = get_distance()
                    if distance is not None: break
                    time.sleep(0.1)                                  
                
                if distance is None:
                    print("Warning: Distance Sensor failed.")
                    return
                    
                found = True
                
                # Calculate plane coordinates (assuming ~70 deg wide camera HFOV)             
               
                # LiDAR distance is in centimeters (cm)
                HFOV = 70.0

                img_center = img_width / 2
                offset_pixel = cx - img_center
                angle = (offset_pixel / img_center) * (HFOV / 2)

                # Calculate horizontal and forward distances in cm
                x_cm = distance * math.tan(math.radians(angle))
                y_cm = distance

                # Convert cm to meters (m)
                robot_x = y_cm / 100.0
                robot_y = -x_cm / 100.0
                robot_z = 0.15  # 15 cm = 0.15 m
                
                print(f"[DEBUG] Image center: {cx}, image width: {img_width}")
                print(f"[DEBUG] LiDAR distance: {distance:.2f} cm")
                print(f"[DEBUG] Angle: {angle:.2f} deg")
                print(f"[DEBUG] x_cm={x_cm:.2f}, y_cm={y_cm:.2f}")
                print(
                    f"[DEBUG] Robot target: "
                    f"x={robot_x:.3f}, y={robot_y:.3f}, z={robot_z:.3f} m"
                )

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
        
        if found:
            break

      # Wait for the robot arm to reach the target position (adjust based on hardware speed)
    print("Waiting for the robot arm to reach the target...")
    time.sleep(2)

 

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
        # 1. 라즈베리파이 카메라를 명시적으로 첫 번째 카메라로 초기화
        print("[CAMERA] Initializing Pi camera...")
        picam2 = Picamera2(0)

        camera_config = picam2.create_preview_configuration(
            main={"format": "RGB888", "size": (640, 480)}
        )
        picam2.configure(camera_config)
        picam2.start()
        print("[CAMERA] Pi camera started.")

        # 2. USB 카메라 초기화
        print("[CAMERA] Initializing USB camera...")
        cap_wide = cv2.VideoCapture(WIDE_CAM_INDEX)

        if not cap_wide.isOpened():
            raise RuntimeError(
                f"USB camera open failed. WIDE_CAM_INDEX={WIDE_CAM_INDEX}"
            )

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
