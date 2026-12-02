"""All hardware-specific values for the remote-control pickup demo.
Values marked CALIBRATE / PLACEHOLDER must be measured on the real robot."""
import os

_HERE = os.path.dirname(os.path.abspath(__file__))

# ---- YOLO / camera (LLM Pi) -------------------------------------------------
YOLO_MODEL_PATH = os.path.join(_HERE, "models", "yolov8n.pt")  # COCO model
REMOTE_CLASS_ID = 65          # COCO class 65 = "remote" (verified against model.names at start-up)
YOLO_CONF = 0.35
YOLO_IMGSZ = 320
CAMERA_INDEX = 0              # OpenCV V4L2 index: check with `v4l2-ctl --list-devices`
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FLUSH_FRAMES = 2       # stale buffered frames to drop before each detection
ALIGN_TOLERANCE_PX = 30       # |bbox centre x - image centre x| allowed
ALIGN_STABLE_FRAMES = 3       # consecutive in-tolerance frames (vehicle not moving)
DETECT_STABLE_FRAMES = 2      # consecutive detections before searching stops

# ---- Search (base rotation, no pan/tilt) -------------------------------------
SEARCH_PULSE_S = 0.12         # one ROTATE pulse; car_server notes ~3-8 deg per 0.12 s. CALIBRATE
SEARCH_SETTLE_S = 0.35        # wait after each pulse before grabbing a frame
SEARCH_SWEEP_PULSES = 10      # pulses each way from the start heading (bounded sweep)
SEARCH_TIMEOUT_S = 60.0       # hard limit for SEARCHING (also covers re-search from ALIGNING)

# ---- Alignment ---------------------------------------------------------------
ALIGN_PULSE_S = 0.06
ALIGN_MAX_ATTEMPTS = 25
ALIGN_LOST_FRAMES = 8         # target missing this many frames -> back to SEARCHING

# ---- LiDAR (VL53L1X, LLM Pi) -------------------------------------------------
LIDAR_I2C_BUS = 1
LIDAR_I2C_ADDRESS = 0x29
LIDAR_MODE = 2                # 1 short(~1.3 m) / 2 medium(~3 m) / 3 long
LIDAR_MIN_VALID_MM = 20
LIDAR_MAX_VALID_MM = 3000
LIDAR_SAMPLES = 3             # median of this many reads per measurement
LIDAR_TARGET_MM = 400         # wanted distance: FRONT EDGE of vehicle -> remote
# Sensor reading minus true front-edge distance. Positive when the sensor sits
# BEHIND the front edge. None = not calibrated -> real run refuses to start.
# Measure with:  python test_lidar.py --calibrate <true_front_edge_mm>
LIDAR_TO_FRONT_EDGE_MM = None  # CALIBRATE

# ---- Driving (existing car_server.py on the Robot Pi, TCP newline commands) ---
CAR_HOST = "192.168.0.60"     # Robot Pi (car_server.py allows 192.168.0.104 / .60 / 127.0.0.1)
CAR_PORT = 5001
CAR_CONNECT_TIMEOUT_S = 3.0
# car_server has fixed wheel duty (no speed command), so "speed" here = pulse length.
FORWARD_SPEED_MM_S = 100.0    # measured travel speed during a pulse. CALIBRATE: test_motors.py --calibrate
MAX_FORWARD_PULSE_S = 0.50    # longest pulse = "maximum driving speed" limit
MIN_FORWARD_PULSE_S = 0.05    # shortest pulse (car_server handles timed pulses itself)
SLOW_ZONE_MM = 250            # inside this much remaining distance, pulses are capped:
APPROACH_SLOW_PULSE_S = 0.12
PULSE_FRACTION = 0.5          # each pulse covers at most this fraction of the remaining distance
PULSE_SETTLE_S = 0.25         # wait after a pulse (pulse + coast) before measuring
STOP_TOLERANCE_MM = 10        # remaining distance <= this counts as "arrived"
OVERSHOOT_LIMIT_MM = 30       # stopped this far INSIDE the target -> ERROR, no pickup
APPROACH_LOST_FRAMES = 3      # consecutive frames without the remote -> stop
APPROACH_MAX_PULSES = 80
STOP_CONFIRM_S = 1.0          # LiDAR must stay still this long after STOP
STOP_CONFIRM_TOL_MM = 6       # max-min allowed during that time

# ---- Robot Pi demo API -------------------------------------------------------
ROBOT_PI_IP = "192.168.0.60"
ROBOT_PI_API_PORT = 5002
API_TIMEOUT_S = 120.0         # must exceed the whole arm sequence
API_CONNECT_TIMEOUT_S = 3.0

# ---- Voice (optional) --------------------------------------------------------
VOICE_ENABLED = True
VOICE_CMD = ["espeak-ng"]     # text is appended; silently skipped if missing

# ---- Robot Pi arm sequence (robot_pi_api.py; wraps testik.py /move /grip /home) --
TESTIK_URL = "http://127.0.0.1:5000"   # existing testik.py Flask server (must be running)
ARM_SPEED_DEG_S = 70.0                 # chosen arm pace; MUST match ARM_SPEED_DEG_S in ../testik.py (that one is what actually applies)
ARM_STEP_TIMEOUT_S = 60.0              # /move and /home block until the arm has arrived
# PLACEHOLDERS - NOT calibrated. The real arm is refused until ARM_CALIBRATED = True.
ARM_CALIBRATED = False
ARM_REMOTE_Z_M = 0.02          # PLACEHOLDER: height above the floor where the gripper closes on the remote
ARM_GRIP_FORCE = "firm"        # was "soft" (65 deg, too weak to close fully); 90 deg
ARM_GRIP_SETTLE_S = 3.0        # time for the gripper to close (raised from 1.5; grip was loosening on lift)
ARM_LIFT_HEIGHT_M = 0.05       # PLACEHOLDER: lift above ARM_REMOTE_Z_M before going home
ARM_REACH_SHORT_M = 0.02    # arm tip stops this far BEFORE the sensor-measured object distance (2 cm)
