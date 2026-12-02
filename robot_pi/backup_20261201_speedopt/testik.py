import json
import threading
import time
import numpy as np
import requests # Added for Node-RED communication
from pathlib import Path
from flask import Flask, request, jsonify # Added to receive data from LLM Pi
from gripper_servo import set_gripper_force, set_gripper_angle, GRIPPER_ANGLES
from kinematics import RobotArmKinematics

app = Flask(__name__)
arm_lock = threading.Lock()   # one arm motion at a time

# Measured kinematics (see kinematics.py). Replaces the old URDF/ikpy chain.
kin = RobotArmKinematics()

NODERED_URL = "http://127.0.0.1:1880/testik"
CURRENT_JOINTS_FILE = Path("/home/pi/robotarm/current_joints.json")

# Joint pose used when a target is unreachable (same values as /home below).
HOME_JOINTS = {
    "joint1": 90,
    "joint2": 90,
    "joint3": 90,
    "joint4": 180,
    "joint5": 90
}

# Accept the IK result only if the solved tip is within this distance of the target.
ALLOWED_ERROR_MM = 10.0

# Forward offset (mm) added to the target x to compensate for the rangefinder
# not sitting on the joint1 axis. Positive = target is further than the sensor
# reports (arm reaches further). Tune on the robot.
SENSOR_TO_AXIS_X_MM = 50.0

# Sideways offset (mm) between the LiDAR/camera centre line and the joint1 axis,
# +y = left. The car arrives centred, so this should be a small CONSTANT measured
# once (put the object on the LiDAR centre line, see how far the gripper misses).
# Never tune it per run.
SENSOR_TO_AXIS_Y_MM = 0.0

# Axes of /move (same as find_car.py): x forward, y lateral (left positive),
# z height above the floor, all in metres.

# Arm speed used to estimate when a move has finished (Node-RED replies as soon
# as it has queued the angles). Measure: deg/s of the slowest joint in
# servo/move_all_servos.py. /move and /home block this long before replying.
# Node-RED runs servo/servo_test.py, which jumps straight to the target (no ramp),
# so the speed limit is enforced here by sending interpolated waypoints.
ARM_SPEED_DEG_S = 70.0   # was 45 (30, 15, 10 earlier; 20 = original). Check with remote_demo/test_arm.py
ARM_STEP_S = 0.3         # time between waypoints (>= Node-RED/python spawn time)
ARM_SETTLE_MARGIN_S = 0.3

# Vertical calibration offset (mm) added to the target z. Negative = reach lower.
TARGET_Z_OFFSET_MM = -20.0

# True while the gripper is holding an object (set by /grip). While holding,
# /move must not re-open the gripper or the object drops.
gripper_holding = False

# Gripper angle at the home position (deg).
HOME_GRIPPER_ANGLE = 75


def set_home_gripper():
    """Set the gripper to its home angle. Next /move re-opens it for approach."""
    global gripper_holding
    try:
        set_gripper_angle(HOME_GRIPPER_ANGLE)
        gripper_holding = False
        print(f"[GRIPPER] home angle {HOME_GRIPPER_ANGLE}")
    except Exception as e:
        print(f"[GRIPPER ERROR] could not set home angle: {e}")


# Diagnostic mode: True means no commands are sent to the real robot arm
DIAGNOSTIC_ONLY = False


def load_current_joints():
    """Actual joint angles (servo deg, joint1..joint5). Falls back to 90 if unavailable."""
    try:
        values = json.loads(CURRENT_JOINTS_FILE.read_text())["joints"]
        if len(values) == 5:
            return [float(v) for v in values]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    print("[WARN] current_joints.json unreadable; assuming all joints at 90 deg")
    return [90.0] * 5


def save_current_joints(joints):
    try:
        CURRENT_JOINTS_FILE.write_text(json.dumps({"joints": [float(j) for j in joints]}))
    except OSError as e:
        print(f"[WARN] could not save current_joints.json: {e}")


def wait_for_arm(from_joints, to_joints):
    """Ramped sending already took the travel time; just let the arm settle."""
    time.sleep(ARM_SETTLE_MARGIN_S)
    return round(ARM_SETTLE_MARGIN_S, 2)


def _post_nodered(angle_data):
    try:
        response = requests.post(NODERED_URL, json=angle_data, timeout=5)
        return response.status_code == 200, response.status_code, response.text
    except requests.exceptions.Timeout:
        return False, None, "Node-RED timeout"
    except requests.RequestException as e:
        return False, None, str(e)


def send_to_nodered(angle_data, from_joints=None):
    """Move to angle_data slowly (ARM_SPEED_DEG_S) via waypoints.
    Returns (ok, status_code_or_None, message)."""
    if from_joints is None:
        return _post_nodered(angle_data)
    target = [float(angle_data[f"joint{i + 1}"]) for i in range(5)]
    delta = max(abs(a - b) for a, b in zip(from_joints, target))
    steps = max(1, int(delta / (ARM_SPEED_DEG_S * ARM_STEP_S) + 0.999))
    result = (True, 200, "")
    for k in range(1, steps + 1):
        r = k / steps
        wp = {f"joint{i + 1}": round(from_joints[i] + (target[i] - from_joints[i]) * r, 2)
              for i in range(5)}
        t0 = time.time()
        result = _post_nodered(wp)
        if not result[0]:
            return result
        if k < steps:
            time.sleep(max(0.0, ARM_STEP_S - (time.time() - t0)))
    return result


@app.route('/grip', methods=['POST'])
def grip():
    global gripper_holding
    data = request.get_json(silent=True) or {}
    force = data.get('force')

    if force is None:
        return jsonify({
            "status": "error",
            "message": "Missing force"
        }), 400

    try:
        result = set_gripper_force(force)
        gripper_holding = result["angle"] > GRIPPER_ANGLES["approach"]
        print(f"[GRIPPER] {result} holding={gripper_holding}")
        return jsonify({"status": "success", **result}), 200

    except Exception as e:
        return jsonify({
            "status": "error",
            "message": str(e)
        }), 400


@app.route('/move', methods=['POST'])
def move_robot():
    with arm_lock:
        return _move_robot()


def _move_robot():
    # 1. Get target from LLM Pi (meters, origin at the floor, x forward)
    data = request.get_json(silent=True)

    print("\n[move debug] content-type: ", request.content_type)
    print("[move debug] received json: ", data)

    if not data or 'x' not in data or 'y' not in data or 'z' not in data:
        return jsonify({"error": "Missing x, y, or z coordinates."}), 400

    # Convert to the robot frame (mm, origin at chassis top)
    target_m = [float(data['x']), float(data['y']), float(data['z'])]
    target_mm = [
        target_m[0] * 1000.0 + SENSOR_TO_AXIS_X_MM,
        target_m[1] * 1000.0 + SENSOR_TO_AXIS_Y_MM,
        target_m[2] * 1000.0 - kin.chassis_top_above_floor_mm + TARGET_Z_OFFSET_MM,
    ]
    print(f"\n=======================================================")
    print(f"[INFO] Target (x, y, z) m: {target_m}  ->  robot frame mm: {[round(v, 1) for v in target_mm]}")

    # 2. Solve IK starting from the actual joint angles
    current_joints = load_current_joints()
    ik = kin.inverse_kinematics(
        target_mm,
        current_joints,
        maximum_error_mm=ALLOWED_ERROR_MM,
    )
    print(f"[DEBUG] IK success={ik.success} error={ik.error_mm} mm servo={ik.servo_angles_deg}")

    # 3. Reject unreachable targets; do not send the folded solution
    if not ik.success or ik.error_mm > ALLOWED_ERROR_MM:
        print(f"[ERROR] Target unreachable (tip error {ik.error_mm} mm). Returning home.")
        ok, code, msg = send_to_nodered(HOME_JOINTS, current_joints)
        if ok:
            set_home_gripper()
            home = [HOME_JOINTS[f"joint{i + 1}"] for i in range(5)]
            wait_for_arm(current_joints, home)
            save_current_joints(home)
        return jsonify({
            "status": "unreachable",
            "message": "Target out of reach; returned to home",
            "error_mm": ik.error_mm,
            "home_sent": ok,
        }), 400

    angle_data = {
        f"joint{i + 1}": round(float(angle), 2)
        for i, angle in enumerate(ik.servo_angles_deg)
    }

    print("[INFO] Angle data to send:", angle_data)
    print("[DEBUG] Expected tip (mm):", ik.calculated_xyz_mm)

    if DIAGNOSTIC_ONLY:
        print("\n[DIAGNOSTIC] Diagnostic mode is enabled.")
        print("[DIAGNOSTIC] No motor commands have been sent.")
        return jsonify({
            "status": "diagnostic",
            "message": "IK checked; no movement command sent",
            "joints": angle_data
        }), 200

    # 4. Open the gripper (approach angle) on moves toward an object, unless holding one.
    #    Gripping is done separately via /grip with a force preset.
    try:
        if gripper_holding:
            print("[GRIPPER] holding object - leaving gripper closed")
        else:
            print("[GRIPPER]", set_gripper_force("approach"))
    except Exception as e:
        print(f"[GRIPPER ERROR] could not open gripper: {e}")
        return jsonify({"status": "error", "message": f"Gripper open failed: {e}"}), 500

    # 5. Send data to Node-RED to move the robot
    ok, code, msg = send_to_nodered(angle_data, current_joints)
    if ok:
        print("Success! Signal sent to Node-RED. The robot should be moving.")
        target_joints = [angle_data[f"joint{i + 1}"] for i in range(5)]
        waited = wait_for_arm(current_joints, target_joints)
        save_current_joints(target_joints)
        return jsonify({"status": "success", "message": "Moved successfully",
                        "joints": angle_data, "waited_s": waited}), 200
    if code is None:
        print(f"Connection problem: {msg}\n(Make sure Node-RED is running and the HTTP In node is set up correctly)")
        return jsonify({"status": "error", "message": msg}), 500
    print(f"Failed to send (Status Code: {code})")
    return jsonify({"status": "error", "message": "Node-RED transmission failed"}), 500


@app.route('/home', methods=['POST'])
def home_robot():
    with arm_lock:
        return _home_robot()


def _home_robot():
    angle_data = HOME_JOINTS
    previous = load_current_joints()

    try:
        ok, code, text = send_to_nodered(angle_data, previous)

        if ok:
            #set_home_gripper()
            print("[HOME] Home command sent:", angle_data)
            home = [angle_data[f"joint{i + 1}"] for i in range(5)]
            waited = wait_for_arm(previous, home)
            save_current_joints(home)
            return jsonify({
                "status": "success",
                "message": "Home reached",
                "joints": angle_data,
                "waited_s": waited
            }), 200

        print("[HOME ERROR] Node-RED:", code, text)
        return jsonify({
            "status": "error",
            "message": "Node-RED transmission failed",
            "details": text
        }), 502

    except requests.RequestException as e:
        print("[HOME ERROR]", e)
        return jsonify({
            "status": "error",
            "message": str(e)
        }), 502


if __name__ == '__main__':
    # Keep the script running on port 5000 to listen for LLM Pi's requests
    print("[INFO] Robot Pi server is running on port 5000.")
    print("Waiting for LLM Pi data...")
    app.run(host='0.0.0.0', port=5000)
