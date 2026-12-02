import json
import math
import subprocess
import sys
from pathlib import Path

BASE_DIR = Path("/home/pi/robotarm")

STATE_FILE = BASE_DIR / "current_joints.json"
MOVE_SCRIPT = BASE_DIR / "servo" / "move_all_servos.py"

SERVO_PYTHON = "/home/pi/servoenv/bin/python"
GRIPPER_SCRIPT = BASE_DIR / "servo" / "gripper_servo.py"


def print_json(data):
    print(json.dumps(data, ensure_ascii=False))


def load_current_joints():
    if not STATE_FILE.exists():
        return [90.0, 105.0, 55.0, 75.0, 90.0]

    with STATE_FILE.open("r", encoding="utf-8") as file:
        data = json.load(file)

    joints = data.get("joints")

    if not isinstance(joints, list) or len(joints) != 5:
        raise ValueError("current_joints.json 형식이 올바르지 않습니다.")

    return [float(value) for value in joints]


def save_current_joints(joints):
    temporary_file = STATE_FILE.with_suffix(".tmp")

    data = {
        "joints": [
            round(float(value), 3)
            for value in joints
        ]
    }

    with temporary_file.open("w", encoding="utf-8") as file:
        json.dump(data, file, ensure_ascii=False, indent=2)

    temporary_file.replace(STATE_FILE)


def execute_gripper(command):
    result = subprocess.run(
        [
            SERVO_PYTHON,
            GRIPPER_SCRIPT,
            command
        ],
        capture_output=True,
        text=True,
        timeout=10
    )

    if result.returncode != 0:
        raise RuntimeError(
            result.stderr.strip()
            or "Gripper control failed"
        )

    return result.stdout.strip()

def validate_angles(values):
    angles = []

    for index, value in enumerate(values, start=1):
        try:
            angle = float(value)
        except ValueError:
            raise ValueError(f"{index}번 관절값이 숫자가 아닙니다.")

        if not math.isfinite(angle):
            raise ValueError(f"{index}번 관절값이 올바르지 않습니다.")

        if angle < 0 or angle > 180:
            raise ValueError(f"{index}번 관절각은 0~180도여야 합니다.")

        angles.append(angle)

    return angles


def main():
    arguments = sys.argv[1:]

    if len(arguments) not in (5, 6):
        print_json({
            "ok": False,
            "error": "관절각 5개 또는 6개를 입력해야 합니다."
        })
        sys.exit(1)

    try:
        requested = validate_angles(arguments)
        current = load_current_joints()

        # 현재 관절값을 복사해서 목표값 생성
        target = current.copy()

        # 정상 작동하는 관절만 반영
        target[0] = requested[0]  # 1번
        target[1] = requested[1]  # 2번
        target[2] = requested[2]  # 3번
        target[3] = requested[3]  # 4번
        target[4] = requested[4]  # 5번

        command = [
            SERVO_PYTHON,
            str(MOVE_SCRIPT),
            *[str(value) for value in current],
            *[str(value) for value in target]
        ]

        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            timeout=30
        )

        if result.returncode != 0:
            raise RuntimeError(
                result.stderr.strip()
                or result.stdout.strip()
                or "서보 이동 코드 실행 실패"
            )

        save_current_joints(target)

        response = {
            "ok": True,
            "requested_joints": requested,
            "applied_joints": target,
            "disabled_joints": [6],
            "message": "1, 2, 3, 4, 5번 관절 명령 적용 완료"
        }

        if len(requested) == 6:
            response["received_gripper"] = requested[5]
            response["gripper_executed"] = False

        print_json(response)

    except Exception as error:
        print_json({
            "ok": False,
            "error": str(error)
        })
        sys.exit(1)
        
        
def control_gripper(force):
    command = [
        SERVO_PYTHON,
        str(GRIPPER_SCRIPT),
        force
    ]

    result = subprocess.run(
        command,
        capture_output=True,
        text=True,
        timeout=10
    )

    if result.returncode != 0:
        raise RuntimeError(
            result.stderr.strip()
            or result.stdout.strip()
            or "Gripper Control Failed"
        )

    return result.stdout.strip()


if __name__ == "__main__":
    main()
