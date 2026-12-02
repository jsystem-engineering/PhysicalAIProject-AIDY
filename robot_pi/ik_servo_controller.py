import json
import subprocess
import sys
import time
from pathlib import Path

from kinematics import RobotArmKinematics


SERVO_PYTHON = "/home/pi/servoenv/bin/python"

BASE_DIR = Path("/home/pi/robotarm")
MOVE_SCRIPT = BASE_DIR / "servo" / "move_all_servos.py"
STATE_FILE = BASE_DIR / "current_joints.json"
GRIPPER_SCRIPT = BASE_DIR / "gripper_servo.py"

# 반드시 실제 로봇팔의 안전 범위로 수정
SERVO_LIMITS = [
    (10, 170),   # 1번 관절
    (20, 160),   # 2번 관절
    (20, 160),   # 3번 관절
    (10, 170),   # 4번 관절
    (10, 170),   # 5번 관절
]

DEFAULT_JOINTS = [90, 90, 90, 90, 90]


def load_current_joints() -> list[float]:
    """마지막으로 저장한 현재 서보 각도를 불러옵니다."""
    if not STATE_FILE.exists():
        return DEFAULT_JOINTS.copy()

    try:
        data = json.loads(STATE_FILE.read_text(encoding="utf-8"))
        joints = data.get("joints")

        if not isinstance(joints, list) or len(joints) != 5:
            return DEFAULT_JOINTS.copy()

        return [float(angle) for angle in joints]

    except (OSError, ValueError, TypeError, json.JSONDecodeError):
        return DEFAULT_JOINTS.copy()


def save_current_joints(joints: list[float]) -> None:
    STATE_FILE.write_text(
        json.dumps(
            {"joints": joints},
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )


def validate_servo_angles(angles: list[float]) -> list[int]:
    """각도가 안전 범위를 벗어나는지 검사합니다."""
    if len(angles) != 5:
        raise ValueError(
            f"서보 각도는 5개여야 합니다. 현재 값: {len(angles)}개"
        )

    checked_angles = []

    for index, angle in enumerate(angles):
        minimum, maximum = SERVO_LIMITS[index]
        angle = float(angle)

        if not minimum <= angle <= maximum:
            raise ValueError(
                f"{index + 1}번 관절 {angle:.2f}도가 "
                f"안전 범위 {minimum}~{maximum}도를 벗어났습니다."
            )

        checked_angles.append(round(angle))

    return checked_angles

def open_gripper() -> None:
    """물체로 이동하기 전에 그리퍼를 0도로 엽니다."""
    result = subprocess.run(
        [SERVO_PYTHON, str(GRIPPER_SCRIPT), "approach"],
        check=False,
        capture_output=True,
        text=True,
        timeout=10,
    )

    if result.returncode != 0:
        raise RuntimeError(
            "그리퍼 열기 실패: "
            + (result.stderr.strip() or result.stdout.strip())
        )

    time.sleep(0.5)  # 그리퍼가 완전히 열릴 때까지 대기


def move_smoothly(
    current_angles: list[float],
    target_angles: list[int],
) -> None:
    """한 프로세스에서 관절 5개를 함께 부드럽게 이동합니다."""

    command = [
        SERVO_PYTHON,
        str(MOVE_SCRIPT),
        *[str(angle) for angle in current_angles],
        *[str(angle) for angle in target_angles],
    ]

    result = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
        timeout=30,
    )

    if result.returncode != 0:
        raise RuntimeError(
            "다중 서보 제어 실패: "
            + (result.stderr.strip() or result.stdout.strip())
        )
    


def main() -> None:
    execute_motor = "--execute" in sys.argv
    arguments = [
        argument
        for argument in sys.argv[1:]
        if argument != "--execute"
    ]

    if len(arguments) != 3:
        raise ValueError(
            "사용법: python ik_servo_controller.py "
            "x_mm y_mm z_mm [--execute]"
        )

    target_xyz = [float(value) for value in arguments]

    current_joints = load_current_joints()

    robot = RobotArmKinematics()

    ik_result = robot.inverse_kinematics(
        target_xyz_mm=target_xyz,
        current_servo_angles_deg=current_joints,
        maximum_error_mm=1.0,
    )

    response = {
        "ok": bool(ik_result.success),
        "target_xyz_mm": target_xyz,
        "current_servo_angles_deg": current_joints,
        "servo_angles_deg": ik_result.servo_angles_deg,
        "calculated_xyz_mm": ik_result.calculated_xyz_mm,
        "error_mm": ik_result.error_mm,
        "message": ik_result.message,
        "motor_executed": False,
    }

    if not ik_result.success:
        print(json.dumps(response, ensure_ascii=False))
        sys.exit(2)

    target_servo_angles = validate_servo_angles(
        ik_result.servo_angles_deg
    )

    response["servo_angles_deg"] = target_servo_angles

    if execute_motor:
        open_gripper()
        move_smoothly(
            current_angles=current_joints,
            target_angles=target_servo_angles,
        )

        save_current_joints(target_servo_angles)
        response["motor_executed"] = True

    print(json.dumps(response, ensure_ascii=False))


if __name__ == "__main__":
    try:
        main()

    except Exception as error:
        print(
            json.dumps(
                {
                    "ok": False,
                    "error": str(error),
                },
                ensure_ascii=False,
            )
        )
        sys.exit(1)
