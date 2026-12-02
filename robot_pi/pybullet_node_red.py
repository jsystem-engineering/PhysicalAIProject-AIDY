import math
import time

import pybullet as p
import pybullet_data
import requests


# =========================================================
# Node-RED 설정
# =========================================================

# PyBullet과 Node-RED가 같은 라즈베리파이에서 실행됨
NODE_RED_URL = "http://127.0.0.1:1880/joints"

# 처음에는 False로 실행해서 PyBullet 화면만 확인
# 확인이 끝난 후 True로 변경
SEND_TO_NODE_RED = False

# 관절값 전송 최소 간격
SEND_INTERVAL = 0.2

# 서보모터 UI 각도 범위
SERVO_MIN = 0
SERVO_MAX = 180


# 실제 로봇에서 사용하던 기본 자세
HOME_ANGLES = {
    "1": 90,    # 베이스 회전
    "2": 65,    # 어깨
    "3": 120,   # 팔꿈치
    "4": 80,    # 손목 굽힘
    "5": 90,    # 손목 회전
    "6": 35,    # 집게
}


# Node-RED 관절 번호와 URDF 관절 이름 연결
JOINT_CONFIG = {
    "1": {
        "name": "joint1",
        "label": "1. 베이스 회전",
        "zero": 90,
        "direction": 1,
    },
    "2": {
        "name": "joint2",
        "label": "2. 어깨 관절",
        "zero": 90,
        "direction": 1,
    },
    "3": {
        "name": "joint3",
        "label": "3. 팔꿈치 관절",
        "zero": 90,
        "direction": 1,
    },
    "4": {
        "name": "joint4",
        "label": "4. 손목 굽힘",
        "zero": 90,
        "direction": 1,
    },
    "5": {
        "name": "joint5",
        "label": "5. 손목 회전",
        "zero": 90,
        "direction": 1,
    },
    "6": {
        "name": "joint6",
        "label": "6. 집게",
        "invert": False,
    },
}


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def servo_to_urdf(angle_deg, zero_deg, direction):
    """
    서보 각도를 PyBullet 라디안 값으로 변환한다.

    예:
    서보 90도 -> URDF 0 rad
    """

    return direction * math.radians(angle_deg - zero_deg)


def gripper_to_urdf(angle_deg, lower, upper, invert=False):
    """
    서보 각도 10~180도를 집게 URDF 범위로 변환한다.
    현재 URDF joint6 범위는 0~0.5 rad이다.
    """

    ratio = (
        (angle_deg - SERVO_MIN)
        / (SERVO_MAX - SERVO_MIN)
    )

    ratio = clamp(ratio, 0.0, 1.0)

    if invert:
        ratio = 1.0 - ratio

    return lower + ratio * (upper - lower)


def send_to_node_red(session, joints):
    """
    현재 관절값 전체를 Node-RED /joints로 전송한다.
    """

    try:
        response = session.post(
            NODE_RED_URL,
            json={"joints": joints},
            timeout=1.5,
        )

        response.raise_for_status()

        print("Node-RED 전송 성공:", joints)
        print("Node-RED 응답:", response.text[:150])

        return True

    except requests.RequestException as error:
        print("Node-RED 전송 실패:", error)
        return False


# =========================================================
# PyBullet 실행
# =========================================================

physics_client = p.connect(p.GUI)

if physics_client < 0:
    raise RuntimeError(
        "PyBullet GUI를 열 수 없습니다. "
        "VNC 또는 라즈베리파이 화면의 터미널에서 실행하세요."
    )

p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)

p.loadURDF("plane.urdf")

robot_id = p.loadURDF(
    "/home/pi/robotarm/my_6dof_robot.urdf",
    basePosition=[0, 0, 0],
    useFixedBase=True,
)


# =========================================================
# URDF 관절 정보 확인
# =========================================================

joint_data = {}

for joint_index in range(p.getNumJoints(robot_id)):
    info = p.getJointInfo(robot_id, joint_index)

    joint_name = info[1].decode("utf-8")
    joint_type = info[2]
    lower_limit = float(info[8])
    upper_limit = float(info[9])

    if lower_limit >= upper_limit:
        lower_limit = -math.pi
        upper_limit = math.pi

    joint_data[joint_name] = {
        "index": joint_index,
        "type": joint_type,
        "lower": lower_limit,
        "upper": upper_limit,
    }

    print(
        f"관절 발견: index={joint_index}, "
        f"name={joint_name}, "
        f"limit={lower_limit:.3f}~{upper_limit:.3f}"
    )


# 필요한 관절이 URDF에 있는지 확인
for number, config in JOINT_CONFIG.items():
    joint_name = config["name"]

    if joint_name not in joint_data:
        raise RuntimeError(
            f"URDF에서 {joint_name} 관절을 찾을 수 없습니다."
        )


# =========================================================
# PyBullet 슬라이더 생성
# =========================================================

sliders = {}

for number, config in JOINT_CONFIG.items():
    sliders[number] = p.addUserDebugParameter(
        config["label"],
        SERVO_MIN,
        SERVO_MAX,
        HOME_ANGLES[number],
    )


# 오른쪽 집게 관절 확인
right_finger_name = "finger_right_joint"

if right_finger_name not in joint_data:
    print("경고: finger_right_joint를 찾을 수 없습니다.")


# HTTP 연결 재사용
session = requests.Session()

# 시작하자마자 실제 로봇으로 보내지 않도록 기본값 저장
last_sent_angles = dict(HOME_ANGLES)
last_send_time = 0.0


print()
print("PyBullet 로봇팔 UI 실행 완료")

if SEND_TO_NODE_RED:
    print("Node-RED 실제 로봇 제어: 활성화")
else:
    print("Node-RED 실제 로봇 제어: 비활성화")
    print("PyBullet 동작 확인 후 SEND_TO_NODE_RED = True로 변경하세요.")


# =========================================================
# 메인 반복
# =========================================================

try:
    while True:
        current_angles = {}

        for number, config in JOINT_CONFIG.items():
            joint_name = config["name"]
            data = joint_data[joint_name]

            # PyBullet 슬라이더에서 실제 서보 각도 읽기
            servo_angle = p.readUserDebugParameter(
                sliders[number]
            )

            servo_angle = int(round(servo_angle))
            servo_angle = int(
                clamp(
                    servo_angle,
                    SERVO_MIN,
                    SERVO_MAX,
                )
            )

            current_angles[number] = servo_angle

            # 집게 관절
            if joint_name == "joint6":
                target_position = gripper_to_urdf(
                    angle_deg=servo_angle,
                    lower=data["lower"],
                    upper=data["upper"],
                    invert=config.get("invert", False),
                )

            # 일반 관절
            else:
                target_position = servo_to_urdf(
                    angle_deg=servo_angle,
                    zero_deg=config["zero"],
                    direction=config["direction"],
                )

                target_position = clamp(
                    target_position,
                    data["lower"],
                    data["upper"],
                )

            # 왼쪽 관절 또는 일반 관절 제어
            p.setJointMotorControl2(
                bodyUniqueId=robot_id,
                jointIndex=data["index"],
                controlMode=p.POSITION_CONTROL,
                targetPosition=target_position,
                force=100,
            )

            # 집게 오른쪽 손가락 반대 방향 제어
            if (
                joint_name == "joint6"
                and right_finger_name in joint_data
            ):
                right_data = joint_data[right_finger_name]

                right_target = clamp(
                    -target_position,
                    right_data["lower"],
                    right_data["upper"],
                )

                p.setJointMotorControl2(
                    bodyUniqueId=robot_id,
                    jointIndex=right_data["index"],
                    controlMode=p.POSITION_CONTROL,
                    targetPosition=right_target,
                    force=100,
                )

        current_time = time.monotonic()

        # 실제 관절값이 바뀐 경우에만 Node-RED 전송
        if (
            SEND_TO_NODE_RED
            and current_angles != last_sent_angles
            and current_time - last_send_time >= SEND_INTERVAL
        ):
            if send_to_node_red(
                session,
                current_angles,
            ):
                last_sent_angles = dict(current_angles)

            last_send_time = current_time

        p.stepSimulation()
        time.sleep(1 / 240)

except KeyboardInterrupt:
    print("\n사용자가 프로그램을 종료했습니다.")

finally:
    session.close()
    p.disconnect()

    print("PyBullet 종료")
