from adafruit_servokit import ServoKit
import sys

GRIPPER_CHANNEL = 10

kit = ServoKit(channels=16)

GRIPPER_ANGLES = {      #0~120
    "open": 0,
    "approach": 0,
    "soft": 65,
    "medium": 75,
    "firm": 90
}

def set_gripper_angle(angle):
    kit.servo[GRIPPER_CHANNEL].angle = angle

def set_gripper_force(force):
    force = force.lower()

    if force not in GRIPPER_ANGLES:
        raise ValueError(f": {force}")

    angle = GRIPPER_ANGLES[force]
    set_gripper_angle(angle)

    return {
        "force": force,
        "angle": angle
    }
    
if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("How to use: python gripper_servo.py open|approach|soft|medium|firm")
        sys.exit(1)

    try:
        result = set_gripper_force(sys.argv[1])
        print(result)

    except Exception as error:
        print(f"ERROR: {error}")
        sys.exit(1)
