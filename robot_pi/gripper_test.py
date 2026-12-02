import time

from joint_controller import set_joint_angle


GRIPPER_JOINT = 5


def move_gripper(angle):
    print(f"[GRIPPER] Servo angle: {angle}")
    set_joint_angle(GRIPPER_JOINT, angle)
    time.sleep(1)


def main():

    print("=== Gripper Force Calibration ===")

    test_angles = [60, 70, 80, 90, 100, 110, 120]

    for angle in test_angles:

        move_gripper(angle)

        print()
        print(f"Servo Angle: {angle}")
        force = input("Input measured gripper force in N: ")

        print(f"RESULT: {angle} deg -> {force} N")
        print("-" * 30)

    print("Calibration finished.")


if __name__ == "__main__":
    main()
