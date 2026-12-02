import sys

from adafruit_servokit import ServoKit
kit = ServoKit(channels=16)

channel_map = {
    1: 0,
    2: 2,
    3: 5,
    4: 7,
    5: 8,
    6: 10,
}


def set_servo_angle(servo_num: int, angle_value: str) -> None:
    """지정한 서보를 원하는 각도로 이동한다."""

    if servo_num not in channel_map:
        raise ValueError("servo number must be 1~6")

    angle = float(angle_value)

    
    if angle < 0:
        angle = 0
    elif angle > 180:
        angle = 180

    channel = channel_map[servo_num]

    kit.servo[channel].angle = angle

    print(
        f"servo {servo_num}, "
        f"channel {channel} -> {angle:g} degrees"
    )


def main() -> None:
    args = sys.argv[1:]

    try:
        if len(args) == 2:
            servo_num = int(args[0])
            set_servo_angle(servo_num, args[1])

        elif len(args) == 5:
            for servo_num, angle_value in enumerate(args, start=1):
                set_servo_angle(servo_num, angle_value)

        elif len(args) == 6:
            for servo_num, angle_value in enumerate(args, start=1):
                set_servo_angle(servo_num, angle_value)

        else:
            print(
                "usage 1: servo_test.py "
                "<servo 1-6> <angle 0-180>"
            )
            print(
                "usage 2: servo_test.py "
                "<angle1> <angle2> <angle3> <angle4> <angle5>"
            )
            print(
                "usage 3: servo_test.py "
                "<angle1> <angle2> <angle3> "
                "<angle4> <angle5> <angle6>"
            )
            sys.exit(1)

    except ValueError as error:
        print(f"error: {error}")
        sys.exit(1)

    except Exception as error:
        print(f"servo control error: {error}")
        sys.exit(1)


if __name__ == "__main__":
    main()
