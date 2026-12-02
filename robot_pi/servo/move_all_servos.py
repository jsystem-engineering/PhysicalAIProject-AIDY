import json
import math
import sys
import time

from adafruit_servokit import ServoKit


CHANNELS = [0, 1, 2, 3, 4]

STEP_DEGREES = 1.0
DELAY_SECONDS = 0.10   # 1 deg per 0.10 s = 10 deg/s (was 0.05 = 20 deg/s)


if len(sys.argv) != 11:
    print(
        json.dumps(
            {
                "ok": False,
                "error": (
                    "사용법: move_all_servos.py "
                    "현재각도5개 목표각도5개"
                ),
            },
            ensure_ascii=False,
        )
    )
    sys.exit(1)


try:
    values = [float(value) for value in sys.argv[1:]]
except ValueError:
    print(
        json.dumps(
            {
                "ok": False,
                "error": "각도는 숫자여야 합니다.",
            },
            ensure_ascii=False,
        )
    )
    sys.exit(1)


current_angles = values[:5]
target_angles = values[5:]


for angle in current_angles + target_angles:
    if not 0 <= angle <= 180:
        print(
            json.dumps(
                {
                    "ok": False,
                    "error": f"허용되지 않는 각도: {angle}",
                },
                ensure_ascii=False,
            )
        )
        sys.exit(1)


kit = ServoKit(channels=16)

maximum_difference = max(
    abs(target - current)
    for current, target in zip(current_angles, target_angles)
)

steps = max(
    1,
    math.ceil(maximum_difference / STEP_DEGREES),
)


for step_index in range(1, steps + 1):
    ratio = step_index / steps

    intermediate_angles = [
        round(current + (target - current) * ratio)
        for current, target in zip(current_angles, target_angles)
    ]

    # 한 번 초기화한 ServoKit으로 다섯 관절을 함께 갱신
    for channel, angle in zip(CHANNELS, intermediate_angles):
        kit.servo[channel].angle = angle

    time.sleep(DELAY_SECONDS)


print(
    json.dumps(
        {
            "ok": True,
            "target_angles": target_angles,
            "steps": steps,
        },
        ensure_ascii=False,
    )
)
