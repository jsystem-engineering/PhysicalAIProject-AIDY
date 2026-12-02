import sys
import json
from adafruit_servokit import ServoKit

kit = ServoKit(channels=16)

if len(sys.argv) < 2:
    print("No JSON received")
    sys.exit(1)

try:
    data = json.loads(sys.argv[1])
except json.JSONDecodeError:
    print("Invalid JSON")
    sys.exit(1)

print("=== Received Data ===")
print(data)
joints = data.get("joints")

if joints is None:
    print("No joints data")
    sys.exit(1)

for i in range(1, 7):

    angle = joints.get(str(i))

    if angle is None:
        print(f"No data for joint {i}")
        continue

    print(f"Servo {i} -> {angle}")

    kit.servo[i-1].angle = angle


