"""Move the arm to a fixed joint angle set, no searching. Hardware test only.

Usage:
  python3 arm_move_test.py                      # go to POSE_A (or POSE_B if already there)
  python3 arm_move_test.py 90 90 90 90 90       # go to given 5 angles (deg)
  python3 arm_move_test.py --dry-run 90 60 90 90 90
"""
import json
import subprocess
import sys
import time
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
MOVE_SCRIPT = BASE_DIR / "servo" / "move_all_servos.py"
CURRENT_JOINTS_FILE = BASE_DIR / "current_joints.json"

# Two clearly different poses (about 30 deg apart on joints 1-3). With no angles
# given, the arm goes to POSE_A, or to POSE_B if it is already near POSE_A, so
# every run produces visible movement.
POSE_A = [60.0, 120.0, 60.0, 90.0, 90.0]
POSE_B = [120.0, 60.0, 120.0, 90.0, 90.0]
ARM_SPEED_DEG_S = 20.0  # keep in sync with testik.py / move_all_servos.py


def load_current():
    try:
        v = json.loads(CURRENT_JOINTS_FILE.read_text())["joints"]
        if len(v) == 5:
            return [float(x) for x in v]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    print("[WARN] current_joints.json unreadable; assuming all joints at 90")
    return [90.0] * 5


def main():
    args = sys.argv[1:]
    dry = "--dry-run" in args
    args = [a for a in args if a != "--dry-run"]
    if args and len(args) != 5:
        sys.exit("Give exactly 5 angles, or none for the default target.")
    current = load_current()
    if args:
        target = [float(a) for a in args]
    else:
        near_a = max(abs(a - b) for a, b in zip(current, POSE_A)) < 10
        target = POSE_B if near_a else POSE_A
    if not all(0 <= a <= 180 for a in target):
        sys.exit("Angles must be within 0..180.")

    delta = max(abs(a - b) for a, b in zip(current, target))
    print(f"from {current}\n  to {target}\n  expected ~{delta / ARM_SPEED_DEG_S:.1f}s")
    if dry:
        print("dry run: nothing sent")
        return

    t0 = time.time()
    cmd = [sys.executable, str(MOVE_SCRIPT)] + [str(v) for v in current + target]
    result = subprocess.run(cmd, capture_output=True, text=True)
    print(result.stdout.strip() or result.stderr.strip())
    if result.returncode != 0:
        sys.exit(result.returncode)
    CURRENT_JOINTS_FILE.write_text(json.dumps({"joints": target}))
    print(f"done in {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
