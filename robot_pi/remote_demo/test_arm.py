"""Arm execution/speed test through the running testik.py (port 5000). MOVES THE ARM - needs --go.
  python test_arm.py --go                       home -> reach -> lift -> home, prints time per step
  python test_arm.py --go --x 0.25 --z 0.10     choose the test point (metres, arm frame)
  python test_arm.py --go --repeat 3            repeat the cycle and report average time
  python test_arm.py --dry-run                  print what would be sent
Run on the Robot Pi (default URL = config.TESTIK_URL). Keep the area around the arm clear.
Compare total times before/after changing ARM_SPEED_DEG_S in testik.py (restart testik.py to apply).
Current chosen pace: config.ARM_SPEED_DEG_S = 70 deg/s."""
import argparse
import sys
import time

import requests

import config

p = argparse.ArgumentParser()
p.add_argument("--go", action="store_true")
p.add_argument("--dry-run", action="store_true")
p.add_argument("--url", default=config.TESTIK_URL)
p.add_argument("--x", type=float, default=0.25, help="reach x in m (forward)")
p.add_argument("--y", type=float, default=0.0)
p.add_argument("--z", type=float, default=0.10, help="reach z in m (height)")
p.add_argument("--lift", type=float, default=0.05, help="extra height for the lift step, m")
p.add_argument("--repeat", type=int, default=1)
a = p.parse_args()
if not (a.go or a.dry_run):
    raise SystemExit("refusing to move without --go (clear space around the arm!)")

STEPS = [("home", "/home", {}),
         ("reach", "/move", {"x": a.x, "y": a.y, "z": a.z}),
         ("lift", "/move", {"x": a.x, "y": a.y, "z": a.z + a.lift}),
         ("home", "/home", {})]


def run_step(name, path, body):
    print("  %-6s POST %s %s" % (name, path, body), end="", flush=True)
    if a.dry_run:
        print("  (dry-run)")
        return 0.0
    t0 = time.time()
    try:
        r = requests.post(a.url + path, json=body, timeout=config.ARM_STEP_TIMEOUT_S)
    except requests.RequestException as e:
        raise SystemExit("\ntestik.py unreachable at %s: %s" % (a.url, e))
    dt = time.time() - t0
    print("  -> HTTP %d in %.2f s" % (r.status_code, dt))
    if r.status_code != 200:
        raise SystemExit("step '%s' failed: %s" % (name, r.text[:200]))
    return dt


totals = []
try:
    for i in range(a.repeat):
        print("cycle %d/%d" % (i + 1, a.repeat))
        totals.append(sum(run_step(*s) for s in STEPS))
        print("  cycle total: %.2f s" % totals[-1])
except KeyboardInterrupt:
    print("\ninterrupted - arm may be mid-move; sending /home is NOT done automatically", file=sys.stderr)
    raise SystemExit(1)
if totals and not a.dry_run:
    print("average cycle time over %d run(s): %.2f s" % (len(totals), sum(totals) / len(totals)))
