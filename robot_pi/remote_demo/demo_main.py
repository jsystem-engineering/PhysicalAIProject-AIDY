#!/usr/bin/env python3
"""Find a remote control, stop 40 cm (front edge) in front of it, ask the Robot Pi to pick it up.
  python demo_main.py --dry-run              # nothing real: simulated camera/LiDAR/car/API
  python demo_main.py --dry-run --robot-api  # simulated LLM-Pi hardware, real call to the Robot Pi API (dry_run=true, arm does not move)
  python demo_main.py                        # REAL hardware
"""
import argparse
import itertools
import signal
import subprocess
import sys
import time

import config
import lidar_distance as lidar
import remote_detector as detector
import robot_client
import vehicle_controller as car

state = "IDLE"
args = None
search_deadline = None
final_front_mm = None


def say(text):
    print("[say]", text)
    if config.VOICE_ENABLED and not args.dry_run:
        try:
            subprocess.run(config.VOICE_CMD + [text], timeout=8, capture_output=True)
        except Exception:
            pass   # voice is optional


def fail(msg):
    raise RuntimeError(msg)


def on_signal(signum, _frame):
    car.emergency_stop()          # overrides everything, immediately
    raise KeyboardInterrupt


# ---- states -----------------------------------------------------------------
def do_idle():
    if not args.dry_run and config.LIDAR_TO_FRONT_EDGE_MM is None:
        fail("LIDAR_TO_FRONT_EDGE_MM is not calibrated (run test_lidar.py --calibrate)")
    if args.dry_run and config.LIDAR_TO_FRONT_EDGE_MM is None:
        config.LIDAR_TO_FRONT_EDGE_MM = 60      # simulation only
    print("[init] camera + YOLO"); detector.init(args.dry_run)
    print("[init] LiDAR");         lidar.init(args.dry_run)
    print("[init] vehicle (motors stopped)"); car.init(args.dry_run)
    if not args.dry_run or args.robot_api:
        print("[init] Robot Pi"); robot_client.check_connection()
    return "SEARCHING"


def do_searching():
    global search_deadline
    if search_deadline is None:
        search_deadline = time.monotonic() + config.SEARCH_TIMEOUT_S
    n = config.SEARCH_SWEEP_PULSES
    plan = itertools.cycle(["left"] * n + ["right"] * 2 * n + ["left"] * n)
    hits = 0
    while time.monotonic() < search_deadline:
        det = detector.detect()
        if det:
            hits += 1
            if hits >= config.DETECT_STABLE_FRAMES:
                print("[search] remote control detected (conf %.2f)" % det["conf"])
                return "ALIGNING"
            continue
        hits = 0
        car.rotate_pulse(next(plan), config.SEARCH_PULSE_S)
        time.sleep(config.SEARCH_SETTLE_S if not args.dry_run else 0)
    fail("search timeout (%.0f s): remote control not found" % config.SEARCH_TIMEOUT_S)


def do_aligning():
    stable = lost = attempts = 0
    while True:
        det = detector.detect()
        if det is None:
            stable = 0
            lost += 1
            if lost >= config.ALIGN_LOST_FRAMES:
                print("[align] target lost, searching again")
                return "SEARCHING"
            continue
        lost = 0
        err = det["err_px"]
        if abs(err) <= config.ALIGN_TOLERANCE_PX:
            stable += 1
            if stable >= config.ALIGN_STABLE_FRAMES:
                print("[align] aligned (err %+d px)" % err)
                return "APPROACHING"
            continue
        stable = 0
        attempts += 1
        if attempts > config.ALIGN_MAX_ATTEMPTS:
            fail("could not align within %d corrections" % config.ALIGN_MAX_ATTEMPTS)
        car.rotate_pulse("right" if err > 0 else "left", config.ALIGN_PULSE_S)


def do_approaching():
    say("Oh! I found the remote control!")
    lost = 0
    for _ in range(config.APPROACH_MAX_PULSES):
        d = lidar.read_front_mm()
        if d is None:
            fail("invalid LiDAR reading during approach")
        remaining = d - config.LIDAR_TARGET_MM
        if remaining <= config.STOP_TOLERANCE_MM:
            print("[approach] reached: front distance %.0f mm" % d)
            return "VEHICLE_STOPPED"
        det = detector.detect()
        if det is None:
            lost += 1
            if lost >= config.APPROACH_LOST_FRAMES:
                fail("target lost during approach")
            continue
        lost = 0
        if abs(det["err_px"]) > 2 * config.ALIGN_TOLERANCE_PX:      # drifted: re-centre first
            car.rotate_pulse("right" if det["err_px"] > 0 else "left", config.ALIGN_PULSE_S)
            continue
        pulse = config.PULSE_FRACTION * remaining / config.FORWARD_SPEED_MM_S
        if remaining <= config.SLOW_ZONE_MM:
            pulse = min(pulse, config.APPROACH_SLOW_PULSE_S)
        pulse = max(config.MIN_FORWARD_PULSE_S, min(pulse, config.MAX_FORWARD_PULSE_S))
        print("[approach] front %.0f mm, remaining %.0f mm, pulse %.2f s" % (d, remaining, pulse))
        car.forward_pulse(pulse)
    fail("approach did not finish within %d pulses" % config.APPROACH_MAX_PULSES)


def do_vehicle_stopped():
    global final_front_mm
    car.send_stop()
    final_front_mm = car.confirm_stopped(lidar.read_front_mm)
    car.disable()       # no autonomous driving command is accepted from here on
    print("[stop] vehicle confirmed stationary, front distance %.0f mm; driving disabled" % final_front_mm)
    err = final_front_mm - config.LIDAR_TARGET_MM
    if err < -config.OVERSHOOT_LIMIT_MM:
        fail("overshoot: stopped %.0f mm inside the target" % -err)
    if err > config.STOP_TOLERANCE_MM + config.STOP_CONFIRM_TOL_MM:
        fail("stopped %.0f mm short of the target distance" % err)
    return "WAITING_FOR_ARM"


def do_waiting_for_arm():
    # Only reachable after confirm_stopped() + disable(); the vehicle stays stationary.
    if args.dry_run and not args.robot_api:
        print("[arm] (simulated) POST PICK_REMOTE distance_mm=%d" % round(final_front_mm))
    else:
        print("[arm] POST PICK_REMOTE distance_mm=%d - waiting for completion..." % round(final_front_mm))
        robot_client.pick_remote(final_front_mm, final_front_mm + config.LIDAR_TO_FRONT_EDGE_MM,
                                 dry_run=args.dry_run)
    return "COMPLETED"


HANDLERS = {"IDLE": do_idle, "SEARCHING": do_searching, "ALIGNING": do_aligning,
            "APPROACHING": do_approaching, "VEHICLE_STOPPED": do_vehicle_stopped,
            "WAITING_FOR_ARM": do_waiting_for_arm}


def main():
    global state, args
    p = argparse.ArgumentParser()
    p.add_argument("--dry-run", action="store_true", help="simulate camera, LiDAR, car and API")
    p.add_argument("--robot-api", action="store_true",
                   help="with --dry-run: really call the Robot Pi API, with dry_run=true")
    args = p.parse_args()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    code = 0
    try:
        while state not in ("COMPLETED", "ERROR"):
            print("== STATE:", state)
            state = HANDLERS[state]()
        print("== STATE:", state)
        print("REMOTE PICKUP COMPLETED")
    except KeyboardInterrupt:
        print("\n[abort] emergency stop")
        if state == "WAITING_FOR_ARM":
            robot_client.stop_arm()
        state, code = "ERROR", 130
    except Exception as e:
        car.emergency_stop()
        print("== STATE: ERROR\n[error] %s\n[error] vehicle stopped" % e)
        state, code = "ERROR", 1
    finally:
        car.close()
        lidar.close()
        detector.close()
    sys.exit(code)


if __name__ == "__main__":
    main()
