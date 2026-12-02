#!/usr/bin/env python3
"""Robot Pi demo API (port config.ROBOT_PI_API_PORT). Thin wrapper over the existing
testik.py endpoints /move, /grip, /home - the arm controller itself is NOT reimplemented.
  POST /demo/pick_remote {"action":"PICK_REMOTE","distance_mm":400,"sensor_distance_mm":460,"dry_run":false}
       -> blocks until the whole sequence finished; 200 {"status":"completed"} only on real success
  GET  /demo/status      POST /demo/stop (abort before the next step)      POST /demo/reset
One pickup per reset: a second request (even after a failure) is refused with 409 until /demo/reset."""
import threading
import time

import requests
from flask import Flask, jsonify, request

import config

app = Flask(__name__)
_lock = threading.Lock()
_abort = threading.Event()
_st = {"state": "idle", "step": None, "message": None}   # idle|running|completed|failed|aborted


class StepError(Exception):
    pass


def _step(name, path, body, dry):
    if _abort.is_set():
        raise StepError("aborted before step '%s'" % name)
    _st["step"] = name
    print("[pick] step %-6s %s %s%s" % (name, path, body, "  (dry-run)" if dry else ""), flush=True)
    if dry:
        time.sleep(0.2)
        return
    try:
        r = requests.post(config.TESTIK_URL + path, json=body, timeout=config.ARM_STEP_TIMEOUT_S)
    except requests.RequestException as e:
        raise StepError("step '%s': testik.py unreachable/timeout: %s" % (name, e))
    if r.status_code != 200:
        raise StepError("step '%s' failed: HTTP %d %s" % (name, r.status_code, r.text[:200]))


def _sequence(x_m, dry):
    x_m = x_m - config.ARM_REACH_SHORT_M     # stop the arm tip short of the object
    z0 = config.ARM_REMOTE_Z_M
    _step("reach", "/move", {"x": x_m, "y": 0.0, "z": z0}, dry)          # also opens gripper (testik)
    _step("grip", "/grip", {"force": config.ARM_GRIP_FORCE}, dry)
    if not dry:
        time.sleep(config.ARM_GRIP_SETTLE_S)
    _step("lift", "/move", {"x": x_m, "y": 0.0, "z": z0 + config.ARM_LIFT_HEIGHT_M}, dry)  # stays closed
    _step("home", "/home", {}, dry)


@app.route("/demo/status")
def status():
    return jsonify(_st)


@app.route("/demo/stop", methods=["POST"])
def stop():
    # Cannot interrupt a /move already in progress inside testik.py; takes effect before the next step.
    _abort.set()
    return jsonify({"status": "stop_requested", **_st})


@app.route("/demo/reset", methods=["POST"])
def reset():
    with _lock:
        if _st["state"] == "running":
            return jsonify({"status": "error", "message": "pickup running"}), 409
        _abort.clear()
        _st.update(state="idle", step=None, message=None)
    return jsonify({"status": "reset"})


@app.route("/demo/pick_remote", methods=["POST"])
def pick_remote():
    data = request.get_json(silent=True) or {}
    dry = bool(data.get("dry_run"))
    if data.get("action") != "PICK_REMOTE":
        return jsonify({"status": "error", "message": "action must be PICK_REMOTE"}), 400
    try:
        dist = float(data["distance_mm"])
        sensor = float(data["sensor_distance_mm"]) if "sensor_distance_mm" in data else None
    except (KeyError, TypeError, ValueError):
        return jsonify({"status": "error", "message": "numeric distance_mm required"}), 400
    if sensor is None:      # fall back to adding the LiDAR mounting offset here
        if config.LIDAR_TO_FRONT_EDGE_MM is None:
            return jsonify({"status": "error", "message": "no sensor_distance_mm and offset not calibrated"}), 400
        sensor = dist + config.LIDAR_TO_FRONT_EDGE_MM
    if not 100 <= dist <= 1000:
        return jsonify({"status": "error", "message": "distance_mm out of sane range"}), 400
    if not dry and not config.ARM_CALIBRATED:
        return jsonify({"status": "error", "message": "arm values are placeholders: set ARM_CALIBRATED=True in config.py"}), 409
    if not _lock.acquire(blocking=False):
        return jsonify({"status": "error", "message": "pickup already running"}), 409
    try:
        if _st["state"] != "idle":
            return jsonify({"status": "error", "message": "pickup already done/failed (state=%s); POST /demo/reset" % _st["state"]}), 409
        _abort.clear()
        _st.update(state="running", step=None, message=None)
    finally:
        _lock.release()
    # 'running' blocks duplicates from here on; the sequence runs outside the lock so /stop works
    try:
        _sequence(sensor / 1000.0, dry)
    except StepError as e:
        _st.update(state="aborted" if _abort.is_set() else "failed", message=str(e))
        print("[pick] FAILED:", e, flush=True)
        return jsonify({"status": _st["state"], "message": str(e), "step": _st["step"]}), 500
    except Exception as e:
        _st.update(state="failed", message=repr(e))
        return jsonify({"status": "failed", "message": repr(e)}), 500
    _st.update(state="completed", step=None, message="dry run" if dry else "ok")
    return jsonify({"status": "completed", "dry_run": dry})


if __name__ == "__main__":
    print("Robot Pi demo API on port", config.ROBOT_PI_API_PORT, "(testik.py must be running on 5000)")
    app.run(host="0.0.0.0", port=config.ROBOT_PI_API_PORT, threaded=True)
