"""HTTP client for the Robot Pi demo API (robot_pi_api.py)."""
import requests
import config

_base = "http://%s:%d" % (config.ROBOT_PI_IP, config.ROBOT_PI_API_PORT)
_sent = False           # one pickup request per program run


class RobotError(Exception):
    pass


def check_connection():
    """GET /demo/status. Must answer and be idle."""
    try:
        r = requests.get(_base + "/demo/status", timeout=config.API_CONNECT_TIMEOUT_S)
        r.raise_for_status()
        state = r.json().get("state")
    except (requests.RequestException, ValueError) as e:
        raise RobotError("Robot Pi API unreachable: %s" % e)
    if state != "idle":
        raise RobotError("Robot Pi API is not idle (state=%s); POST /demo/reset first" % state)


def pick_remote(distance_mm, sensor_distance_mm=None, dry_run=False):
    """Blocks until the arm sequence has FINISHED. Returns the response dict only if
    the Robot Pi reported status == 'completed'; otherwise raises RobotError."""
    global _sent
    if _sent:
        raise RobotError("duplicate pickup request refused")
    _sent = True      # set before sending: even a failed/timed-out request is never repeated
    body = {"action": "PICK_REMOTE", "distance_mm": int(round(distance_mm))}
    if sensor_distance_mm is not None:
        body["sensor_distance_mm"] = int(round(sensor_distance_mm))
    if dry_run:
        body["dry_run"] = True
    try:
        r = requests.post(_base + "/demo/pick_remote", json=body, timeout=(
            config.API_CONNECT_TIMEOUT_S, config.API_TIMEOUT_S))
    except requests.Timeout:
        raise RobotError("no completion reply within %.0f s - arm state UNKNOWN; "
                         "check GET /demo/status. Vehicle stays stopped." % config.API_TIMEOUT_S)
    except requests.RequestException as e:
        raise RobotError("network failure: %s. Vehicle stays stopped." % e)
    try:
        data = r.json()
    except ValueError:
        data = {}
    if r.status_code != 200 or data.get("status") != "completed":
        raise RobotError("Robot Pi did not complete the pickup: HTTP %d %s" % (r.status_code, data))
    return data


def stop_arm():
    """Ask the Robot Pi to abort after its current step. Best effort."""
    try:
        requests.post(_base + "/demo/stop", timeout=config.API_CONNECT_TIMEOUT_S)
    except requests.RequestException:
        pass
