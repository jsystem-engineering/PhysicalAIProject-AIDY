"""Drive the existing car_server.py (Robot Pi, TCP, newline commands).
Used commands: FORWARD <s>, ROTATE_LEFT <s>, ROTATE_RIGHT <s>, STOP.
car_server runs timed pulses itself (and has a 2 s watchdog / stop on disconnect)."""
import socket
import time
import config

_sock = None
_dry = False
_disabled = False        # set after the final stop: no motion command is accepted any more
_estop = False           # latched emergency stop
_sim_travel = 0.0
_sim_offset = 100.0


class VehicleError(Exception):
    pass


def sim_travel_mm():
    return _sim_travel


def sim_offset_px():
    return _sim_offset


def init(dry_run=False):
    global _sock, _dry
    _dry = dry_run
    if dry_run:
        return
    _sock = socket.create_connection((config.CAR_HOST, config.CAR_PORT),
                                     timeout=config.CAR_CONNECT_TIMEOUT_S)
    _sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    _sock.settimeout(config.CAR_CONNECT_TIMEOUT_S)
    send_stop()   # motors stopped initially


def _send(line):
    if _dry:
        print("  [dry car] >", line)
        return
    if _sock is None:
        raise VehicleError("car socket not connected")
    try:
        _sock.sendall((line + "\n").encode())
    except OSError as e:
        raise VehicleError("car connection lost: %s" % e)


def send_stop(times=3):
    """STOP is always allowed (it overrides everything, even when disabled/e-stopped)."""
    for _ in range(times):
        _send("STOP")
        time.sleep(0.02)


def emergency_stop():
    """Latch the e-stop and stop motors. Never raises."""
    global _estop
    _estop = True
    try:
        send_stop()
    except Exception as e:
        print("[estop] could not send STOP (%s); car_server stops on its own when idle/disconnected" % e)


def _motion(cmd, seconds):
    global _sim_travel, _sim_offset
    if _estop:
        raise VehicleError("emergency stop latched")
    if _disabled:
        raise VehicleError("driving disabled (vehicle must stay stationary)")
    seconds = round(seconds, 3)
    _send("%s %.3f" % (cmd, seconds))
    if _dry:
        if cmd == "FORWARD":
            _sim_travel += config.FORWARD_SPEED_MM_S * seconds
        else:
            _sim_offset += (-40 if cmd == "ROTATE_RIGHT" else 40) * seconds / 0.12
    time.sleep(seconds if not _dry else 0.0)
    time.sleep(config.PULSE_SETTLE_S if not _dry else 0.0)
    send_stop(1)   # belt and braces; the pulse already ended server-side


def forward_pulse(seconds):
    _motion("FORWARD", min(seconds, config.MAX_FORWARD_PULSE_S))


def rotate_pulse(direction, seconds):
    """direction: 'left' or 'right'."""
    _motion("ROTATE_LEFT" if direction == "left" else "ROTATE_RIGHT", seconds)


def confirm_stopped(read_front_mm):
    """STOP, then require the LiDAR to be valid and steady for STOP_CONFIRM_S.
    Returns the final front-edge distance (mm). Raises VehicleError if not confirmed."""
    for attempt in range(3):
        send_stop()
        time.sleep(0.3)
        vals = []
        t_end = time.monotonic() + config.STOP_CONFIRM_S
        while True:
            v = read_front_mm()
            if v is None:
                vals = None
                break
            vals.append(v)
            if time.monotonic() >= t_end and len(vals) >= 5:
                break
            time.sleep(0.05)
        if vals and max(vals) - min(vals) <= config.STOP_CONFIRM_TOL_MM:
            return sorted(vals)[len(vals) // 2]
        print("[stop-confirm] attempt %d failed (%s); re-sending STOP" % (
            attempt + 1, "invalid LiDAR" if vals is None else "distance still changing"))
    raise VehicleError("could not confirm the vehicle is stationary")


def disable():
    """Permanently refuse motion commands until the program ends."""
    global _disabled
    _disabled = True


def close():
    global _sock
    try:
        send_stop()
    except Exception:
        pass
    if _sock is not None:
        _sock.close()
        _sock = None
