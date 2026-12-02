"""Connection test, NO motion. Each check is independent. Run on the LLM Pi."""
import socket
import config

results = []


def check(name, fn):
    try:
        results.append((name, True, fn()))
    except Exception as e:
        results.append((name, False, repr(e)))
    print("%-12s %s  %s" % (name, "PASS" if results[-1][1] else "FAIL", results[-1][2]))


def camera():
    import remote_detector as d
    d.init(); f = d.read_frame(); d.close()
    return "frame %dx%d" % (f.shape[1], f.shape[0])


def yolo():
    from ultralytics import YOLO
    return "class %d = %s" % (config.REMOTE_CLASS_ID, YOLO(config.YOLO_MODEL_PATH).names[config.REMOTE_CLASS_ID])


def lidar():
    import lidar_distance as l
    l.init(); raw = l.read_raw_mm(); l.close()
    if raw is None:
        raise RuntimeError("invalid reading")
    return "raw %.0f mm" % raw


def car():
    s = socket.create_connection((config.CAR_HOST, config.CAR_PORT), timeout=config.CAR_CONNECT_TIMEOUT_S)
    s.sendall(b"STOP\n"); s.close()
    return "car_server %s:%d accepted STOP" % (config.CAR_HOST, config.CAR_PORT)


def robot_api():
    import robot_client
    robot_client.check_connection()
    return "demo API idle"


for n, f in (("camera", camera), ("yolo", yolo), ("lidar", lidar), ("car_server", car), ("robot_api", robot_api)):
    check(n, f)
raise SystemExit(0 if all(r[1] for r in results) else 1)
