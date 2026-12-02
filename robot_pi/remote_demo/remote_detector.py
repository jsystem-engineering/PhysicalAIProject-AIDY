"""Camera + YOLO, remote control only. detect() -> dict or None."""
import config

_cam = None
_model = None
_dry = False
_dry_frames = 0


def init(dry_run=False):
    global _cam, _model, _dry
    _dry = dry_run
    if dry_run:
        return
    import cv2
    from ultralytics import YOLO
    _model = YOLO(config.YOLO_MODEL_PATH)
    name = _model.names.get(config.REMOTE_CLASS_ID)
    if name != "remote":
        raise RuntimeError("class %d is %r, not 'remote'" % (config.REMOTE_CLASS_ID, name))
    _cam = cv2.VideoCapture(config.CAMERA_INDEX, cv2.CAP_V4L2)
    _cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    _cam.set(cv2.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
    _cam.set(cv2.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
    _cam.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not _cam.isOpened():
        raise RuntimeError("camera %d did not open" % config.CAMERA_INDEX)
    for _ in range(5):
        _cam.read()


def read_frame():
    for _ in range(config.CAMERA_FLUSH_FRAMES):
        _cam.grab()
    ok, frame = _cam.read()
    if not ok:
        raise RuntimeError("camera frame read failed")
    return frame


def detect(frame=None):
    """Best remote-control detection: {cx, cy, x1, y1, x2, y2, conf, err_px} or None.
    err_px > 0 means the remote is right of the image centre."""
    global _dry_frames
    if _dry:
        from vehicle_controller import sim_offset_px
        _dry_frames += 1
        if _dry_frames < 6:
            return None
        cx = config.CAMERA_WIDTH // 2 + int(sim_offset_px())
        return {"cx": cx, "cy": config.CAMERA_HEIGHT // 2, "x1": cx - 40, "y1": 200,
                "x2": cx + 40, "y2": 280, "conf": 0.9, "err_px": cx - config.CAMERA_WIDTH // 2}
    if frame is None:
        frame = read_frame()
    res = _model(frame, imgsz=config.YOLO_IMGSZ, conf=config.YOLO_CONF,
                 classes=[config.REMOTE_CLASS_ID], verbose=False)[0]
    best = None
    for box in res.boxes:
        conf = float(box.conf[0])
        if best is None or conf > best["conf"]:
            x1, y1, x2, y2 = (int(v) for v in box.xyxy[0])
            cx = (x1 + x2) // 2
            best = {"cx": cx, "cy": (y1 + y2) // 2, "x1": x1, "y1": y1, "x2": x2,
                    "y2": y2, "conf": conf, "err_px": cx - frame.shape[1] // 2}
    return best


def close():
    global _cam
    if _cam is not None:
        _cam.release()
        _cam = None
