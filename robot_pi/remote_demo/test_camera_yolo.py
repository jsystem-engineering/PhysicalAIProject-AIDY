"""Camera + YOLO test. Hold a remote in view. --save out.jpg writes an annotated frame; no GUI needed."""
import argparse
import config
import remote_detector as d

p = argparse.ArgumentParser(); p.add_argument("--frames", type=int, default=30); p.add_argument("--save")
a = p.parse_args()
d.init()
hits = 0
try:
    for i in range(a.frames):
        frame = d.read_frame(); det = d.detect(frame)
        hits += det is not None
        print(i, "remote cx=%d err=%+d px conf=%.2f" % (det["cx"], det["err_px"], det["conf"]) if det else "no remote")
        if a.save and (det or i == a.frames - 1):
            import cv2
            if det:
                cv2.rectangle(frame, (det["x1"], det["y1"]), (det["x2"], det["y2"]), (0, 255, 0), 2)
            cv2.line(frame, (config.CAMERA_WIDTH // 2, 0), (config.CAMERA_WIDTH // 2, config.CAMERA_HEIGHT), (255, 0, 0), 1)
            cv2.imwrite(a.save, frame)
            if det:
                break
finally:
    d.close()
print("detections: %d/%d" % (hits, a.frames))
