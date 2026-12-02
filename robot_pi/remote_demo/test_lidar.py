"""LiDAR test and offset calibration.
  python test_lidar.py                      stream raw readings
  python test_lidar.py --calibrate 400      put a flat target exactly 400 mm from the vehicle's FRONT EDGE;
                                            prints LIDAR_TO_FRONT_EDGE_MM for config.py"""
import argparse
import statistics
import time
import config
import lidar_distance as l

p = argparse.ArgumentParser(); p.add_argument("--calibrate", type=float, metavar="TRUE_FRONT_EDGE_MM")
a = p.parse_args()
l.init()
try:
    if a.calibrate:
        vals = [v for v in (l.read_raw_mm() for _ in range(40)) if v is not None]
        if len(vals) < 30:
            raise SystemExit("too many invalid readings (%d/40 valid)" % len(vals))
        med = statistics.median(vals)
        print("raw median %.1f mm, spread %.1f mm" % (med, max(vals) - min(vals)))
        print("LIDAR_TO_FRONT_EDGE_MM = %.0f   # put this in config.py" % (med - a.calibrate))
    else:
        while True:
            raw = l.read_raw_mm()
            print("raw:", "INVALID" if raw is None else "%.0f mm" % raw, "| front-edge:", l.read_front_mm())
            time.sleep(0.2)
except KeyboardInterrupt:
    pass
finally:
    l.close()
