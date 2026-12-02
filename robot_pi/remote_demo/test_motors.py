"""Driving test through the existing car_server.py. MOVES THE CAR - needs --go.
  python test_motors.py --go                run short forward/rotate pulses (watch directions!)
  python test_motors.py --go --calibrate    forward pulses facing a wall >= 1 m away -> FORWARD_SPEED_MM_S
  python test_motors.py --dry-run           print what would be sent"""
import argparse
import statistics
import time
import config
import lidar_distance as l
import vehicle_controller as car

p = argparse.ArgumentParser()
p.add_argument("--go", action="store_true"); p.add_argument("--dry-run", action="store_true")
p.add_argument("--calibrate", action="store_true")
a = p.parse_args()
if not (a.go or a.dry_run):
    raise SystemExit("refusing to move without --go (clear space around the car!)")
car.init(a.dry_run)
try:
    if a.calibrate:
        l.init(a.dry_run)
        if a.dry_run and config.LIDAR_TO_FRONT_EDGE_MM is None:
            config.LIDAR_TO_FRONT_EDGE_MM = 0
        speeds = []
        for _ in range(3):
            d0 = l.read_raw_mm(); car.forward_pulse(0.3); time.sleep(0.5); d1 = l.read_raw_mm()
            if d0 is None or d1 is None:
                raise SystemExit("invalid LiDAR reading - aborting")
            speeds.append((d0 - d1) / 0.3)
            print("travelled %.0f mm in a 0.3 s pulse -> %.0f mm/s" % (d0 - d1, speeds[-1]))
        print("FORWARD_SPEED_MM_S = %.0f   # put this in config.py" % statistics.median(speeds))
    else:
        for name, fn in (("forward 0.3 s", lambda: car.forward_pulse(0.3)),
                         ("rotate LEFT 0.3 s", lambda: car.rotate_pulse("left", 0.3)),
                         ("rotate RIGHT 0.3 s", lambda: car.rotate_pulse("right", 0.3))):
            print(">>", name); fn(); time.sleep(1)
        print("Did LEFT turn the car left and RIGHT turn it right? If not, swap the commands in vehicle_controller.rotate_pulse.")
except KeyboardInterrupt:
    car.emergency_stop()
finally:
    car.close(); l.close()
