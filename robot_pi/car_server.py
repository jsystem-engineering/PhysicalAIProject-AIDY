import os
import RPi.GPIO as GPIO

FL_IN1 = 17
FL_IN2 = 27

RL_IN1 = 22
RL_IN2 = 23


FR_IN1 = 24
FR_IN2 = 25

RR_IN1 = 5
RR_IN2 = 6


GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

pwm = {}

motor_pins = [
    FL_IN1, FL_IN2,
    RL_IN1, RL_IN2,
    FR_IN1, FR_IN2,
    RR_IN1, RR_IN2
]

for pin in motor_pins:
    GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
    pwm[pin] = GPIO.PWM(pin, 500)
    pwm[pin].start(0)

import select
import socket
import time

# ---------------------------------------------------------------- tuning ----
SPEED = 40          # duty % for translation (forward/back/strafe/diagonal)
TURN_SPEED = 25     # duty % for rotate-in-place. Calibrate so a 0.12 s pulse
                    # turns about 3-8 degrees. Lower = slower, more repeatable.

# Per-wheel multiplier applied to FORWARD/BACKWARD only, to cancel straight-line
# drift at the source. If the car drifts LEFT while driving forward, slow the
# left wheels (e.g. fl/fr 0.95; fl/fr are the left side, rl/rr the right side). Calibrate on the floor, then leave fixed.
FORWARD_TRIM = {"fl": 1.0, "fr": 1.0, "rl": 1.0, "rr": 1.0}

WATCHDOG_S = 2.0        # moving + no command for this long -> STOP
PARTIAL_FLUSH_S = 0.05  # unterminated command (no "\n") is run after this idle
MAX_TIMED_S = 5.0       # cap on "CMD <seconds>" durations
# ---------------------------------------------------------------------------


def motor(in1, in2, direction, speed):
    duty = max(0.0, min(100.0, speed))
    if direction > 0:
        pwm[in1].ChangeDutyCycle(duty)
        pwm[in2].ChangeDutyCycle(0)
    elif direction < 0:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(duty)
    else:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(0)


def set_wheels(fl, fr, rl, rr, speed=None, trim=None):
    """Logical wheel directions: +1 = wheel pushes the car forward."""
    speed = SPEED if speed is None else speed
    t = trim or {"fl": 1.0, "fr": 1.0, "rl": 1.0, "rr": 1.0}
    motor(FL_IN1, FL_IN2, fl, speed * t["fl"])
    motor(FR_IN1, FR_IN2, fr, speed * t["fr"])
    motor(RL_IN1, RL_IN2, -rl, speed * t["rl"])   # rear motors are wired reversed
    motor(RR_IN1, RR_IN2, -rr, speed * t["rr"])


def stop():
    for pin in motor_pins:
        pwm[pin].ChangeDutyCycle(0)


def forward():         set_wheels(1, 1, 1, 1, trim=FORWARD_TRIM)
def backward():        set_wheels(-1, -1, -1, -1, trim=FORWARD_TRIM)
def strafe_left():     set_wheels(-1, 1, 1, -1)
def strafe_right():    set_wheels(1, -1, -1, 1)
def turn_right_forward():
    set_wheels(1, 1, 1, 1, speed=40,
               trim={"fl": 1.0, "fr": 1.0, "rl": 0.6, "rr": 0.6})

# Rotate in place (mecanum).
# NOTE the pin names: FL/FR are the LEFT-side wheels (front/rear) and RL/RR the
# RIGHT-side wheels, so rotating = left pair one way, right pair the other.
# These are the original, hardware-proven patterns - do not 'fix' them.
def rotate_left():     set_wheels(-1, 1, -1, 1, speed=TURN_SPEED)
def rotate_right():    set_wheels(1, -1, 1, -1, speed=TURN_SPEED)

def diagonal_left_forward():   set_wheels(0, 1, 1, 0)
def diagonal_right_forward():  set_wheels(1, 0, 0, 1)
def diagonal_left_backward():  set_wheels(-1, 0, 0, -1)
def diagonal_right_backward(): set_wheels(0, -1, -1, 0)


# LEFT/RIGHT spin the car on the spot (find_car.py's search relies on this).
# Sideways translation moved to STRAFE_LEFT / STRAFE_RIGHT.
COMMANDS = {
    "W1": lambda: set_wheels(1, 0, 0, 0),
    "W2": lambda: set_wheels(0, 1, 0, 0),
    "W3": lambda: set_wheels(0, 0, 1, 0),
    "W4": lambda: set_wheels(0, 0, 0, 1),
    "FORWARD": forward,
    "BACKWARD": backward,
    "LEFT": strafe_left,
    "RIGHT": rotate_right,
    "ROTATE_LEFT": rotate_left,
    "ROTATE_RIGHT": rotate_right,
    "STRAFE_LEFT": strafe_left,
    "STRAFE_RIGHT": strafe_right,
    "DIAGONAL_LEFT_FORWARD": diagonal_left_forward,
    "DIAGONAL_RIGHT_FORWARD": diagonal_right_forward,
    "DIAGONAL_LEFT_BACKWARD": diagonal_left_backward,
    "DIAGONAL_RIGHT_BACKWARD": diagonal_right_backward,
}

PIPE_PATH = "/tmp/motor_cmd"
if not os.path.exists(PIPE_PATH):
    os.mkfifo(PIPE_PATH)

HOST = "0.0.0.0"
PORT = int(os.environ.get("CAR_PORT", 5001))
ALLOWED = ("192.168.0.104", "192.168.0.60", "127.0.0.1")


class Car:
    """Motion state. Single-threaded: the select() loop below never blocks on a
    sleep, so STOP is handled the moment it arrives, even during a timed move."""

    def __init__(self):
        self.moving = False
        self.deadline = None      # monotonic time at which a timed move ends
        self.last_cmd = time.monotonic()

    def halt(self, why=""):
        stop()
        self.moving = False
        self.deadline = None
        if why:
            print("STOP (%s)" % why)

    def run(self, line):
        parts = line.strip().upper().split()
        if not parts:
            return
        name = parts[0]
        self.last_cmd = time.monotonic()

        if name == "STOP":
            self.halt()
        elif name == "PING":          # heartbeat: keeps a long FORWARD alive
            pass
        elif name in COMMANDS:
            duration = None
            if len(parts) > 1:        # optional "LEFT 0.12" = timed pulse
                try:
                    duration = min(max(float(parts[1]), 0.0), MAX_TIMED_S)
                except ValueError:
                    print("Bad duration:", line)
                    return
            COMMANDS[name]()
            self.moving = True
            self.deadline = time.monotonic() + duration if duration else None
            print("Command:", name, duration or "")
        else:
            print("Unknown command:", line)

    def next_timeout(self, buf, last_byte):
        now = time.monotonic()
        times = []
        if self.deadline is not None:
            times.append(self.deadline)
        if self.moving:
            times.append(self.last_cmd + WATCHDOG_S)
        if buf:
            times.append(last_byte + PARTIAL_FLUSH_S)
        return max(0.0, min(times) - now) if times else None

    def tick(self):
        now = time.monotonic()
        if self.deadline is not None and now >= self.deadline:
            self.halt()                # timed move finished (normal)
        elif self.moving and now - self.last_cmd >= WATCHDOG_S:
            self.halt("watchdog: no command for %.1fs" % WATCHDOG_S)


def serve(conn, car):
    buf = b""
    last_byte = time.monotonic()
    while True:
        r, _, _ = select.select([conn], [], [], car.next_timeout(buf, last_byte))
        if r:
            data = conn.recv(1024)
            if not data:
                return                 # peer closed -> caller stops motors
            buf += data
            last_byte = time.monotonic()
            # TCP may split or merge commands: only act on complete lines.
            buf = buf.replace(b"\r", b"\n")
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                car.run(raw.decode("utf-8", "ignore"))
        elif buf and time.monotonic() - last_byte >= PARTIAL_FLUSH_S:
            # Sender omitted the trailing newline (e.g. car_client_test.py).
            car.run(buf.decode("utf-8", "ignore"))
            buf = b""
        car.tick()


server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind((HOST, PORT))
server.listen(5)

print("Car server started")
print("Waiting for Pi 1...")

car = Car()
try:
    while True:
        try:
            conn, addr = server.accept()
            print("Connected:", addr)
            if addr[0] not in ALLOWED:
                print("Ignoring non-Pi1 connection:", addr[0])
                conn.close()
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with conn:
                car.halt()
                serve(conn, car)
        except OSError as e:
            print("Connection error:", e)
        finally:
            car.halt("connection closed")   # drop/crash -> motors off
            print("Waiting for Pi 1...")

except KeyboardInterrupt:
    print("Keyboard interrupt")

finally:
    stop()
    server.close()
    GPIO.cleanup()
    print("GPIO cleanup complete")
