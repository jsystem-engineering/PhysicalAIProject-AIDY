O
import RPi.GPIO as GPIO
import time
import os

FL_IN1 = 17
FL_IN2 = 27

RL_IN1 = 22
RL_IN2 = 23

FR_IN1 = 24
FR_IN2 = 25

RR_IN1 = 5
RR_IN2 = 6

COMMAND_FILE = "/tmp/car_command"

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

motor_pins = [
    FL_IN1, FL_IN2,
    RL_IN1, RL_IN2,
    FR_IN1, FR_IN2,
    RR_IN1, RR_IN2
]

for pin in motor_pins:
    GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)


def motor(in1, in2, direction):
    if direction == 1:
        GPIO.output(in1, GPIO.HIGH)
        GPIO.output(in2, GPIO.LOW)

    elif direction == -1:
        GPIO.output(in1, GPIO.LOW)
        GPIO.output(in2, GPIO.HIGH)

    else:
        GPIO.output(in1, GPIO.LOW)
        GPIO.output(in2, GPIO.LOW)


def set_wheels(fl, fr, rl, rr):
    motor(FL_IN1, FL_IN2, fl)
    motor(FR_IN1, FR_IN2, fr)
    motor(RL_IN1, RL_IN2, rl)
    motor(RR_IN1, RR_IN2, rr)


def stop():
    set_wheels(0, 0, 0, 0)


last_command = ""

try:
    stop()

    while True:
        if os.path.exists(COMMAND_FILE):
            with open(COMMAND_FILE, "r") as f:
                command = f.read().strip()

                if command == "right":
                    set_wheels(1, 1, 1, 1)

                elif command == "left":
                    set_wheels(-1, -1, -1, -1)

                elif command == "stop":
                    stop()

        time.sleep(0.05)

except KeyboardInterrupt:
    pass

finally:
    stop()
    GPIO.cleanup()
