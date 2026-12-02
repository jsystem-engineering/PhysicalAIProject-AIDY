import RPi.GPIO as GPIO
import time

FL_IN1 = 17
FL_IN2 = 27
RL_IN1 = 22
RL_IN2 = 23
FR_IN1 = 24
FR_IN2 = 25
RR_IN1 = 5
RR_IN2 = 6

motor_pins = [
    FL_IN1, FL_IN2,
    RL_IN1, RL_IN2,
    FR_IN1, FR_IN2,
    RR_IN1, RR_IN2
]

GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)

try:
    for pin in motor_pins:
        GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)

    print("Testing motor GPIO output.")

    GPIO.output(FL_IN1, GPIO.HIGH)
    time.sleep(2)
    GPIO.output(FL_IN1, GPIO.LOW)

    print("Test complete.")

finally:
    for pin in motor_pins:
        GPIO.output(pin, GPIO.LOW)
    GPIO.cleanup()
