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

SPEED = 40

def motor(in1, in2, direction):

    if direction == 1:
        pwm[in1].ChangeDutyCycle(SPEED)
        pwm[in2].ChangeDutyCycle(0)

    elif direction == -1:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(SPEED)

    else:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(0)

def set_wheels(fl, fr, rl, rr):
  
    motor(FL_IN1, FL_IN2, fl)
    motor(FR_IN1, FR_IN2, fr)
    motor(RL_IN1, RL_IN2, -rl)
    motor(RR_IN1, RR_IN2, -rr)


def stop():
   set_wheels(0, 0, 0, 0)


def forward():

    set_wheels(
        1,   
        1,    
        1,    
        1    
    )


def backward():

    set_wheels(
        -1,  
        -1,  
        -1,   
        -1  
    )


def strafe_left():

    set_wheels(
        -1,  
        1,    
        1,    
        -1    
    )


def strafe_right():

    set_wheels(
        1,  
        -1,  
        -1,   
        1     
    )


def rotate_left():

    set_wheels(
        -1, 
        -1,    
        1,  
        1   
    )


def rotate_right():

    set_wheels(
        1,    
        1,  
        -1,   
        -1    
    )

def diagonal_left_forward():

    set_wheels(
        0,   
        1,   
        1,   
        0   
    )


def diagonal_right_forward():

    set_wheels(
        1, 
        0,  
        0,  
        1   
    )


def diagonal_left_backward():
    set_wheels(
        -1, 
        0,   
        0,   
        -1    
    )


def diagonal_right_backward():

    set_wheels(
        0,    
       -1,   
        -1,   
        0    
    )


PIPE_PATH = "/tmp/motor_cmd"


if not os.path.exists(PIPE_PATH):
    os.mkfifo(PIPE_PATH)

try:
    print("Mecanum Motor Test")
    print("==================")
    print("1: Forward")
    print("2: Backward")
    print("3: Strafe Left")
    print("4: Strafe Right")
    print("5: Rotate Left")
    print("6: Rotate Right")
    print("7: Diagonal Left Forward")
    print("8: Diagonal Right Forward")
    print("9: Diagonal Left Backward")
    print("10: Diagonal Right Backward")
    print("0: Stop")
    print("q: Quit")

    while True:
        command = input("Command: ").strip().lower()

        if command == "1":
            print("Forward")
            forward()

        elif command == "2":
            print("Backward")
            backward()

        elif command == "3":
            print("Strafe Left")
            strafe_left()

        elif command == "4":
            print("Strafe Right")
            strafe_right()

        elif command == "5":
            print("Rotate Left")
            rotate_left()

        elif command == "6":
            print("Rotate Right")
            rotate_right()

        elif command == "7":
            print("Diagonal Left Forward")
            diagonal_left_forward()

        elif command == "8":
            print("Diagonal Right Forward")
            diagonal_right_forward()

        elif command == "9":
            print("Diagonal Left Backward")
            diagonal_left_backward()

        elif command == "10":
            print("Diagonal Right Backward")
            diagonal_right_backward()

        elif command == "0":
            print("Stop")
            stop()


        elif command == "q":
            print("Quit")
            break

        else:
            print("Invalid command")


except KeyboardInterrupt:
    print("\nKeyboard interrupt")

finally:
    stop()
    GPIO.cleanup()
    print("GPIO cleanup complete")

