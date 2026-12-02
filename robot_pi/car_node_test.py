import socket
import RPi.GPIO as GPIO

# FL: Left driver IN1, IN2
FL_IN1 = 17
FL_IN2 = 27

# RL: Left driver IN3, IN4
RL_IN1 = 22
RL_IN2 = 23

# FR: Right driver IN1, IN2
FR_IN1 = 24
FR_IN2 = 25

# RR: Right driver IN3, IN4
RR_IN1 = 5
RR_IN2 = 6

HOST = "0.0.0.0"
PORT = 5001
SPEED = 40

GPIO.setmode(GPIO.BCM)

motor_pins = [
    FL_IN1, FL_IN2,
    RL_IN1, RL_IN2,
    FR_IN1, FR_IN2,
    RR_IN1, RR_IN2
]

pwm = {}

for pin in motor_pins:
    GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
    pwm[pin] = GPIO.PWM(pin, 500)
    pwm[pin].start(0)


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
    set_wheels(1, 1, 1, 1)


def backward():
    set_wheels(-1, -1, -1, -1)


def strafe_left():
    set_wheels(-1, 1, 1, -1)


def strafe_right():
    set_wheels(1, -1, -1, 1)


def rotate_left():
    set_wheels(-1, -1, 1, 1)


def rotate_right():
    set_wheels(1, 1, -1, -1)


def diagonal_left_forward():
    set_wheels(0, 1, 1, 0)


def diagonal_right_forward():
    set_wheels(1, 0, 0, 1)


def diagonal_left_backward():
    set_wheels(-1, 0, 0, -1)


def diagonal_right_backward():
    set_wheels(0, -1, -1, 0)


server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind((HOST, PORT))
server.listen(1)

print("Car Node-RED Server")
print("===================")
print("Server Port: 5001")
print("Waiting for Node-RED connection...")

try:
    while True:
        conn, addr = server.accept()

        print("Node-RED connected")

        try:
            buffer = ""

            while True:
                data = conn.recv(1024)

                if not data:
                    break

                buffer += data.decode("utf-8")

                while "\n" in buffer:
                    command, buffer = buffer.split("\n", 1)
                    command = command.strip()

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

                    else:
                        print("Invalid command")

        except Exception as e:
            print("Connection error:", e)

        finally:
            stop()
            conn.close()
            print("Connection closed")
            print("Motor stopped")

except KeyboardInterrupt:
    print("Server stopped")

finally:
    stop()
    server.close()

    for pin in motor_pins:
        pwm[pin].stop()

    GPIO.cleanup()

    print("GPIO cleanup complete")
