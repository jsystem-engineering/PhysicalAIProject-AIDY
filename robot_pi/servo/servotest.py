from servo_driver import move_servo

while True:

    angle = int(input("Angle : "))

    move_servo(0, angle)
