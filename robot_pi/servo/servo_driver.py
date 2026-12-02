from adafruit_servokit import ServoKit

kit = ServoKit(channels=16)

def move_servo(channel, angle):

	if angle < 0:
		angle = 0

	if angle > 180:
		angle = 180

	kit.servo[channel].angle = angle
