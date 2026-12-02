import sys
import json
import subprocess


# Command Handler
def handle_command(command):
	cmd = command.get("cmd")

	#Servo Control
	
	if cmd == "SERVO":
		servo = command.get("servo")
		angle = command.get("angle")

		print(f"[SERVO] Servo {servo} -> {angle}")

		subprocess.run([

			"python3",
			"/home/pi/robotarm/servo/servo_test.py",
			str(servo),
			str(angle)
		])

		return True

	# Move (IK /connection is yet.)
	elif cmd == "MOVE":
		x = command.get("x")
		y = command.get("y")
		z = command.get("z")
		print(f"[MOVE] ({x},{y},{z})")

		#ik connection -> 
		# angles = ik.solve(x,y,z)

		return True

	#Home
	elif cmd =="HOME":
		print("[Home]")
		#later add home()
		return True

	#Gripper
	elif cmd =="GRIP":
		state = command.get("state")
		print(f"[GRIP] {state}")

		#later add grip(state)

		return True

	else:
		print("[ERROR] Unknown Command")
		return False

#Main

def main():
	if len(sys.argv) < 2:
		print("No JSON command reveived.")
		sys.exit(1)
	try:
		command = json.loads(sys.argv[1])
	except json.JSONDecodeError:
		print("Invalid JSON")
		sys.exit(1)
	success = handle_command(command)
	
	if success:
		print("ok")
	else:
		print("fail")

if __name__ == "__main__":
	main()
