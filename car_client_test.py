import socket
import time

ROBOT_IP = "192.168.0.60"
ROBOT_PORT = 5001

sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
sock.connect((ROBOT_IP, ROBOT_PORT))

print("Connected to robot Pi")

sock.sendall(b"FORWARD")
time.sleep(1)

sock.sendall(b"STOP")

sock.close()

print("Test complete")
