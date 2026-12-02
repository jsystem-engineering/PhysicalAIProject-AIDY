import ikpy.chain
import math
import requests
import json

# 1. Load URDF & Set Mask
robot_chain = ikpy.chain.Chain.from_urdf_file("my_6dof_robot.urdf")
active_mask = [False] * len(robot_chain.links)
for i in range(1, 6): 
    active_mask[i] = True
robot_chain.active_links_mask = active_mask

# 2. Set Target Position [X, Y, Z]
target_position = [0.1, 0.1, 0.2]
ik_angles = robot_chain.inverse_kinematics(target_position)

# 3. Format angles to dictionary (Degrees)
# Prepare JSON payload to send to Node-RED
angle_data = {}
for i, angle_rad in enumerate(ik_angles):
    if active_mask[i]:
        angle_data[f"joint{i}"] = round(math.degrees(angle_rad), 2)

print(f"Calculated Angles: {angle_data}")

# 4. Send data to Node-RED via HTTP POST
# Change 'localhost' if running on a different device
nodered_url = "http://192.168.0.60:1880/move_robot"

try:
    response = requests.post(nodered_url, json=angle_data)
    if response.status_code == 200:
        print("Successfully sent to Node-RED!")
    else:
        print(f"Failed to send. Status Code: {response.status_code}")
except Exception as e:
    print(f"Connection Error: {e}")
