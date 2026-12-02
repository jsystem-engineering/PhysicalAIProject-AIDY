import requests

ROBOT_URL = "http://192.168.0.104:5000"   # Robot Pi IP


class RobotClient:

    def move(self, x, y, z):
        response = requests.post(
            f"{ROBOT_URL}/move",
            json={
                "x": x,
                "y": y,
                "z": z
            }
        )
        return response.json()

    def home(self):
        response = requests.post(f"{ROBOT_URL}/home")
        return response.json()

    def grip(self, state):
        response = requests.post(
            f"{ROBOT_URL}/grip",
            json={"state": state}
        )
        return response.json()

    def status(self):
        response = requests.get(f"{ROBOT_URL}/status")
        return response.json()
