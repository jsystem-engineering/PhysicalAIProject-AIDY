import requests

ROBOT_URL = "http://172.18.33.42:1880/coordinate"

data = {
    "x": 150,
    "y": 100,
    "z": 80,
    
    "joints": {
        "1": 90,
        "2": 50,
        "3": 120,
        "4": 70,
        "5": 80,
        "6": 100
        }
    }


try:
    response = requests.post(
        ROBOT_URL,
        json=data,
        timeout=5
    )

    print("status code:", response.status_code)
    print("response:", response.text)

except requests.RequestException as error:
    print("send fail:", error)
