import subprocess
from flask import Flask, jsonify, request

app = Flask(__name__)


@app.route("/move", methods=["POST"])
def move_servo():
  data = request.json
  if not data:
    return jsonify({"status": "error", "message": "no data"}), 400

  p1 = data.get("joint1", 90)
  p2 = data.get("joint2", 90)
  p3 = data.get("joint3", 90)
  p4 = data.get("joint4", 90)
  p5 = data.get("joint5", 90)
  p6 = 90

  cmd = [
        "/home/pi/robotarm/robotarm/bin/python3",
        "/home/pi/robotarm/testik.py",
        str(p1),
        str(p2),
        str(p3),
        str(p4),
        str(p5),
        str(p6),
  ]
  result = subprocess.run(cmd, capture_output=True, text=True)

  if result.returncode == 0:
    return jsonify({"status": "success", "output": result.stdout})
  else:
    return jsonify({"status": "error", "output": result.stderr}), 500


if __name__ == "__main__":
  app.run(host="0.0.0.0", port=5000)
