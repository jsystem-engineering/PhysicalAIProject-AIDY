#!/usr/bin/env bash
# Create ./remote_demo_venv (separate from the capstone venvs). Usage: ./setup_venv.sh llm|robot
# --system-site-packages keeps Debian's cv2/picamera2/RPi.GPIO/flask visible; pip only adds what is
# MISSING and never touches system packages (Raspberry Pi OS Bookworm blocks system-wide pip anyway).
set -euo pipefail
ROLE="${1:-}"; HERE="$(cd "$(dirname "$0")" && pwd)"; VENV="$HERE/remote_demo_venv"
[[ "$ROLE" == llm || "$ROLE" == robot ]] || { echo "usage: $0 llm|robot"; exit 2; }
python3 -m venv --system-site-packages "$VENV"
"$VENV/bin/python" -m pip install --upgrade pip >/dev/null   # pip only, inside the venv
if [[ "$ROLE" == robot ]]; then
  "$VENV/bin/pip" install -c "$HERE/constraints.txt" -r "$HERE/requirements_robot.txt"
  "$VENV/bin/python" -c "import flask, requests; print('robot venv OK')"
else
  "$VENV/bin/python" -c "import cv2; print('system cv2', cv2.__version__)" || \
    echo "NOTE: no system cv2. Preferred: sudo apt install python3-opencv (then re-run)."
  "$VENV/bin/pip" install -c "$HERE/constraints.txt" -r "$HERE/requirements_llm.txt"
  "$VENV/bin/python" -c "import cv2, numpy, requests, ultralytics, VL53L1X; print('llm venv OK, numpy', numpy.__version__)"
fi
