# Remote-control pickup demo
Copy this folder to the LLM Pi for the hardware tests; the Robot Pi runs `robot_pi_api.py`.

## Robot Pi (192.168.0.60)
    ./setup_venv.sh robot
    python3 ~/robotarm/testik.py        # existing arm server, port 5000 (must be running)
    ./run_robot_api.sh                  # demo API, port 5002   (car_server.py stays untouched)
## LLM Pi
    ./setup_venv.sh llm                 # UNTESTED on the LLM Pi - uses --system-site-packages, numpy<2
    ./remote_demo_venv/bin/python test_hardware.py        # connections, no motion
    ./remote_demo_venv/bin/python test_camera_yolo.py --save /tmp/a.jpg
    ./remote_demo_venv/bin/python test_lidar.py --calibrate 400   # -> LIDAR_TO_FRONT_EDGE_MM
    ./remote_demo_venv/bin/python test_motors.py --go             # check rotate directions
    ./remote_demo_venv/bin/python test_motors.py --go --calibrate # -> FORWARD_SPEED_MM_S
    ./run_demo.sh --dry-run                # simulation only
    ./run_demo.sh --dry-run --robot-api    # + real call to Robot Pi API with dry_run=true (arm still)
    ./run_demo.sh                          # REAL demo
Before a real run: set LIDAR_TO_FRONT_EDGE_MM, FORWARD_SPEED_MM_S, and (Robot Pi) the ARM_* placeholders
plus ARM_CALIBRATED=True. Ctrl-C = emergency stop. After a pickup: `curl -XPOST <robot>:5002/demo/reset`.
