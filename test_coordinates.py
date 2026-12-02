import requests
import time

# Set the URL of your Robot Pi's Flask server.
# If running this script on the Robot Pi itself, keep 127.0.0.1.
# If running from the LLM Pi, change it to the Robot Pi's IP (e.g., "http://172.18.33.42:5000/move")
ROBOT_URL = "http://172.18.33.42:5000/move"

# Define a list of test coordinates (X, Y, Z in meters)
# Includes safe positions and intentional out-of-bound positions to test the safety logic.
test_points = [
    {"x": 0.0, "y": 0.3, "z": 0.15},   # 1. Normal reachable position (Center)
    {"x": 0.2, "y": 0.3, "z": 0.15},  # 2. Normal reachable position (Left)
    {"x": -0.2, "y": 0.3, "z": 0.15},    # 3. Normal reachable position (Right & slightly higher)
    {"x": 0.1, "y": 0.4, "z": 0.2},    # 4. Far stretch but reachable
    {"x": 0.0, "y": 0.3, "z": 0.05},    # 5. [TEST] Intentionally out of workspace (Should be blocked)
    {"x": 0.2, "y": 0.3, "z": 0.15}    # 6. Return to a safe close position
]

def run_multi_coordinate_test():
    print("==================================================")
    print("      Starting Multi-Coordinate IK Test           ")
    print("==================================================\n")

    for i, target in enumerate(test_points):
        print(f"[Test {i+1}/{len(test_points)}] Sending Target -> X: {target['x']}, Y: {target['y']}, Z: {target['z']}")
        
        try:
            # Send the coordinate to the Robot Pi server
            response = requests.post(ROBOT_URL, json=target, timeout=5)
            
            if response.status_code == 200:
                print("✅ Success: Command accepted. The robot should be moving.")
            elif response.status_code == 400:
                # This tests if our safety logic correctly catches the out-of-bounds error
                error_msg = response.json().get("message", "Unknown error")
                print(f"⚠️ Blocked (Safety Feature Working): {error_msg}")
            else:
                print(f"❌ Failed: Unexpected Status Code ({response.status_code})")
                
        except requests.exceptions.ConnectionError:
            print("❌ Error: Could not connect to the server. Is testik.py running?")
            break
        except Exception as e:
            print(f"❌ Error during request: {e}")

        # Wait for the physical robot to finish its movement before sending the next coordinate
        wait_time = 5
        print(f"Waiting {wait_time} seconds for movement completion...\n")
        time.sleep(wait_time)

    print("==================================================")
    print("               Test Completed                     ")
    print("==================================================")

if __name__ == "__main__":
    run_multi_coordinate_test()
