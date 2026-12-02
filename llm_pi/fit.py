import cv2

def test_camera(index, name):
    print(f"\n--- Testing {name} (Index: {index}) ---")
    cap = cv2.VideoCapture(index)
    
    if not cap.isOpened():
        print(f"[{name}] Failed to open camera device.")
        return False
        
    ret, frame = cap.read()
    if not ret or frame is None:
        print(f"[{name}] Device opened, but CANNOT read frame (ret=False).")
        cap.release()
        return False
        
    h, w = frame.shape[:2]
    print(f"[{name}] SUCCESS! Frame resolution: {w}x{h}")
    cap.release()
    return True

print("Checking video capture devices...")
wide_ok = test_camera(1, "Wide USB Camera")
grip_ok = test_camera(0, "Gripper PIN Camera")

print("\nSummary:")
print(f"- Wide Camera (1): {'OK' if wide_ok else 'FAILED'}")
print(f"- Gripper Camera (0): {'OK' if grip_ok else 'FAILED'}")
