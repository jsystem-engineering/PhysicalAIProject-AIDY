from ultralytics import YOLO
import cv2
import time

# Load YOLOv8n model (automatically downloads if not present)
model = YOLO("yolov8n.pt")

# Set USB wide-angle camera index (Change to 0 if 1 doesn't work)
WIDE_CAM_INDEX = 1

def main():
    print(f"Initializing USB camera (Index: {WIDE_CAM_INDEX})...")
    cap = cv2.VideoCapture(WIDE_CAM_INDEX)
    
    # Set camera resolution (640x480)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 320)

    ret, frame = cap.read()

    if ret:
        print("실제 프레임 크기:", frame.shape)

    if not cap.isOpened():
        print(f"❌ Error: Could not open USB camera at index {WIDE_CAM_INDEX}.")
        return

    print("✅ Camera is running. Press 'Ctrl + C' in the terminal or press 'q' on the preview window to exit.")

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("❌ Failed to grab frame from camera. Retrying...")
                time.sleep(0.5)
                continue

            # Run YOLOv8n inference on the current frame
            results = model(frame, imgsz=640, verbose=False)[0]

            # Parse detection results and draw bounding boxes
            for box in results.boxes:
                cls_id = int(box.cls[0])
                name = model.names[cls_id]
                conf = float(box.conf[0])

                # Filter by a reasonable confidence threshold (e.g., 0.35)
                if conf > 0.35:
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    
                    # Draw bounding box and label on the frame
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    label = f"{name} {conf:.2f}"
                    cv2.putText(frame, label, (x1, y1 - 10), 
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # Display the live feed window
            cv2.imshow("YOLOv8n USB Camera Test", frame)

            # Exit if 'q' key is pressed on the window
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    except KeyboardInterrupt:
        print("\n🛑 Interrupted by user (Ctrl + C). Closing...")

    finally:
        # Clean up resources safely
        cap.release()
        cv2.destroyAllWindows()
        print("✅ Camera resources released successfully.")

if __name__ == "__main__":
    main()
