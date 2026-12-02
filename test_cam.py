from picamera2 import Picamera2
from ultralytics import YOLO
import cv2

print("loading model")
model = YOLO("yolov8n.pt")

print("starting camera")
picam2 = Picamera2()

config = picam2.create_preview_configuration(
    main={
        "size": (640, 480),
        "format": "RGB888"
    }
)
picam2.configure(config)
picam2.start()

print("camera started")

while True:
    frame = picam2.capture_array()

    results = model.predict(frame, imgsz=320, verbose=False)
    annotated = results[0].plot()

    cv2.imshow("YOLO Camera", annotated)

    if cv2.waitKey(1) == ord('q'):
        break

cv2.destroyAllWindows()
picam2.stop()
