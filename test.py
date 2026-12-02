from picamera2 import Picamera2
from ultralytics import YOLO
import cv2

# YOLO 모델 로드
model = YOLO("yolov8n.pt")

# 카메라 시작
picam2 = Picamera2()

config = picam2.create_preview_configuration(
    main={"size": (640, 480)}
)

picam2.configure(config)
picam2.start()

while True:
    # 프레임 가져오기
    frame = picam2.capture_array()

    # YOLO 추론
    results = model(frame, imgsz=320, verbose=False)

    # 결과 표시 프레임
    annotated_frame = results[0].plot()

    # 화면 출력
    cv2.imshow("YOLO Test", annotated_frame)

    # q 누르면 종료
    if cv2.waitKey(1) == ord('q'):
        break

cv2.destroyAllWindows()
