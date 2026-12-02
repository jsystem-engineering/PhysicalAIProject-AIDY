import cv2
from picamera2 import Picamera2
from ultralytics import YOLO

# 1. NCNN 모델 로드
model = YOLO("yolo26n.pt")

# 2. 핀카메라 초기화 및 시작
picam2 = Picamera2()
config = picam2.create_preview_configuration(
    main={"format": "RGB888", "size": (640, 480)}
)
picam2.configure(config)
picam2.start()

try:
    while True:
        # 프레임 캡처
        frame = picam2.capture_array()

        # 실시간 추론 (속도가 느리면 imgsz=416으로 낮춰보세요)
        results = model(frame, imgsz=640, verbose=False)

        # 바운딩 박스/라벨이 그려진 프레임 시각화
        annotated = results[0].plot()
        cv2.imshow("YOLO26 Pi Camera", annotated)

        # 'q' 키를 누르면 종료
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    cv2.destroyAllWindows()
    picam2.stop()
