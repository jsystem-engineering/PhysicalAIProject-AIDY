import torch
torch.set_num_threads(1)

from ultralytics import YOLO
import numpy as np

print("loading model")
model = YOLO("yolov8n.pt")

print("creating image")
img = np.zeros((320,320,3), dtype=np.uint8)

print("running inference")
results = model.predict(
    source=img,
    imgsz=320,
    device="cpu",
    verbose=False
)

print("done")
