import cv2
import numpy as np
from ISR.models import RDN
import torch
from torchvision import transforms
from ultralytics import YOLO

model = YOLO("/home/macaron/catkin_ws/src/macaron_6_svac/pt/3class.pt")
video_capture = cv2.VideoCapture('data/input/test_videos/sample_video.mp4')
rdn = RDN(weights='psnr-small')

while video_capture.isOpened():
    ret, frame = video_capture.read()
    if not ret:
        break
    frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    sr_frame = rdn.predict(frame_rgb)
    resized_img = cv2.resize(sr_frame, (640, 480))
    test_img = resized_img.copy()
    test_img = cv2.cvtColor(test_img, cv2.COLOR_RGB2BGR)
    test_img = test_img.astype(np.float32)
    test_img /= 255.0
    test_img = torch.tensor(test_img).permute(2, 0, 1)
    test_img = torch.unsqueeze(test_img, dim=0)
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    model.to(device)
    test_img = test_img.to(device)
    result = model(test_img)
    plots = result.xyxy[0].render()
    cv2.imshow("detection", plots)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

video_capture.release()
cv2.destroyAllWindows()
