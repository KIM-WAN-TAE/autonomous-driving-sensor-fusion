#!/usr/bin/env python3
# -- coding: utf-8 --
import rospy
import torch
import cv2
import numpy as np
import time
import os, sys
from macaron_6_svac.msg import Traffic, obj_info
from morai_msgs.msg import GPSMessage
import numpy as np
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
import torchvision.transforms as transforms
from macaron_6_svac.msg import camera_info, bbox
from deep_sort_realtime.deepsort_tracker import DeepSort

class Object_detection():
    def __init__(self):
        self.img_flag = True
        self.bridge = CvBridge()
        self.sub_img = rospy.Subscriber('/image_jpeg/compressed', CompressedImage, self.img_callback1, queue_size=1)

        # ROI 좌표 (왼쪽 위와 오른쪽 아래)
        self.roi_coordinates = ((0, 0), (1980, 300))
        self.img = None
        self.confidence_limit = 0.3
        self.label = None
        self.obj_data = bbox()
        self.obj_data2 = camera_info()

        # 학습된 weight 경로
        self.model = YOLO("/home/sungminhong/catkin_ws/src/macaron_6_svac/pt/04_29.pt")

        self.record = False
        self.out = None
        self.tracker = DeepSort(max_age=10)
        self.d = dict()
        self.d = {'0':'Traffic Cone', '1':'Person' ,'2' : 'Vehicle'}

    def img_callback1(self, img):
        if self.img_flag:
            self.img_flag = False
            
        now_time = img.header.stamp.secs + img.header.stamp.nsecs / 1000000000
        real_time = time.time()

        try:
            # Convert Image to OpenCV Format (Compressed Image Message to CV2)
            self.img = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        except CvBridgeError as e:
            print(e)

    def bounding_box(self):
        if self.img is None:
            return
        img = self.img
        img = cv2.resize(img, (640, 480))
        input = img.copy()
        input = cv2.cvtColor(input, cv2.COLOR_BGR2RGB)
        input = input.astype(np.float32)
        input /= 255.0
        input = torch.tensor(input).permute(2, 0, 1)
        input = torch.unsqueeze(input, dim=0)
        self.model.to('cuda')
        results = self.model(input, verbose=False)
        boxes = results[0].boxes.cpu().numpy().data

        camera_info = []
        track_results = []
        label_index = None
        for box in boxes:
            left = int(box[0])
            top = int(box[1])
            right = int(box[2])
            bottom = int(box[3])
            label = results[0].names[int(box[5])]
            label_index = int(box[5])
            self.label = label
            w, h = right - left, bottom - top
            track_results.append([[left, top, w, h], int(box[4]), label_index])
        tracks = self.tracker.update_tracks(track_results, frame=img)

        if label_index is not None:
            for track in tracks:
                if not track.is_confirmed():
                    continue

                track_id = track.track_id
                ltrb = track.to_ltrb()
                label = self.d[str(label_index)]
                self.trafficlight_info = label
                ltrb = track.to_ltrb()

                xmin, ymin, xmax, ymax = int(ltrb[0]), int(ltrb[1]), int(ltrb[2]), int(ltrb[3])
                cv2.rectangle(img, (xmin, ymin), (xmax, ymax), (0, 255, 0), 2)
                cv2.putText(img, label + ' : ' + str(track_id), (xmin + 5, ymin - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

        cv2.imshow("detect_image", img)

        # Write frame to video
        if self.record:
            self.out.write(img)

    def start_record(self, output_path, fps, size):
        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        self.out = cv2.VideoWriter(output_path, fourcc, fps, size)

    def stop_record(self):
        if self.out is not None:
            self.out.release()
            self.out = None

def main():
    rospy.init_node("object_detection")
    Ob = Object_detection()
    start_rate = time.time()  # 시간 스템프

    # Start recording
    output_path = 'output.avi'
    fps = 25
    size = (640, 480)
    Ob.start_record(output_path, fps, size)

    while not rospy.is_shutdown():
        diff = time.time() - start_rate
        start_rate = time.time()

        if not Ob.img_flag:
            Ob.bounding_box()

        if cv2.waitKey(1) == ord('q'):
            break

    # Stop recording
    Ob.stop_record()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
