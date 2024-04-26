#!/usr/bin/env python
# -- coding: utf-8 --
import rospy
import torch
import cv2
import numpy as np
import time
import os, sys
from std_msgs.msg import String
from macaron_6_svac.msg import Traffic, obj_info
from morai_msgs.msg import GPSMessage
import numpy as np
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO
# from TrafficLightDetector import TrafficLightDetector
import torchvision.transforms as transforms



# model.to(DEVICE)

class tadex_trafficLight:
    def __init__(self):
        self.bridge = CvBridge()
        self.img_flag = False
        self.close_crosswalk_cnt = 0
        self.close_crosswalk_cnt_thres = 5
        self.img = None
        self.far_crosswalk_cnt = 0
        self.far_crosswalk_cnt_thres = 2
        self.trafficlight_info = None
        self.trafficlight_info_nodetect = 0
        self.trafficlight_info_bool = False
        self.trafficlight_info_nodetect_thres = 10
        self.path_info = None
        self.t = 0
        self.sub_img = rospy.Subscriber('/image_jpeg/compressed', CompressedImage, self.img_callback1, queue_size=1)
        # self.sub_img = rospy.Subscriber('/image_jpeg/compressed2', CompressedImage, self.img_callback1, queue_size=1)

        WEIGHT_PATH = '/home/macaron/catkin_ws/src/macaron_6_svac/pt/traffic_04_17.pt'
        self.model = YOLO(WEIGHT_PATH)
        self.model.to('cuda')
        
        # DEVICE = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        
    def img_callback1(self, img):
        if not self.img_flag:
            try:
                # Convert Image to OpenCV Format (Compressed Image Message to CV2)
                self.t = time.time()
                self.img = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")
                self.img_flag = True
            except CvBridgeError as e:
                print(e)

    def process_img(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur_frame = cv2.bilateralFilter(gray, d=3, sigmaColor=10, sigmaSpace=5)
        thresh = cv2.threshold(blur_frame, 200, 255, cv2.THRESH_BINARY)[1]
        return thresh

    def roi(self, frame, thresh, distance=True):
        close_mask = np.zeros_like(thresh)
        ignore_mask = 255
        height, width = frame.shape[:2]
        
        if distance:
            close_bottom_left = [0, height]
            close_top_left = [0, height * 0.7]
            close_bottom_right = [width, height]
            close_top_right = [width, height * 0.7]
            
            close_vertice = np.array([[close_bottom_left, close_top_left,
                                    close_top_right, close_bottom_right]], dtype=np.int32)
            
            cv2.fillPoly(close_mask, close_vertice, ignore_mask)
            close_masked_img = cv2.bitwise_and(thresh, close_mask)
            
            return close_masked_img, close_vertice

    def find_contour(self, roi_img, min_area=1300):
        contours, _ = cv2.findContours(roi_img.copy(), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        crosswalk_contours = []
        for contour in contours:
            area = cv2.contourArea(contour)
            perimeter = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.03 * perimeter, True)
            if len(approx) == 4 and min_area < area:
                crosswalk_contours.append(contour)
                
        return crosswalk_contours    
       
    def close_detect_crosswalk(self):
        frame = self.img
        thresh = self.process_img(frame)
        region_interest, close_vertice = self.roi(frame, thresh, distance=True)
        crosswalk_contours = self.find_contour(region_interest)
        
        cv2.putText(frame, "Region of Close Crosswalk", close_vertice[0][1], cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2)
        cv2.line(frame, close_vertice[0][0], close_vertice[0][1], (255, 0, 0), 2)
        cv2.line(frame, close_vertice[0][1], close_vertice[0][2], (255, 0, 0), 2)
        cv2.line(frame, close_vertice[0][2], close_vertice[0][3], (255, 0, 0), 2)
        cv2.line(frame, close_vertice[0][3], close_vertice[0][0], (255, 0, 0), 2)

        cv2.drawContours(frame, crosswalk_contours, 0, (0, 255, 0), 2)
        if len(crosswalk_contours) > 5:
            print(f'가까이 있는 횡단보도 발견!!')
            return True
        else:
            return False
    
    def interpolated(self, frame):
        kernel = np.ones((3, 3), np.uint8)
        morph = cv2.morphologyEx(frame, cv2.MORPH_OPEN, kernel)
        kernel = np.ones((5, 5), np.uint8)
        morph = cv2.morphologyEx(morph, cv2.MORPH_CLOSE, kernel)
        return morph

    def persp_transform(self, frame):
        height, width = frame.shape[:2]
        
        # 720x1280x3 일때
        original_bottom_left = [460, 460]
        original_top_left = [530, 400]
        original_bottom_right = [840, 460]
        original_top_right = [770, 400]
        

        # 480x640x3 일때
        scale_width = 640 / 1280
        scale_height = 480 / 720

        bottom_left = [int(original_bottom_left[0] * scale_width), int(original_bottom_left[1] * scale_height)]
        top_left = [int(original_top_left[0] * scale_width), int(original_top_left[1] * scale_height)]
        bottom_right = [int(original_bottom_right[0] * scale_width), int(original_bottom_right[1] * scale_height)]
        top_right = [int(original_top_right[0] * scale_width), int(original_top_right[1] * scale_height)]

        # # bird eye view 선 그리기
        # cv2.line(frame, tuple(bottom_left), tuple(top_left), (0, 255, 0), 3)
        # cv2.line(frame, tuple(bottom_left), tuple(bottom_right), (0, 255, 0), 3)
        # cv2.line(frame, tuple(bottom_right), tuple(top_right), (0, 255, 0), 3)
        # cv2.line(frame, tuple(top_right), tuple(top_left), (0, 255, 0), 3)

        src_points = np.float32([bottom_left, top_left, bottom_right, top_right]) # 좌/하단, 좌/상단, 우/하단, 우/상단
        dst_points = np.float32([[0, height], [0, 0], [width, height], [width, 0]])
        
        matrix = cv2.getPerspectiveTransform(src_points, dst_points)
        
        # 원근 변환 적용
        warped = cv2.warpPerspective(frame, matrix, (width, height))
        return warped

    def far_detect_crosswalk(self):
        frame = self.img
        processed_frame = self.process_img(frame)
        persp_frame = self.persp_transform(processed_frame)
        interpolated_frame = self.interpolated(persp_frame)
        far_crosswalks_contours = self.find_contour(interpolated_frame)
        
        cv2.imshow('persp_frame', persp_frame)
        
        print(len(far_crosswalks_contours))
        if len(far_crosswalks_contours) > 3:
            return True
        else:
            return False

    def run(self):
        label = ''
        start_time = time.time()
        # frame = self.img.copy()
        # img = cv2.resize(frame, (480,480))
        
        # results = self.model(img)
        # # detect_traffic = model(img, conf=0.6, verbose=False)
        # boxes = results[0].boxes.cpu().numpy().data
        # ROI 설정
        img = self.img
        #print(img)    
        img = cv2.resize(img, (640,480))

        self.img = img
        img1 = img.copy()
        #cv2.imshow("detect_imagesda",img1)
        img1 = cv2.cvtColor(img1, cv2.COLOR_BGR2RGB)

        img1 = img1.astype(np.float32)

        #print(img1)
        
        img1 /=255.0
        img1 = torch.tensor(img1).permute(2,0,1)
        img1 = torch.unsqueeze(img1, dim = 0)
        #print(img1)
        # img1 = img1.astype(np.uint8)
        self.model.to('cuda')
        results = self.model(img1, verbose = False)
        boxes = results[0].boxes.cpu().numpy().data
        index = 3
        max_list = []
        if len(boxes) != 0:
            max_tuple = boxes[0]
            max_value = boxes[0][index]
        # 각 튜플의 지정된 인덱스 값을 비교하여 가장 작은 값을 가진 튜플을 찾습니다.
            for element in boxes:
                current_value = element[index]
                if current_value > max_value:
                    max_value = current_value
                    max_tuple = element
            max_list.append(max_tuple)
                

        print(max_list)
        # boxes[:,3]
        print(f"time : {time.time() - start_time}")
        for box in max_list:
            if int(box[3]) <= 240:
                if int(box[4]) >0.5:
                    left = int(box[0])
                    top = int(box[1]) 
                    right = int(box[2])
                    bottom = int(box[3])
                    label_index = int(box[5])
                    label = results[0].names[label_index]
                    self.trafficlight_info = label
                    cv2.putText(img, label, (15, 70), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 0), 2)
                    cv2.rectangle(img, (left, bottom), (right, top), (0, 255, 0), 2)
        # min_list를 빈 리스트로 초기화합니다.
        # min_list = []

        # # 각 튜플의 지정된 인덱스 값을 비교하여 가장 작은 값을 가진 튜플을 찾습니다.
        # for element in boxes:
        #     current_value = element[index]
        #     if current_value < min_value:
        #         min_value = current_value
        #         min_tuple = element
                
        # # min_tuple을 min_list에 추가합니다.
        # min_list.append(min_tuple)

        # # min_list를 출력합니다.
        # print(min_list)

        # # min_tuple에 대한 정보가 필요한 경우 해당 요소를 선택하거나 조작할 수 있습니다.
        # print(min_tuple)  # min_tuple을 그대로 출력합니다.

        # # 코드는 주어진 `min_tuple`을 활용하는 과정입니다.
        # # 원하는 경우 min_tuple의 속성을 추출하고 출력하거나 활용할 수 있습니다.
        # # 예를 들어:
        # # 원하는 속성(예: min_tuple의 특정 인덱스) 출력
        # print(f"Index 3 value of min_tuple: {min_tuple[3]}")

        # # `min_list`에서 가져온 `box`를 기준으로 이미지에 정보를 추가하는 부분입니다.
        # for box in min_list:
        #     # 조건에 따라 원하는 작업 수행 (이미지 처리 및 라벨 추가)
        #     if int(box[3]) <= 240:
        #         left = int(box[0])
        #         top = int(box[1])
        #         right = int(box[2])
        #         bottom = int(box[3])
        #         label_index = int(box[5])
        #         label = results[0].names[label_index]
        #         self.trafficlight_info = label
        #         # 이미지에 텍스트 추가
        #         cv2.putText(img, label, (15, 70), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 0), 2)
        #         # 이미지에 사각형 그리기
        #         cv2.rectangle(img, (left, bottom), (right, top), (0, 255, 0), 2)



        # for detect_traffic_info in detect_traffic:
        #     self.trafficlight_info = None
        #     for box in detect_traffic_info.boxes:
        #         label_index = int(box.cls)
        #         self.trafficlight_info = model.names[label_index] 

            if self.trafficlight_info == None:
                self.trafficlight_info_bool = False
                self.trafficlight_info_nodetect += 1
            else: 
                self.trafficlight_info_bool = True

        if self.close_detect_crosswalk():
            self.close_crosswalk_cnt += 1
        elif self.far_detect_crosswalk():
            self.far_crosswalk_cnt += 1

        if self.trafficlight_info_bool:
            self.trafficlight_info_nodetect = 0
            if self.trafficlight_info == 'Stop':
                if self.far_crosswalk_cnt >= self.far_crosswalk_cnt_thres:
                    self.path_info = "go"
                elif self.close_crosswalk_cnt >= self.close_crosswalk_cnt_thres:
                    self.path_info = "stop"
                elif self.close_crosswalk_cnt <= self.close_crosswalk_cnt_thres and self.far_crosswalk_cnt < self.far_crosswalk_cnt_thres:
                    self.path_info = "go"

            elif self.trafficlight_info in 'Go':
                self.path_info = "go"

        elif self.trafficlight_info_bool == False and self.trafficlight_info_nodetect >= self.trafficlight_info_nodetect_thres:
            self.close_crosswalk_cnt = 0
            self.far_crosswalk_cnt = 0
            self.path_info = "No Traffic Light"
        
        cv2.imshow("detect_image",img)
        print(f'Far Crosswalk {self.far_crosswalk_cnt}')
        print(f'PATH INFO : {self.path_info}')
        #print('DEVICE', DEVICE)




def main():
    rospy.init_node("object_detection")
    traffic = tadex_trafficLight()
    

    while not rospy.is_shutdown():

        if traffic.img_flag:
            traffic.run()
            traffic.img_flag = False
        
        if cv2.waitKey(1) == ord('q'):
            break
    
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()