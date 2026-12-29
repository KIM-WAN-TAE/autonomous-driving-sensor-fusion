#!/usr/bin/env python3
#-*-coding:utf-8-*-

import os
import time
import numpy as np
import cv2
import matplotlib.pyplot as plt
from math import sqrt, cos, sin
import rospy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from sensor_msgs.msg import PointCloud, PointCloud2, CompressedImage
from geometry_msgs.msg import Point32, Point
from macaron_6_svac.msg import object_info, objects_info
import sensor_msgs.point_cloud2 as pc2
from cv_bridge import CvBridge
from numpy import array,transpose,dot,cross
from math import acos,sin,cos
import lidar_camera_projection
import lidar_camera_calibration

import test_0411  #라이다 코드 불러옴...이거 나중에 수정될 부분임 
import moving_object_for_calib

from enum import Enum

# class ObjectEnum(Enum):
#     RED_CONE = 1
#     PERSON = 2
#     CAR = 3


class SubPose:
    def __init__(self) -> None:

        self.pose_sub = rospy.Subscriber('/current_pose', Point, self.pose_callback, queue_size=1)
        self.pose = Point()
        
    def pose_callback(self, pose):
        self.pose.x = pose.x
        self.pose.y = pose.y
        self.pose.z = pose.z

class Calibrater:
    def __init__(self) -> None:
        self.bridge = CvBridge()
        self.name = {'Person': 0, 'Red Cone':1, 'Car':2}
        self.point_cloud = np.array([])
        self.image = np.array([])
        self.cluster = []
        self.bbox = []
        
        cmap = plt.cm.get_cmap('hsv', 256)
        self.cmap = np.array([cmap(i) for i in range(256)])[:, :3] * 255

        self.lidar_processor = test_0411 .lidar_data()
        self.image_processor = moving_object_for_calib.Object_detection()

        self.sub_lidar = Subscriber("/velodyne_points", PointCloud2)
        self.sub_camera = Subscriber("/image_jpeg/compressed2", CompressedImage)

        # ## 추가 
        # self.localization_sub = rospy.Subscriber('/current_pose', Point, self.current_pose_callback, queue_size=1)
        # self.lidar_tm_pub=rospy.Publisher('lidar_tm',PointCloud,queue_size=1)

        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)

        self.sync = ApproximateTimeSynchronizer([self.sub_lidar, self.sub_camera], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.callback)
        self.before = []
        self.distance = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0

    def callback(self, lidar_msg, img_msg):
        print("callback")

        self.lidar_processor.lidar_callback(lidar_msg)   #이거 callback 함수를 따로 쓰자 지금 test0411꺼 쓰는거 같은데 

        ## 추가 및 수정
        #리스트로 되어있는 점들은 self.points라고 하고 np로 변환된걸 self.point_cloud라고 하겠음 
        #그래서 self.points를 가지고 tf2tm 시켜야됨
        # self.points, cluster_indexes = self.lidar_processor.object_update() #여기서 받을 때 리스트로 받음 
        # ## 추가 
        # #리스트로 point들어오기 때문에 넘파이로 바꾸는 부분 추가해 줘야함 
        # self.point_cloud = np.array(self.points, np.float32) 

        self.point_cloud, cluster_indexes = self.lidar_processor.object_update()  
        self.point_cloud = np.array(self.point_cloud, np.float32)   #np로 변환
        self.cluster = cluster_indexes

        self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        self.image_processor.put_image(self.image)
        self.image = cv2.resize(self.image, dsize = (640, 480))
        self.bbox = self.image_processor.bounding_box()
        
        is_data_none = self.point_cloud.size == 0 or self.image.size == 0 or len(self.cluster) == 0 or len(self.bbox) == 0

        # if not is_data_none:
        #     self.calibrate_lidar_camera()

    # ## 추가 
    # def current_pose_callback(self, msg):
    #     # msg에서 x, y, z 값을 추출합니다.
    #     self.x = msg.x
    #     self.y = msg.y
    #     self.heading = msg.z


    def calibrate_lidar_camera(self):

        calibrate_result = lidar_camera_calibration.link_cluster_to_bbox((self.point_cloud, self.cluster), (self.image, self.bbox))
        # print(calibrate_result)

        image = self.image

        label_center_radius = []
        for label, points in calibrate_result:
            center_point = np.average(points, axis=0)
            radius = np.max(np.linalg.norm(points[:, :2] - center_point[:2], axis=1))
            label_center_radius.append((label, center_point, radius))


        point_2d, _ = lidar_camera_projection.project_lidar_to_screen(self.point_cloud, image)
        for p in point_2d:
            cv2.circle(image, (int(np.round(p[0])), int(np.round(p[1]))), 1, color=(0, 255, 0), thickness=-1)

        for _, bbox in self.bbox:
            center_x, center_y, w, h = bbox
            start = (round(center_x - w/2), round(center_y - h/2))
            end = (round(start[0] + w), round(start[1] + h))
            cv2.rectangle(image, start, end, (0, 255, 0))
            # cv2.imshow("result", image)
            # cv2.waitKey(0)
        
        #print(image)
        #테스트 용 
        #print(label_center_radius)

        i = 0
        j = 0
        k = 0 
        num = 0
        present = []

        # print(f'label length: {len(label_center_radius)}')
        for label, center, radius in label_center_radius:
            if label == 'Person' or label == 'Car' or label == 'Red Cone':
                x = center[0]
                y = center[1]
                radius = radius            
                # 현재 항목과 중복된지 확인하기 위한 플래그
                is_duplicate = False
                # print(present)
                # 현재 항목이 이미 present 리스트에 있는지 확인
                for item in present:
                    #print(f'item[0]: {float(item[0])} float(x): {float(x)} item[1]: {float(item[1])} float(y): {float(y)}')
                    if (float(item[5]) == float(x)) and (float(item[6]) == float(y)):
                        is_duplicate = True
                        break
                
                # 중복된 항목이 아니라면 present 리스트에 추가
                if not is_duplicate:
                    #print(is_duplicate)

                    # unique_label = label + str(i)
                    #print(unique_label)
                    if label == 'Person':
                        i += 1
                        num = i
                    elif label == 'Car':
                        j += 1
                        num = j
                    elif label == "Red Cone":
                        k += 1
                        num = k

                    gx, gy = self.tf2tm(x, y, self.current_x, self.current_y, self.heading)


                    item = [gx, gy, self.name[label], num, radius, x, y]
                    
                    present.append(item)
                    #print(present)
                    
        
        return present   # 중복이 제거된 항목으로 present를 return 시킴
        # self.moving_object_detect()

    def pose_get(self, pose):
        self.current_x = pose.x
        self.current_y = pose.y
        self.heading = pose.z
        # print(f'x: {self.current_x}    y: {self.current_y}    heading: {self.heading}')

    #두 점 간의 유클리드 거리를 계산하는 함수
    def euclidean_distance(self, x1, y1, x2, y2):
        return sqrt((x2 - x1)**2 + (y2 - y1)**2)

    # 동적 장애물 판단
    def moving_object_detect(self):
        after = self.calibrate_lidar_camera()
        print(after)
        if self.before == []:
            self.before = after
            pass
        elif after == []:
            # self.before = after
            pass
        else:
            object_info_temp = object_info()
            for i in range(len(self.before)):
                # for j in range(len(after)):
                #     # print(self.before)
                #     distance = [] 
                #     x = self.euclidean_distance((self.before[i][0]), (self.before[i][1]), (after[j][0]), (after[j][1]))
                #     distance.append(x)
                #     #print(distance)  
                #     #print(distance.index(min(distance)))
                #     #print(len(after))
                    
                # min_distance_index = distance.index(min(distance))
                # after[min_distance_index][2] = self.before[i][2]
                min_distance = float('inf')  # 초기값 설정
                min_distance_index = None
                for j in range(len(after)):
                    distance = self.euclidean_distance(self.before[i][0], self.before[i][1], after[j][0], after[j][1])
                    if distance >= 0.001 and distance < min_distance:  # 최소 거리가 0.001 이상인 경우에만 고려
                        min_distance = distance
                        min_distance_index = j

            if min_distance_index is not None:
                after[min_distance_index][2] = self.before[i][2]    
            self.before = after
            
           
           
            objects_info_publish = objects_info()
            # 반복문 안에서
            ##########
            for i in after:
                object_info_temp = object_info()
                object_info_temp.label = i[2]
                object_info_temp.number = i[3]




                point_temp = Point32()
                point_temp.x = i[0]
                point_temp.y = i[1]
                point_temp.z = 0
                object_info_temp.center_point = point_temp

                lidar_point_temp = Point32()
                lidar_point_temp.x = i[5]
                lidar_point_temp.y = i[6]
                lidar_point_temp.z = 0
                object_info_temp.lidar_point = lidar_point_temp

                object_info_temp.radius = i[4]
                objects_info_publish.info.append(object_info_temp)
            ###########
            # print(f'{after}')
            # print("asdf:",objects_info_publish)
            # print('===================')
            self.pub_label_center_radius.publish(objects_info_publish)

    def tf2tm(self,obs_x,obs_y,x,y,heading): #x,y,heading는 글로벌 좌표계기준 라이다 좌표랑 헤딩값 각도 

        T = [[cos(heading), -1*sin(heading), x], \
                [sin(heading),  cos(heading), y], \
                [      0     ,      0       , 1]] 
        
        obs_tm = dot(T,transpose([obs_x+1.11, obs_y, 1])) # point[0] -> 객체를 subscribe할 수 없음 오류
        gx = obs_tm[0]
        gy = obs_tm[1]
        return gx, gy



        
    # ## 추가 
    # def tf2tm(self,no_z_points,x,y,heading): #x,y,heading는 글로벌 좌표계기준 라이다 좌표랑 헤딩값 각도 
    #     no_z_points = [[p.x, p.y, 0] for p in self.points] 
    #     x = self.x
    #     y = self.y
    #     heading = self.heading

    #     obs_tm=np.empty((1,3))

    #     T = [[cos(heading), -1*sin(heading), x], \
    #             [sin(heading),  cos(heading), y], \
    #             [      0     ,      0       , 1]] 
        
    #     for point in no_z_points:
    #         obs_tm = np.append(obs_tm,[dot(T,transpose([point[0]+1.11, point[1],1]))],axis=0) 
            
    #     obs_tm[:,2]=0
    #     obs_tm=obs_tm[1:]

    #     transformed_cloud = PointCloud()
    #     transformed_cloud.header.frame_id = 'velodyne'
    #     transformed_cloud.header.stamp = rospy.Time.now()

    #     for point in obs_tm:
    #         transformed_cloud.points.append(Point32(x=point[0], y=point[1], z=0))

    #     self.lidar_tm_pub.publish(transformed_cloud)
    



if __name__ == "__main__":
    rospy.init_node("calibrater", anonymous=True)
    sp = SubPose()
    calibrater = Calibrater()
    rate = rospy.Rate(10)

    frames = []

    while not rospy.is_shutdown():
            # print("rate : ")
            # print(int((time.time() - start_rate)*1000))
            # print("(ms), ")
        calibrater.pose_get(sp.pose)
        is_data_none = calibrater.point_cloud.size == 0 or calibrater.image.size == 0 or len(calibrater.cluster) == 0 or len(calibrater.bbox) == 0

        if not is_data_none:
            calibrater.moving_object_detect()
                # frames.append(img)

        rate.sleep()
    
    # out = cv2.VideoWriter("/home/seyeon/result.mp4", cv2.VideoWriter_fourcc(*'mp4v'), 10, (frames[0].shape[1], frames[0].shape[0]))

    # for frame in frames:
    #     out.write(frame)
    # out.release()

    cv2.destroyAllWindows()

        # present_set = set()  # 중복을 제거하기 위한 세트(set)
        # for label, center, radius in label_center_radius:
        #     if label == 'Person' or label == 'Car':
        #         x = center[0]
        #         y = center[1]
        #         radius = radius            
                
        #         # 현재 항목을 문자열로 변환하여 세트에 추가
        #         item_key = f"{x},{y},{radius}"
                
        #         # 중복을 제거하기 위해 세트에 추가, 이미 있는 경우 아무런 동작도 하지 않음
        #         present_set.add(item_key)
        # print(present_set)    
        # #세트에 있는 각 요소를 다시 리스트에 추가
        # for item_key in present_set:
        #     x, y, radius = item_key.split(',')
        #     unique_label = label + str(i)
        #     i += 1
        #     item = [float(x), float(y), unique_label, float(radius)]
        #     present.append(item)
        # print(present)