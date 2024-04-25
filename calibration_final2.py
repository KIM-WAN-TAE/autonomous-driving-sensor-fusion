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
from morai_msgs.msg import GPSMessage ##############
from sensor_msgs.msg import Imu

from tf.transformations import euler_from_quaternion
from pyproj import Transformer, CRS

proj_UTMK = CRS(init='epsg:5179')
proj_WGS84 = CRS(init='epsg:4326')


class Calibrater:
    def __init__(self) -> None:
        self.bridge = CvBridge()
        self.name ={'Traffic Cone': 0, 'Person':1, 'Vehicle':2}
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
        
        self.sub_tm = Subscriber("/gps", GPSMessage)
        self.sub_imu = Subscriber('/imu', Imu)
        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)
        
        #people_points, vehicle_points 보내줌       
        self.people_points_pub = rospy.Publisher('People_points', PointCloud, queue_size=1)
        self.vehicle_points_pub = rospy.Publisher('Vehicle_points', PointCloud, queue_size=1)
        

        self.sync = ApproximateTimeSynchronizer([self.sub_lidar, self.sub_camera, self.sub_tm, self.sub_imu], queue_size=10, slop=1)
        self.sync.registerCallback(self.callback)
        
        self.before = []
        self.distance = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0
    
    def pose_callback(self, fix):
        lon = fix.longitude
        lat = fix.latitude
        # x, y = transform(proj_WGS84, proj_UTMK, lon, lat)
        transformer = Transformer.from_crs(proj_WGS84, proj_UTMK)
        x,y = transformer.transform(lon,lat)
        return x,y
    
    def IMU_callback(self, imu):
        quaternion = (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        roll, pitch, yaw = euler_from_quaternion(quaternion)
        if yaw < 0:
            yaw += 2*np.pi
        return yaw

    def callback(self, lidar_msg, img_msg, tm_msg, imu):
        print("callback")

        self.lidar_processor.lidar_callback(lidar_msg)  
        self.current_x, self.current_y = self.pose_callback(tm_msg)
        self.heading = self.IMU_callback(imu)

        self.point_cloud, cluster_indexes, self.people, self.vehicle = self.lidar_processor.object_update()  
        self.point_cloud = np.array(self.point_cloud, np.float32)   #np로 변환
        self.cluster = cluster_indexes

        self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        self.image_processor.put_image(self.image)
        self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))   #cv2.resize(self.image, dsize = (640, 480) 원래 이거 였는데 오류있어보임 04.24기준
        self.bbox = self.image_processor.bounding_box()
        try:    
            is_data_none = self.point_cloud.size == 0 or self.image.size == 0 or len(self.cluster) == 0 or len(self.bbox) == 0
        except:
            pass


    def calibrate_lidar_camera(self):
        s = time.time()
        calibrate_result = lidar_camera_calibration.link_cluster_to_bbox((self.point_cloud, self.cluster), (self.image, self.bbox))
        # print(calibrate_result)

        image = self.image

        label_center_radius = []
        for label, points in calibrate_result:
            center_point = np.average(points, axis=0)
            radius = np.max(np.linalg.norm(points[:, :2] - center_point[:2], axis=1))
            label_center_radius.append((label, center_point, radius))


        point_2d, _ = lidar_camera_projection.project_lidar_to_screen(self.point_cloud, image)

        i = 0
        j = 0
        k = 0 
        num = 0
        present = []
        # print(f'label length: {len(label_center_radius)}')
        for label, center, radius in label_center_radius:
            # if label == 'Person' or label == 'Vehicle' or label == 'Traffic Cone'
            if label == 'Person':
                x = center[0]
                y = center[1]
                radius = radius            
                # 현재 항목과 중복된지 확인하기 위한 플래그
                is_duplicate = False
                # print(present)
                # 현재 항목이 이미 present 리스트에 있는지 확인
                for item in present:
                    #print(f'item[0]: {float(item[5])} float(x): {float(x)} item[1]: {float(item[6])} float(y): {float(y)}')
                    if (float(item[5]) == float(x)) and (float(item[6]) == float(y)):
                        is_duplicate = True
                        break
                
                # 중복된 항목이 아니라면 present 리스트에 추가
                if not is_duplicate:
                    if label == 'Person':
                        i += 1
                        num = i
                    gx, gy = self.tf2tm(x, y, self.current_x, self.current_y, self.heading)


                    item = [gx, gy, self.name[label], num, radius, x, y, 0]
                    
                    present.append(item)

        print(len(present))   

                    
        #print(present)
        return present   # 중복이 제거된 항목으로 present를 return 시킴
    
    def pose_get(self, pose):
        self.current_x = pose.x
        self.current_y = pose.y
        self.heading = pose.z

    #두 점 간의 유클리드 거리를 계산하는 함수
    def euclidean_distance(self, x1, y1, x2, y2):
        return sqrt((x2 - x1)**2 + (y2 - y1)**2)

    # 동적 장애물 판단
    def moving_object_detect(self):
        after = self.calibrate_lidar_camera()
        if self.before == []:
            self.before = after
            pass
        elif after == []:
            pass
        else:
            object_info_temp = object_info()
            for i in range(len(self.before)):
                min_distance = float('inf')  
                min_distance_index = None
                for j in range(len(after)):
                    distance = self.euclidean_distance(self.before[i][0], self.before[i][1], after[j][0], after[j][1])
                    if distance >= 0 and distance < min_distance:  
                        min_distance = distance
                        min_distance_index = j
                
                if min_distance_index is not None:
                    if distance < 0.3:
                        after[min_distance_index][2] = self.before[i][2]  
                        after[min_distance_index][3] = self.before[i][3] 
                        after[min_distance_index][7] = 0
                    else:
                        after[min_distance_index][2] = self.before[i][2]  
                        after[min_distance_index][3] = self.before[i][3] 
                        after[min_distance_index][7] = 1


            self.before = after
            print(after)
            print(f'{self.current_x} {self.current_y} {self.heading}')
            print('###################')
                    
           
           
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

    #라이다에서 people(사람)와 vehicle(자건거 탄사람, 차)점을 보냄 
    def show_lidar(self): 
        people = self.people
        vehicle =self.vehicle

        self.people_points = PointCloud()
        if people is not None:
            for i in people:
                point = Point32()
                point.x = i[0]
                point.y = i[1]
                point.z = i[2]
                self.people_points.points.append(point)
        self.people_points.header.frame_id = 'velodyne' 
        self.people_points_pub.publish(self.people_points)

        self.vehicle_points = PointCloud()
        if vehicle is not None:
            for i in vehicle:
                point = Point32()
                point.x = i[0]
                point.y = i[1]
                point.z = i[2]

                self.vehicle_points.points.append(point)
        self.vehicle_points.header.frame_id = 'velodyne' 
        self.vehicle_points_pub.publish(self.vehicle_points)




if __name__ == "__main__":
    rospy.init_node("calibrater", anonymous=True)
    calibrater = Calibrater()
    rate = rospy.Rate(10)

    frames = []

    while not rospy.is_shutdown():

        calibrater.point_cloud = np.array(calibrater.point_cloud, np.float32)
        is_data_none = calibrater.point_cloud.size == 0 or calibrater.image.size == 0 or len(calibrater.cluster) == 0 or len(calibrater.bbox) == 0

        if not is_data_none:
            calibrater.moving_object_detect()

        rate.sleep()


    cv2.destroyAllWindows()
