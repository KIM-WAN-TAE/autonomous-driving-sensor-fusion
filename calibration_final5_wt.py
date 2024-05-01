#!/usr/bin/env python3
#-*-coding:utf-8-*-

##04.27 캘브 코드 수정
# Readme 
import os
import time
import numpy as np
import cv2
import matplotlib.pyplot as plt
from math import sqrt, cos, sin
import rospy
from scipy.interpolate import interp1d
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
import lidar_to_calibration #라이다 코드 불러옴...이거 나중에 수정될 부분임 
import moving_object_for_calib
from enum import Enum
from morai_msgs.msg import GPSMessage
from sensor_msgs.msg import Imu
from collections import deque
from sklearn.neighbors import NearestNeighbors
from tf.transformations import euler_from_quaternion
from pyproj import Transformer, CRS
import math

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

        self.lidar_processor = lidar_to_calibration.lidar_data()
        self.image_processor = moving_object_for_calib.Object_detection()

        self.laser_sub = rospy.Subscriber('/velodyne_points', PointCloud2, self.lidar_callback, queue_size = 1)
        self.sub_gps = rospy.Subscriber('/gps', GPSMessage, self.pose_callback, queue_size=1)
        self.sub_imu = rospy.Subscriber('/imu', Imu, self.IMU_callback, queue_size=1)
        self.sub_camera = rospy.Subscriber("/image_jpeg/compressed", CompressedImage, self.img_callback, queue_size = 1)

        self.lidar_flag = False        # i=0
        # j = 0
        # k = 0 
        # num = 0
        # present = []
        # for label, center, radius in label_center_radius:
        #     if label == 'Person' or label == 'Vehicle' : # or label == 'Traffic Cone':
        #         x = center[0]
        #         y = center[1]
        # i=0
        # j = 0
        # k = 0 
        # num = 0
        # present = []
        # for label, center, radius in label_center_radius:
        #     if label == 'Person' or label == 'Vehicle' : # or label == 'Traffic Cone':
        #         x = center[0]
        #         y = center[1]
        #         radius = radius            
                
        self.imu_flag = False
        self.pose_flag = False
        self.img_flag = False
        self.pub_label_center_radius = None
        self.v_points = []
        self.people = []
        self.vehicle = []

        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)
        self.people_points_pub = rospy.Publisher('People_points', PointCloud, queue_size=1)
        self.vehicle_points_pub = rospy.Publisher('Vehicle_points', PointCloud, queue_size=1)
        
        self.v_local_points_pub = rospy.Publisher('V_local_points', PointCloud, queue_size=1)
        self.v_gpoints_pub = rospy.Publisher('V_global_points', PointCloud, queue_size=1)

        self.before = []
        self.distance = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0

        queue_size = 50
        self.gps_queue = deque(maxlen=queue_size)
        self.lidar_queue = deque(maxlen=queue_size)
        self.image_queue = deque(maxlen=queue_size)
        self.imu_queue = deque(maxlen=queue_size)

        self.GPS_array = []
        self.lidar_array = []
        self.image_array = []
        self.imu_array = []

    def img_callback(self, img_msg):
        # self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        # self.image_processor.put_image(self.image)
        # self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))
        self.img_flag = True
        # self.bbox = self.image_processor.bounding_box()
        self.image_queue.append([img_msg.header.stamp.to_sec(), img_msg])

    def pose_callback(self, fix):
        # lon = fix.longitude
        # lat = fix.latitude
        # transformer = Transformer.from_crs(proj_WGS84, proj_UTMK)
        # x,y = transformer.transform(lon,lat)
        # self.current_x, self.current_y = x,y 
        self.pose_flag = True
        self.gps_queue.append([fix.header.stamp.to_sec(), fix])

    def IMU_callback(self, imu):
        # quaternion = (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        # roll, pitch, yaw = euler_from_quaternion(quaternion)
        # if yaw < 0:
        #     yaw += 2*np.pi
        # self.heading = yaw
        self.imu_flag = True
        self.imu_queue.append([imu.header.stamp.to_sec(), imu])

    def lidar_callback(self, lidar):
        self.lidar_processor.lidar_callback(lidar)
        # self.point_cloud, cluster_indexes, self.people, self.vehicle = self.lidar_processor.object_update()
        # self.point_cloud = np.array(self.point_cloud, np.float32)
        # self.cluster = cluster_indexes
        self.lidar_flag = True
        self.lidar_queue.append([lidar.header.stamp.to_sec(), lidar])

    def sync_data(self):
        if (len(self.gps_queue) == 0 or len(self.lidar_queue) == 0 or len(self.image_queue) == 0 or len(self.imu_queue) == 0):
            # 하나라도 비어있는 배열이 있는 경우
            return

        # 데이터 동기화
        gps_max, lidar_max, image_max, imu_max = self.gps_queue[-1], self.lidar_queue[-1], self.image_queue[-1], self.imu_queue[-1]
        min_time = max(gps_max[0], lidar_max[0], image_max[0], imu_max[0])
        # max_time = max(gps_max[0], lidar_max[0], image_max[0], imu_max[0])

        # min_time = (min_time + max_time) / 2


        diff = 999
        gps_value = None
        while (len(self.gps_queue) != 0):
            gps_value = self.gps_queue.pop()
            diff_temp = abs(min_time - gps_value[0])
            if (diff_temp < diff):
                diff = diff_temp
            else:
                self.gps_queue.clear()
                break
        
        diff = 999
        lidar_value = None
        while (len(self.lidar_queue) != 0): 
            lidar_value = self.lidar_queue.pop()
            diff_temp = abs(min_time - lidar_value[0])
            if (diff_temp < diff):
                diff = diff_temp
            else:
                self.lidar_queue.clear()
                break

        diff = 999
        image_value = None
        while (len(self.image_queue) != 0):
            image_value = self.image_queue.pop()
            diff_temp = abs(min_time - image_value[0])
            if (diff_temp < diff):
                diff = diff_temp
            else:
                self.image_queue.clear()
                break
        
        diff = 999
        imu_value = None
        while (len(self.imu_queue) != 0):
            imu_value = self.imu_queue.pop()
            diff_temp = abs(min_time - imu_value[0])
            if (diff_temp < diff):
                diff = diff_temp
            else:
                self.imu_queue.clear()
                break
        
        fix = gps_value[1]
        lon = fix.longitude
        lat = fix.latitude
        transformer = Transformer.from_crs(proj_WGS84, proj_UTMK)
        x,y = transformer.transform(lon,lat)
        self.current_x, self.current_y = x,y 

        self.lidar_processor.lidar_callback(lidar_value[1])
        self.point_cloud, cluster_indexes, _, _, _ , _ = self.lidar_processor.object_update() #라이다 코드에서 값 받음 
        self.point_cloud = np.array(self.point_cloud, np.float32)
        self.cluster = cluster_indexes
        
        ###################################
        self.v_points, self.people, self.vehicle = self.lidar_processor.onemore_dbscan() 

        
        self.image = self.bridge.compressed_imgmsg_to_cv2(image_value[1], "bgr8")
        self.image_processor.put_image(self.image)
        self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))
        self.bbox = self.image_processor.bounding_box()

        imu = imu_value[1]
        quaternion = (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        roll, pitch, yaw = euler_from_quaternion(quaternion)
        if yaw < 0:
            yaw += 2*np.pi
        self.heading = yaw

        print("gps:", gps_value[0])
        print("lidar:", lidar_value[0])
        print("image:", image_value[0])
        print("imu:", imu_value[0])


    def process_data(self):
        # 모든 센서 데이터가 수신되었는지 확인하고, 처리 가능한 상태인지 반환
        if self.lidar_flag and self.imu_flag and self.pose_flag and self.img_flag:
            self.lidar_flag = False
            self.imu_flag = False
            self.pose_flag = False
            self.img_flag = False
            return True
        else:
            return False

    def calibrate_lidar_camera(self):
        s = time.time()
        # print(self.point_cloud.shape)
        calibrate_result = lidar_camera_calibration.link_cluster_to_bbox((self.point_cloud, self.cluster), (self.image, self.bbox))
        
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
        
        # image size가 1280, 720, 3 -> img callback이 안될 때임.
        cv2.imshow("result", image)
        cv2.waitKey(25) 

        present = []
        i=0
        j = 0
        num = 0
        present = []
        for label, center, radius in label_center_radius:
            if label == 'Person' or label == 'Vehicle' : 
                x = center[0]
                y = center[1]
                radius = radius            
                
                # 현재 항목과 중복된지 확인하기 위한 플래그
                is_duplicate = False
                
                # 현재 항목이 이미 present 리스트에 있는지 확인
                for item in present:
                    if (float(item[5]) == float(x)) and (float(item[6]) == float(y)):
                        is_duplicate = True
                        break
                
                # 중복된 항목이 아니라면 present 리스트에 추가
                if not is_duplicate:
                    if label == 'Person':
                        i += 1
                        num = i
                    
                    elif label == 'Vehicle':
                        j += 1
                        num = j

                    gx, gy = self.tf2tm(x, y, self.current_x, self.current_y, self.heading)
                    item = [gx, gy, self.name[label], num, radius, x, y, 0]
                    present.append(item)
                    
        return present   # 중복이 제거된 항목으로 present를 return 시킴
    
    def moving_object_detect(self):
        # 현재 프레임을 가져옵니다.
        after = self.calibrate_lidar_camera()
        # 객체 정보를 게시할 객체를 생성합니다.
        objects_info_publish = objects_info()

        if not self.before:
            # 이전 프레임이 없으면 현재 프레임을 이전 프레임으로 설정합니다.
            self.before = after
        elif not after:
            # 현재 프레임이 없으면 종료합니다.
            return
        else:
            # 이전 프레임과 현재 프레임 모두에 점이 있는지 확인합니다.
            if not self.before or not after:
                return
            
            after_within_radius = []

            # 'after'의 점들 중 'before'와의 거리를 기준으로 반경 안에 있는 점을 필터링합니다.
            for after_point in after:
                for before_point in self.before:
                    if self.is_within_radius(before_point[:2], after_point[:2], before_point[2]):
                        after_within_radius.append(after_point)
                        break

            # 반경 안에 점이 있는지 확인합니다.
            if not after_within_radius:
                return
            
            # 이전 프레임 데이터를 사용하여 NearestNeighbors 인스턴스를 생성합니다.
            before_coordinates = np.array([item[:2] for item in self.before])  # 처음 두 항목은 좌표를 가정합니다.
            lsh = NearestNeighbors(n_neighbors=1, algorithm='kd_tree')
            lsh.fit(before_coordinates)  # 이전 프레임 데이터로 모델을 훈련합니다.

            # 반경 안의 새로운 데이터 점들을 반복하여 처리합니다.
            for point in after_within_radius:
                # 이전 데이터에서 가장 가까운 이웃을 찾기 위해 KDTree를 사용합니다.
                # 일관성을 위해 처음 두 좌표만 전달합니다.
                query_point = np.array([point[:2]])
                distances, indices = lsh.kneighbors(query_point)

                nearest_index = indices[0][0]
                distance = distances[0][0]  # 가장 가까운 이웃까지의 거리
                
                if point[2] == 1:
                    # 레이블이 1인 경우
                    if 0.1 < distance < 0.25: 
                        point[7] = 1
                    elif distance <= 0.1:
                        point[7] = 0
                    else:
                        point[7] = -1
                
                elif point[2] == 2:
                    # 레이블이 2인 경우
                    if 0.1 < distance < 2.09: 
                        point[7] = 1
                    
                    elif distance <= 0.1:
                        point[7] = 0
                    
                    else:
                        point[7] = -1
                        
            print(after_within_radius)  
            outlier = [] 
            objects_info_publish = objects_info()
            for i in after_within_radius:
                object_info_temp = object_info()
                object_info_temp.label = i[2]
                object_info_temp.number = i[3]
                object_info_temp.status = i[7]
                outlier.append(i[7])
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
                
            self.pub_label_center_radius.publish(objects_info_publish)
            if list(set(outlier)) == [-1]:
                pass
            else:
                self.before = after_within_radius

    def is_within_radius(self, point_before, point_after, label):
        # 레이블에 따라 반경을 정의합니다.
        radius_threshold = 0.25 if label == 1 else 2.09
        
        # 두 점 사이의 유클리드 거리를 계산합니다.
        distance = math.sqrt((point_after[0] - point_before[0])**2 + (point_after[1] - point_before[1])**2)
        
        # 거리가 임계값 내에 있는지 확인합니다.
        return distance <= radius_threshold

    def tf2tm(self,obs_x,obs_y,x,y,heading):
        T = [[cos(heading), -1*sin(heading), x], \
                [sin(heading),  cos(heading), y], \
                [      0     ,      0       , 1]] 
        
        obs_tm = dot(T,transpose([obs_x+1.11, obs_y, 1]))
        gx = obs_tm[0]
        gy = obs_tm[1]

        return gx, gy

    def euclidean_distance(self, x1, y1, x2, y2):
        return sqrt((x2 - x1)**2 + (y2 - y1)**2)

    def show_lidar(self): 
        people = self.people
        vehicle =self.vehicle
        vpoints = self.v_points

    ###############################################################
        self.people_gpoints = PointCloud()
        if people is not None:
            min_x = 0
            min_y = 0 #(절댓값)
            for i in people:
                gx, gy = self.tf2tm(i[0], i[1], self.current_x, self.current_y, self.heading) ## 이부분이 추가됨 0427
                point = Point32()
                point.x = gx
                point.y = gy
                point.z = 0
                self.people_gpoints.points.append(point)
        if len(self.people_gpoints.points) != 0:
            self.people_gpoints.header.frame_id = 'velodyne' 
            self.people_points_pub.publish(self.people_gpoints) #사람들의 글로벌 좌표를 보냄



        self.vehicle_gpoints = PointCloud()
        if vehicle is not None:
            for i in vehicle:
                gx, gy = self.tf2tm(i[0], i[1], self.current_x, self.current_y, self.heading) ## 이부분이 추가됨 0427
                point = Point32()
                point.x = gx
                point.y = gy
                point.z = 0
                self.vehicle_gpoints.points.append(point)
        if len(self.vehicle_gpoints.points) != 0:
            self.vehicle_gpoints.header.frame_id = 'velodyne'
            self.vehicle_points_pub.publish(self.vehicle_gpoints) #차량의 글로벌 좌표를 보냄



        ## 민재에게 보내줄 v_points의 로컬과 글로벌 좌표 
        v_local_points = PointCloud()
        if vpoints is not None:
            for i in vpoints:
                point = Point32()
                point.x = i[0]
                point.y = i[1]
                point.z = 0
                v_local_points.points.append(point) 
        if len(v_local_points.points) != 0:        
            v_local_points.header.frame_id = 'velodyne' 
            self.v_local_points_pub.publish(v_local_points)


        self.v_gpoints = PointCloud()
        if vpoints is not None:
            for i in vpoints:
                gx, gy = self.tf2tm(i[0], i[1], self.current_x, self.current_y, self.heading) 
                point = Point32()
                point.x = gx
                point.y = gy
                point.z = 0
                self.v_gpoints.points.append(point)
        if len(self.v_gpoints.points) != 0:     
            self.v_gpoints.header.frame_id = 'velodyne' 
            self.v_gpoints_pub.publish(self.v_gpoints) 


if __name__ == "__main__":
    rospy.init_node("calibrater", anonymous=True)

    calibrater = Calibrater()
    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        calibrater.sync_data()
        if calibrater.process_data() and (calibrater.point_cloud.ndim == 2 and calibrater.image.size != 0):
            calibrater.moving_object_detect()
            calibrater.show_lidar()
        rate.sleep()
