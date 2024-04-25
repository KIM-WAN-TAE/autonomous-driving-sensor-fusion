#!/usr/bin/env python3
#-*-coding:utf-8-*-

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
import test_0411  #라이다 코드 불러옴...이거 나중에 수정될 부분임 
import moving_object_for_calib
from enum import Enum
from morai_msgs.msg import GPSMessage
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

        self.laser_sub = rospy.Subscriber('/velodyne_points', PointCloud2, self.lidar_callback, queue_size = 1)
        self.sub_gps = rospy.Subscriber('/gps', GPSMessage, self.pose_callback, queue_size=1)
        self.sub_imu = rospy.Subscriber('/imu', Imu, self.IMU_callback, queue_size=1)
        self.sub_camera = rospy.Subscriber("/image_jpeg/compressed2", CompressedImage, self.img_callback, queue_size = 1)

        self.lidar_flag = False
        self.imu_flag = False
        self.pose_flag = False
        self.img_flag = False

        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)
        self.people_points_pub = rospy.Publisher('People_points', PointCloud, queue_size=1)
        self.vehicle_points_pub = rospy.Publisher('Vehicle_points', PointCloud, queue_size=1)

        self.before = []
        self.distance = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0

        self.GPS_array = []
        self.lidar_array = []
        self.image_array = []
        self.imu_array = []

    def img_callback(self, img_msg):
        self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        self.image_processor.put_image(self.image)
        self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))
        self.img_flag = True
        self.bbox = self.image_processor.bounding_box()
        self.image_array.append([img_msg.header.stamp.to_sec(), self.image])

    def pose_callback(self, fix):
        lon = fix.longitude
        lat = fix.latitude
        transformer = Transformer.from_crs(proj_WGS84, proj_UTMK)
        x,y = transformer.transform(lon,lat)
        self.current_x, self.current_y = x,y 
        self.pose_flag = True
        self.GPS_array.append([fix.header.stamp.to_sec(), x, y])

    def IMU_callback(self, imu):
        quaternion = (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        roll, pitch, yaw = euler_from_quaternion(quaternion)
        if yaw < 0:
            yaw += 2*np.pi
        self.heading = yaw
        self.imu_flag = True
        self.imu_array.append([imu.header.stamp.to_sec(), yaw])

    def lidar_callback(self, lidar):
        self.lidar_processor.lidar_callback(lidar)
        self.point_cloud, cluster_indexes, self.people, self.vehicle = self.lidar_processor.object_update()
        self.point_cloud = np.array(self.point_cloud, np.float32)
        self.cluster = cluster_indexes
        self.lidar_flag = True
        self.lidar_array.append([lidar.header.stamp.to_sec(), self.point_cloud])

    def sync_data(self):
        if not (self.GPS_array and self.lidar_array and self.image_array and self.imu_array):
            # 하나라도 비어있는 배열이 있는 경우
            pass

        # 데이터 동기화
        min_time = min(self.GPS_array[0][0], self.lidar_array[0][0], self.image_array[0][0], self.imu_array[0][0])
        self.GPS_array = [[t-min_time, x, y] for t, x, y in self.GPS_array]
        self.lidar_array = [[t-min_time, pc] for t, pc in self.lidar_array]
        self.image_array = [[t-min_time, img] for t, img in self.image_array]
        self.imu_array = [[t-min_time, yaw] for t, yaw in self.imu_array]

        # 센서 데이터를 정확한 타임스탬프에 맞춰 보정
        self.current_x, self.current_y, self.heading = self.interpolate_sensor_data(self.GPS_array, self.imu_array)
        self.point_cloud = self.interpolate_lidar_data(self.lidar_array, self.GPS_array, self.imu_array)
        self.image = self.interpolate_image_data(self.image_array, self.GPS_array, self.imu_array)

    def interpolate_sensor_data(self, GPS_array, imu_array):
        """
        GPS 및 IMU 데이터를 보간하여 정확한 타임스탬프에 맞춰 보정합니다.
        
        :param GPS_array: [(timestamp_1, x_1, y_1), (timestamp_2, x_2, y_2), ...] 형태의 GPS 데이터 배열
        :param imu_array: [(timestamp_1, heading_1), (timestamp_2, heading_2), ...] 형태의 IMU 데이터 배열
        :return: 보정된 위치 및 헤딩값
        """
        # 보간 함수 생성
        timestamps = np.array([data[0] for data in GPS_array])
        x_positions = np.array([data[1] for data in GPS_array])
        y_positions = np.array([data[2] for data in GPS_array])
        heading_timestamps = np.array([data[0] for data in imu_array])
        headings = np.array([data[1] for data in imu_array])

        interpolate_x = interp1d(timestamps, x_positions, kind='linear')
        interpolate_y = interp1d(timestamps, y_positions, kind='linear')
        interpolate_heading = interp1d(heading_timestamps, headings, kind='linear')

        # 보정된 위치 및 헤딩값 계산
        corrected_x = interpolate_x(timestamps)
        corrected_y = interpolate_y(timestamps)
        corrected_heading = interpolate_heading(timestamps)

        return corrected_x, corrected_y, corrected_heading

    def interpolate_lidar_data(self, lidar_array, gps_array, imu_array):
        """
        LiDAR 데이터를 보간하여 정확한 타임스탬프에 맞춰 보정합니다.
        
        Args:
            lidar_array (list): [(timestamp_1, point_cloud_1), (timestamp_2, point_cloud_2), ...] 형태의 LiDAR 데이터 배열
            gps_array (list): [(timestamp_1, x_1, y_1), (timestamp_2, x_2, y_2), ...] 형태의 GPS 데이터 배열
            imu_array (list): [(timestamp_1, heading_1), (timestamp_2, heading_2), ...] 형태의 IMU 데이터 배열
        
        Returns:
            list: 보정된 LiDAR 데이터 [(timestamp, point_cloud, x, y, yaw), ...]
        """
        interpolated_lidar = []

        for timestamp, point_cloud in lidar_array:
            # 가장 가까운 GPS와 IMU 데이터 찾기
            gps_before = next((gps for gps in gps_array if gps[0] <= timestamp), None)
            gps_after = next((gps for gps in gps_array if gps[0] > timestamp), None)
            imu_before = next((imu for imu in imu_array if imu[0] <= timestamp), None)
            imu_after = next((imu for imu in imu_array if imu[0] > timestamp), None)

            if gps_before and gps_after and imu_before and imu_after:
                # GPS와 IMU 데이터 보간
                t_before_gps, x_before, y_before = gps_before
                t_after_gps, x_after, y_after = gps_after
                t_before_imu, yaw_before = imu_before
                t_after_imu, yaw_after = imu_after

                alpha_gps = (timestamp - t_before_gps) / (t_after_gps - t_before_gps)
                alpha_imu = (timestamp - t_before_imu) / (t_after_imu - t_before_imu)

                interpolated_x = x_before + alpha_gps * (x_after - x_before)
                interpolated_y = y_before + alpha_gps * (y_after - y_before)
                interpolated_yaw = yaw_before + alpha_imu * (yaw_after - yaw_before)

                interpolated_lidar.append([timestamp, point_cloud, interpolated_x, interpolated_y, interpolated_yaw])

        return interpolated_lidar

    def interpolate_image_data(self, image_array, gps_array, imu_array):
        """
        이미지 데이터를 보간하여 정확한 타임스탬프에 맞춰 보정합니다.
        
        Args:
            image_array (list): [(timestamp_1, image_1), (timestamp_2, image_2), ...] 형태의 이미지 데이터 배열
            gps_array (list): [(timestamp_1, x_1, y_1), (timestamp_2, x_2, y_2), ...] 형태의 GPS 데이터 배열
            imu_array (list): [(timestamp_1, heading_1), (timestamp_2, heading_2), ...] 형태의 IMU 데이터 배열
        
        Returns:
            list: 보정된 이미지 데이터 [(timestamp, image, x, y, yaw), ...]
        """
        interpolated_images = []

        for timestamp, image in image_array:
            # 가장 가까운 GPS와 IMU 데이터 찾기
            gps_before = next((gps for gps in gps_array if gps[0] <= timestamp), None)
            gps_after = next((gps for gps in gps_array if gps[0] > timestamp), None)
            imu_before = next((imu for imu in imu_array if imu[0] <= timestamp), None)
            imu_after = next((imu for imu in imu_array if imu[0] > timestamp), None)

            if gps_before and gps_after and imu_before and imu_after:
                # GPS와 IMU 데이터 보간
                t_before_gps, x_before, y_before = gps_before
                t_after_gps, x_after, y_after = gps_after
                t_before_imu, yaw_before = imu_before
                t_after_imu, yaw_after = imu_after

                alpha_gps = (timestamp - t_before_gps) / (t_after_gps - t_before_gps)
                alpha_imu = (timestamp - t_before_imu) / (t_after_imu - t_before_imu)

                interpolated_x = x_before + alpha_gps * (x_after - x_before)
                interpolated_y = y_before + alpha_gps * (y_after - y_before)
                interpolated_yaw = yaw_before + alpha_imu * (yaw_after - yaw_before)

                interpolated_images.append([timestamp, image, interpolated_x, interpolated_y, interpolated_yaw])

        return interpolated_images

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
        calibrate_result = lidar_camera_calibration.link_cluster_to_bbox((self.point_cloud, self.cluster), (self.image, self.bbox))
        
        image = self.image
        
        label_center_radius = []
        for label, points in calibrate_result:
            center_point = np.average(points, axis=0)
            radius = np.max(np.linalg.norm(points[:, :2] - center_point[:2], axis=1))
            label_center_radius.append((label, center_point, radius))

        present = []
        for label, center, radius in label_center_radius:
            if label == 'Person':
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
                    
                    gx, gy = self.tf2tm(x, y, self.current_x, self.current_y, self.heading)
                    item = [gx, gy, self.name[label], num, radius, x, y, 0]
                    present.append(item)
                    
        return present   # 중복이 제거된 항목으로 present를 return 시킴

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

            objects_info_publish = objects_info()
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
                
            self.pub_label_center_radius.publish(objects_info_publish)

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

    while not rospy.is_shutdown():
        calibrater.sync_data()
        if calibrater.process_data():
            calibrater.moving_object_detect()
            # calibrater.show_lidar()
        rate.sleep()
