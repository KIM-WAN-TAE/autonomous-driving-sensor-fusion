#!/usr/bin/env python3
#-*-coding:utf-8-*-

import os
import time
import numpy as np
import cv2
import matplotlib.pyplot as plt
from math import sqrt, cos, sin, acos
import rospy
from message_filters import ApproximateTimeSynchronizer, Subscriber
from sensor_msgs.msg import PointCloud, PointCloud2, CompressedImage
from geometry_msgs.msg import Point32, Point
from macaron_6_svac.msg import object_info, objects_info
import sensor_msgs.point_cloud2 as pc2
from cv_bridge import CvBridge
from numpy import array, transpose, dot
import lidar_camera_projection
import lidar_camera_calibration

import test_0411  # Importing Lidar code (To be modified later)
import moving_object_for_calib

class SubPose:
    def __init__(self):
        self.pose_sub = rospy.Subscriber('/current_pose', Point, self.pose_callback, queue_size=1)
        self.pose = Point()
        
    def pose_callback(self, pose):
        self.pose = pose

class Calibrater:
    def __init__(self):
        self.bridge = CvBridge()
        self.name = {'Person': 0, 'Red Cone':1, 'Car':2}
        self.point_cloud = np.array([])
        self.image = np.array([])
        self.cluster = []
        self.bbox = []
        
        cmap = plt.cm.get_cmap('hsv', 256)
        self.cmap = np.array([cmap(i) for i in range(256)])[:, :3] * 255

        self.lidar_processor = test_0411.lidar_data()  # Initialize Lidar data processor (To be modified)
        self.image_processor = moving_object_for_calib.Object_detection()  # Initialize object detection from camera

        self.sub_lidar = Subscriber("/velodyne_points", PointCloud2)
        self.sub_camera = Subscriber("/image_jpeg/compressed2", CompressedImage)

        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)

        self.sync = ApproximateTimeSynchronizer([self.sub_lidar, self.sub_camera], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.callback)
        self.before = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0

    def callback(self, lidar_msg, img_msg):
        self.lidar_processor.lidar_callback(lidar_msg)
        self.point_cloud, cluster_indexes = self.lidar_processor.object_update()
        self.point_cloud = np.array(self.point_cloud, np.float32)  
        self.cluster = cluster_indexes

        self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        self.image = cv2.resize(self.image, dsize=(640, 480))
        self.image_processor.put_image(self.image)
        self.bbox = self.image_processor.bounding_box()
        
        is_data_none = self.point_cloud.size == 0 or self.image.size == 0 or len(self.cluster) == 0 or len(self.bbox) == 0

    def calibrate_lidar_camera(self):
        calibrate_result = lidar_camera_calibration.link_cluster_to_bbox((self.point_cloud, self.cluster), (self.image, self.bbox))

        label_center_radius = []
        for label, points in calibrate_result:
            center_point = np.average(points, axis=0)
            radius = np.max(np.linalg.norm(points[:, :2] - center_point[:2], axis=1))
            label_center_radius.append((label, center_point, radius))

        present = []
        i, j, k = 0, 0, 0
        for label, center, radius in label_center_radius:
            if label in ['Person', 'Car', 'Red Cone']:
                x, y = center[:2]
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
        return present

    def pose_get(self, pose):
        self.current_x = pose.x
        self.current_y = pose.y
        self.heading = pose.z

    def euclidean_distance(self, x1, y1, x2, y2):
        return sqrt((x2 - x1)**2 + (y2 - y1)**2)

    def moving_object_detect(self):
        after = self.calibrate_lidar_camera()
        if self.before == []:
            self.before = after
            pass
        elif after == []:
            pass
        else:
            img_with_overlay = self.image.copy()  # 복사본 생성
            for i in range(len(self.before)):
                min_distance = float('inf')
                min_distance_index = None
                for j in range(len(after)):
                    distance = self.euclidean_distance(self.before[i][0], self.before[i][1], after[j][0], after[j][1])
                    if distance <= 0.001 and distance < min_distance:
                        min_distance = distance
                        min_distance_index = j
                if min_distance_index is not None:
                    after[min_distance_index][2] = self.before[i][2]
                    # 라이더 점에 원 그리기
                    cv2.circle(img_with_overlay, (int(after[min_distance_index][5]), int(after[min_distance_index][6])), int(after[min_distance_index][4]), (0, 255, 0), 2)
                    # 라벨 텍스트 추가
                    cv2.putText(img_with_overlay, f"{self.before[i][2]}-{self.before[i][3]}", (int(after[min_distance_index][5]), int(after[min_distance_index][6])), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

            # bounding box 그리기
            # for box in self.bbox:
            #     cv2.rectangle(img_with_overlay, (box[0], box[1]), (box[2], box[3]), (0, 255, 0), 2)
            for _, bbox in self.bbox:
                center_x, center_y, w, h = bbox
                start = (round(center_x - w/2), round(center_y - h/2))
                end = (round(start[0] + w), round(start[1] + h))
                cv2.rectangle(img_with_overlay, start, end, (0, 255, 0))
            # 이미지 보여주기
            cv2.imshow("Lidar and Labels", img_with_overlay)
            cv2.waitKey(1)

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

    def tf2tm(self, obs_x, obs_y, x, y, heading):
        T = [[cos(heading), -sin(heading), x],
             [sin(heading), cos(heading), y],
             [0, 0, 1]] 
        
        obs_tm = dot(T, transpose([obs_x+1.11, obs_y, 1]))
        gx = obs_tm[0]
        gy = obs_tm[1]
        return gx, gy

if __name__ == "__main__":
    rospy.init_node("calibrater", anonymous=True)
    sp = SubPose()
    calibrater = Calibrater()
    rate = rospy.Rate(10)

    while not rospy.is_shutdown():
        calibrater.pose_get(sp.pose)
        is_data_none = calibrater.point_cloud.size == 0 or calibrater.image.size == 0 or len(calibrater.cluster) == 0 or len(calibrater.bbox) == 0

        if not is_data_none:
            calibrater.moving_object_detect()

        rate.sleep()

    cv2.destroyAllWindows()
