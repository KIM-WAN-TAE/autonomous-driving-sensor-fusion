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

# class ObjectEnum(Enum):
#     RED_CONE = 1
#     PERSON = 2
#     CAR = 3


# class SubPose:
#     def __init__(self) -> None:

#         self.pose_sub = rospy.Subscriber('/current_pose', Point, self.pose_callback, queue_size=1)
#         self.pose = Point()
   
#     def pose_callback(self, pose):
#         self.pose.x = pose.x
#         self.pose.y = pose.y
#         self.pose.z = pose.z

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

        # self.sub_lidar = rospy.Subscriber("/velodyne_points", PointCloud2, lambda msg : print("lidar"))
        # self.sub_camera = rospy.Subscriber("/image_jpeg/compressed2", CompressedImage, lambda msg : print("camera"))
        # self.sub_lidar = Subscriber("/velodyne_points", PointCloud2)
        # self.sub_camera = Subscriber("/image_jpeg/compressed2", CompressedImage)
        
        # self.sub_tm = Subscriber("/gps", GPSMessage)
        # self.sub_imu = Subscriber('/imu', Imu)
        self.pub_label_center_radius = rospy.Publisher("/label_center_radius", objects_info, queue_size=1)
        
        #people_points, vehicle_points 보내줌       
        self.people_points_pub = rospy.Publisher('People_points', PointCloud, queue_size=1)
        self.vehicle_points_pub = rospy.Publisher('Vehicle_points', PointCloud, queue_size=1)
        

        # self.sync = ApproximateTimeSynchronizer([self.sub_lidar, self.sub_camera, self.sub_tm, self.sub_imu], queue_size=10, slop=1)
        # self.sync.registerCallback(self.callback)
        
        self.before = []
        self.distance = []

        self.current_x = 0.0
        self.current_y = 0.0
        self.heading = 0.0

        self.GPS_array = []
        self.lidar_array = []


    def img_callback(self, img_msg):

        self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
        self.image_processor.put_image(self.image)
        self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))
        self.img_flag = True
        self.bbox = self.image_processor.bounding_box()
        #print(self.bbox)
    
    def pose_callback(self, fix):
        lon = fix.longitude
        lat = fix.latitude
        # x, y = transform(proj_WGS84, proj_UTMK, lon, lat)
        transformer = Transformer.from_crs(proj_WGS84, proj_UTMK)
        x,y = transformer.transform(lon,lat)
        self.current_x, self.current_y = x,y 
        self.pose_flag = True

        self.GPS_array.append([time.time(),x,y])


        return x,y
    
    def IMU_callback(self, imu):
        quaternion = (imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        roll, pitch, yaw = euler_from_quaternion(quaternion)
        if yaw < 0:
            yaw += 2*np.pi

        self.heading = yaw

        self.imu_flag = True
        
        return yaw
    
    def lidar_callback(self, lidar):

        self.lidar_processor.lidar_callback(lidar)   #이거 callback 함수를 따로 쓰자 지금 test0411꺼 쓰는거 같은데
        self.point_cloud, cluster_indexes, self.people, self.vehicle = self.lidar_processor.object_update()  
        self.point_cloud = np.array(self.point_cloud, np.float32)   #np로 변환
        self.cluster = cluster_indexes
        self.lidar_flag = True

        self.lidar_array.append([time.time(),self.point_cloud])


    # def callback(self, lidar_msg, img_msg, tm_msg, imu):     
    #     print("callback")

    #     self.lidar_processor.lidar_callback(lidar_msg)   #이거 callback 함수를 따로 쓰자 지금 test0411꺼 쓰는거 같은데 
    #     self.current_x, self.current_y = self.pose_callback(tm_msg)
    #     self.heading = self.IMU_callback(imu)

    #     lidar_time_stamp = lidar_msg.header.stamp.secs + lidar_msg.header.stamp.nsecs/1000000000
    #     tm_time_stamp = tm_msg.header.stamp.secs + tm_msg.header.stamp.nsecs/1000000000
       
    #     print("lidar_time_stamp : ", lidar_time_stamp)
    #     print("tm_time_stamp : ", tm_time_stamp)

    #     ## 추가 및 수정
    #     #리스트로 되어있는 점들은 self.points라고 하고 np로 변환된걸 self.point_cloud라고 하겠음 
    #     #그래서 self.points를 가지고 tf2tm 시켜야됨
    #     # self.points, cluster_indexes = self.lidar_processor.object_update() #여기서 받을 때 리스트로 받음 
    #     # ## 추가 
    #     # #리스트로 point들어오기 때문에 넘파이로 바꾸는 부분 추가해 줘야함 
    #     # self.point_cloud = np.array(self.points, np.float32) 

    #     self.point_cloud, cluster_indexes, self.people, self.vehicle = self.lidar_processor.object_update()  
    #     self.point_cloud = np.array(self.point_cloud, np.float32)   #np로 변환
    #     self.cluster = cluster_indexes

    #     self.image = self.bridge.compressed_imgmsg_to_cv2(img_msg, "bgr8")
    #     self.image_processor.put_image(self.image)
    #     self.image = np.array(cv2.resize(self.image, dsize = (640, 480)))   #cv2.resize(self.image, dsize = (640, 480) 원래 이거 였는데 오류있어보임 04.24기준
    #     self.bbox = self.image_processor.bounding_box()
    #     try:    
    #         is_data_none = self.point_cloud.size == 0 or self.image.size == 0 or len(self.cluster) == 0 or len(self.bbox) == 0
    #     except:
    #         pass


        # print("is_data_none:", is_data_none)
        # print("pc:", self.point_cloud.size)
        # print("img:", self.image.size)
        # print("cluster:", len(self.cluster))
        # print("bbox:", len(self.bbox))
        ## 이거 안쓴데 04.24 기준 
        # if not is_data_none:
        #     self.calibrate_lidar_camera()
    def process_data(self):
        if self.lidar_flag and self.imu_flag and self.pose_flag and self.img_flag:
            # 모든 센서로부터 데이터가 수신된 경우에만 데이터 처리 수행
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
        #print(self.bbox)
        # print(calibrate_result)
        #print(calibrate_result)
        image = self.image
        #print(self.image)

        label_center_radius = []
        for label, points in calibrate_result:
            center_point = np.average(points, axis=0)
            radius = np.max(np.linalg.norm(points[:, :2] - center_point[:2], axis=1))
            label_center_radius.append((label, center_point, radius))


        point_2d, _ = lidar_camera_projection.project_lidar_to_screen(self.point_cloud, image)
        # for p in point_2d:
        #     cv2.circle(image, (int(np.round(p[0])), int(np.round(p[1]))), 1, color=(0, 255, 0), thickness=-1)

        # for _, bbox in self.bbox:
        #     center_x, center_y, w, h = bbox
        #     start = (round(center_x - w/2), round(center_y - h/2))
        #     end = (round(start[0] + w), round(start[1] + h))
        #     cv2.rectangle(image, start, end, (0, 255, 0))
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
                    #print(is_duplicate)

                    # unique_label = label + str(i)
                    #print(unique_label)
                    if label == 'Person':
                        i += 1
                        num = i
                    # elif label == 'Vehicle':
                    #     j += 1
                    #     num = j
                    # elif label == "Traffic Cone":
                    #     k += 1
                    #     num = k
                    # t = time.time() - s
                    # print(t)

                    # print(x)
                    # print(y)
                    gx, gy = self.tf2tm(x, y, self.current_x, self.current_y, self.heading)

                    print("ssss",x,gx-self.current_x,y,gy-self.current_y)
                    item = [gx, gy, self.name[label], num, radius, x, y, 0]
                    present.append(item)
                    
        #print(*present, sep = "\n")   #[gx, gy, self.name[label], num, radius, x, y]
        #self.name ={'Traffic Cone': 0, 'Person':1, 'Vehicle':2}  

                    
        print(present)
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
        #print(after)
        # if self.before == []:
        #     self.before = after
        #     pass
        # elif after == []:
        #     # self.before = after
        #     pass
        # else:
        #     object_info_temp = object_info()
        #     for i in range(len(self.before)):
        #         for j in range(len(after)):
        #             # print(self.before)
        #             distance = [] 
        #             x = self.euclidean_distance((self.before[i][0]), (self.before[i][1]), (after[j][0]), (after[j][1]))
        #             distance.append(x)
        #             #print(distance)  
        #             #print(distance.index(min(distance)))
        #             #print(len(after))
                    
        #         min_distance_index = distance.index(min(distance))
        #         after[min_distance_index][2] = self.before[i][2]

        #     self.before = after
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
            # print(after)
            # print(f'{self.current_x} {self.current_y} {self.heading}')
            # print('#################################################')
                             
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
                #print(object_info_temp)
                objects_info_publish.info.append(object_info_temp)
            ###########
            # print(f'{after}')
            # print("asdf:",objects_info_publish)
            # print('===================')
            self.pub_label_center_radius.publish(objects_info_publish)

    def tf2tm(self,obs_x,obs_y,x,y,heading): #x,y,heading는 글로벌 좌표계기준 라이다 좌표랑 헤딩값 각도 
        # print(x)
        # print(y)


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

    # sp = SubPose()
    calibrater = Calibrater()
    rate = rospy.Rate(10)

    frames = []

    while not rospy.is_shutdown():
            # print("rate : ")
            # print(int((time.time() - start_rate)*1000))
            # print("(ms), ")
        # calibrater.pose_get(sp.pose)
        calibrater.point_cloud = np.array(calibrater.point_cloud, np.float32)
        #print(calibrater.point_cloud.size)
        #print(calibrater.image.size)
        is_data_none = calibrater.point_cloud.size == 0 or calibrater.image.size == 0 or len(calibrater.cluster) == 0 or len(calibrater.bbox) == 0

        #if not is_data_none:
        if calibrater.lidar_flag and calibrater.imu_flag and calibrater.pose_flag and calibrater.img_flag:
            calibrater.moving_object_detect()
        #         # frames.append(img)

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
