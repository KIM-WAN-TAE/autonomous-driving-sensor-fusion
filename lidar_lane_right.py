#!/usr/bin/env python
# -- coding: utf-8 --

##... 이 코드는 z_lidar_lane_yellow.py 입니다. 노란선 검출을 하는 코드 입니다 ...##

import rospy
import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import Point32

class LidarLineDetection:
    def __init__(self):
        # LiDAR 데이터를 수신하기 위한 구독자 초기화
        self.lidar_sub = rospy.Subscriber('/velodyne_points', PointCloud2, self.lidar_callback, queue_size=1)
        # 필터링된 포인트 클라우드를 발행하기 위한 발행자 초기화
        self.lidar_filter_pub = rospy.Publisher('/lane_points', Point32, queue_size=1)

        self.lidar = None
        self.flag = False
        self.left_x = None
        self.left_y = None
        self.curve_x =[]
        self.curve_y = []

    def lidar_callback(self, lidar):
        # LiDAR 데이터 수신 시 내부 변수 업데이트
        self.lidar = lidar
        self.flag = True

    def calculate_slope(self, points):
        # 포인트들 사이의 가장 작은 y값과 가장 큰 y값을 찾아 기울기를 계산
        max_x = max(points[:, 0])
        max_y = max(points[:, 1])

        if max_y is not None:        
            # slope_left = (self.left_y - min_y) / (self.left_x - min_x)
            self.left_x = max_x
            self.left_y = max_y
            self.curve_x.append(self.left_x)
            self.curve_y.append(self.left_y)
            if len(self.curve_x) >= 3:
                curve = self.calculate_curvature()
                max_value = np.max(curve)
                #print(max_value)
                

                return max_value, max_y
        else:
            return None
    

    def calculate_curvature(self):
        # 점들로부터 x, y 좌표 추출
        x = self.curve_x
        y = self.curve_y

        # 2차 다항식 근사를 위한 계수 계산
        coeffs = np.polyfit(x, y, 2)
        # 1차 및 2차 도함수 계산
        dy_dx = np.polyval(np.polyder(coeffs, 1), x)
        d2y_dx2 = np.polyval(np.polyder(coeffs, 2), x)

        # 곡률 계산 공식 적용
        curvature = np.abs(d2y_dx2) / (1 + dy_dx**2)**(1.5)

        return curvature

    def lidar_lane_detection(self):
        # LiDAR 데이터가 수신되지 않았다면 함수 종료
        if self.flag is False:
            return

        obs_xyz = np.array(list(pc2.read_points(self.lidar, field_names=("x", "y", "z", "intensity"), skip_nans=True)))
        # ROI 설정
        xlim = [5, 55]
        ylim = [-5, 5]
        zlim = [-4, 1]

        # ROI 내에 있는 포인트 필터링
        obs_xyz = obs_xyz[(obs_xyz[:, 0] >= xlim[0]) & (obs_xyz[:, 0] <= xlim[1]) &
                        (obs_xyz[:, 1] >= ylim[0]) & (obs_xyz[:, 1] <= ylim[1]) &
                        (obs_xyz[:, 2] >= zlim[0]) & (obs_xyz[:, 2] <= zlim[1])]
        
        header = Header()
        header.frame_id = 'velodyne'

        # 노란색 레인을 대략적으로 감지하기 위한 intensity 범위 설정
        yellow_intensity_min = 37  # 최소 intensity 값
        yellow_intensity_max = 45  # 최대 intensity 값
        white_intensity_min = 100  # 최소 intensity 값
        white_intensity_max = 130  # 최대 intensity 값

        # 필터링 조건 추가: 노란색 또는 흰색 레인 감지를 위한 intensity 범위 조건
        filtered_points = obs_xyz[np.logical_and.reduce((
                                -1.0 < obs_xyz[:, 2],
                                obs_xyz[:, 2] < -0.6,
                                ((obs_xyz[:, 3] >= yellow_intensity_min) & (obs_xyz[:, 3] <= yellow_intensity_max)) |
                                ((obs_xyz[:, 3] >= white_intensity_min) & (obs_xyz[:, 3] <= white_intensity_max)),
                                (obs_xyz[:, 0]**2 + obs_xyz[:, 1]**2 < 50)
                            ))]
        #print(filtered_points)

        # 필터링된 포인트가 존재하는 경우에만 DBSCAN 실행
        if filtered_points.shape[0] > 0:
            model = DBSCAN(eps=0.1, min_samples=5)
            labels = model.fit_predict(filtered_points[:, :3])
           # print(labels)
            # 각 라벨에 대해 기울기 계산 및 발행
            for label in np.unique(labels):
                if label == -1:
                    continue
                label_points = filtered_points[labels == label][:, :3]
                
                # 각 변수가 None인 경우에만 새로운 값으로 업데이트
                if self.left_x is None:
                    self.left_x = min(label_points[:, 0])
                    #print(self.left_x)
                elif self.left_y is None:
                    self.left_y = min(label_points[:, 1])
                else:
                    if float(self.left_y) < 0:
                        # 어떤 작업 수행
                        pass
                    else:
                        if  self.calculate_slope(label_points) == None:
                            pass
                        else:
                            slope_right, max_y = self.calculate_slope(label_points)
                            print(slope_right)
                            data = Point32()
                            data.x = slope_right
                            data.y = max_y
                            data.z = 0
                            # data.orientation.z = 0
                            # data.orientation.w = 0
                            self.lidar_filter_pub.publish(data)
        
        else:
            # 필터링된 포인트가 없을 경우의 처리
            print("필터링된 포인트가 없음. 조건을 재검토하거나 DBSCAN 호출을 건너뛰어")


def main():
    rospy.init_node('lane_detection')  # 또는 rospy.init_node('lane_detection', anonymous=True)
    lane = LidarLineDetection()
    while not rospy.is_shutdown():
        if lane.flag is True:
            lane.lidar_lane_detection()
        

if __name__ == '__main__':
    main()
