#!/usr/bin/env python
# -- coding: utf-8 --

##... 이 코드는 z_lidar_lane_yellow.py 입니다. 노란선 검출을 하는 코드 입니다 ...##

import rospy
import numpy as np
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from sklearn.cluster import DBSCAN
from geometry_msgs.msg import Pose

class LidarLineDetection:
    def __init__(self):
        # LiDAR 데이터를 수신하기 위한 구독자 초기화
        self.lidar_sub = rospy.Subscriber('/velodyne_points', PointCloud2, self.lidar_callback, queue_size=1)
        # 필터링된 포인트 클라우드를 발행하기 위한 발행자 초기화
        self.lidar_filter_pub = rospy.Publisher('/lane_points', Pose, queue_size=1)

        self.lidar = None
        self.flag = False
        self.left_x = None
        self.left_y = None
        self.right_x = None
        self.right_y = None

    def lidar_callback(self, lidar):
        # LiDAR 데이터 수신 시 내부 변수 업데이트
        self.lidar = lidar
        self.flag = True

    def calculate_slope(self, points):
        # 포인트들 사이의 가장 작은 y값과 가장 큰 y값을 찾아 기울기를 계산
        min_x = min(points[:, 0])
        max_x = max(points[:, 0])
        min_y = min(points[:, 1])
        max_y = max(points[:, 1])

        if max_y != min_y:        
            slope_right = (self.right_y - max_y) / (self.right_x - max_x)
            slope_left = (self.left_y - min_y) / (self.left_x - min_x)
            self.left_x = min_x
            self.left_y = min_y
            self.right_x = max_x 
            self.right_y = max_y 
            
            return slope_left, min_y, slope_right, max_y      
        else:
            return None
    
    
    def calculate_curvature(self, points, k):
        # 2차 다항식 근사를 통한 곡률 계산
        # y = ax^2 + bx + c 형태로 다항식을 근사
        x = points[:, 0]
        y = points[:, 1]
        z = points[:, 2]

        # 다항식 근사를 위해 행렬 생성
        A = np.vstack([x**2, x, np.ones_like(x)]).T
        a, b, c = np.linalg.lstsq(A, y, rcond=None)[0]

        # 곡률 계산
        curvature = 2 * a / (1 + (2*a*k +b)**2)**(3/2)

        return curvature
    

    def lidar_lane_detection(self):
        # LiDAR 데이터가 수신되지 않았다면 함수 종료
        if self.flag is False:
            return

        obs_xyz = np.array(list(pc2.read_points(self.lidar, field_names=("x", "y", "z", "intensity"), skip_nans=True)))
        # ROI 설정
        xlim = [5, 55]
        ylim = [-3, 3]
        zlim = [-4, 1]

        # ROI 내에 있는 포인트 필터링
        obs_xyz = obs_xyz[(obs_xyz[:, 0] >= xlim[0]) & (obs_xyz[:, 0] <= xlim[1]) &
                        (obs_xyz[:, 1] >= ylim[0]) & (obs_xyz[:, 1] <= ylim[1]) &
                        (obs_xyz[:, 2] >= zlim[0]) & (obs_xyz[:, 2] <= zlim[1])]
        
        header = Header()
        header.frame_id = 'velodyne'
        # fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1), PointField('z', 8, PointField.FLOAT32, 1)]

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


        # 필터링된 포인트가 존재하는 경우에만 DBSCAN 실행
        if filtered_points.shape[0] > 0:
            model = DBSCAN(eps=0.1, min_samples=5)
            labels = model.fit_predict(filtered_points[:, :3])

            # 각 라벨에 대해 기울기 계산 및 발행
            for label in np.unique(labels):
                if label == -1:
                    continue
                label_points = filtered_points[labels == label][:, :3]
                # if (self.left_x is None) or (self.left_y is None) or (self.right_x is None) or (self.right_y is None):
                #         self.left_x = min(label_points[:, 0])
                #         self.left_y = min(label_points[:, 1])
                #         self.right_x = max(label_points[:, 0])
                #         self.right_y = max(label_points[:, 1])

                # 각 변수가 None인 경우에만 새로운 값으로 업데이트
                if self.left_x is None:
                    self.left_x = min(label_points[:, 0])
                
                elif self.left_y is None:
                    self.left_y = min(label_points[:, 1])
                
                elif self.right_x is None:
                    self.right_x = max(label_points[:, 0])
                
                elif self.right_y is None:
                    self.right_y = max(label_points[:, 1])
                    
                else:
                    if  (float(self.left_y) >1.5) or (float(self.right_y) <-1.5):
                        return
                    else:
                        slope_left, min_y, slope_right, max_y = self.calculate_slope(label_points)
                
                # if (slope_left is None) and (min_y is None) and (slope_right is None) and (self.right_y is None):
                        slope_left, min_y, slope_right, max_y    
                        data = Pose()
                        data.orientation.x = slope_left
                        data.orientation.y =  min_y
                        data.orientation.z = slope_right
                        data.orientation.w = max_y
                        self.lidar_filter_pub.publish(data)
        
        else:
            # 필터링된 포인트가 없을 경우의 처리
            print("필터링된 포인트가 없음. 조건을 재검토하거나 DBSCAN 호출을 건너뛰어")


    
def main():
    rospy.init_node('lane_detection') #, anonymous=True
    lane = LidarLineDetection()
    while not rospy.is_shutdown():
        if lane.flag is True:
            lane.lidar_lane_detection()
        

if __name__ == '__main__':
    main() 