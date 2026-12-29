**한국어** · [English](README.en.md)　 /　[전체 프로젝트](https://github.com/KIM-WAN-TAE)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# 자율주행 센서 융합 | MACARON

카메라가 검출한 사람과 차량을 LiDAR 군집에 연결하고, GPS·IMU로 자차 움직임을 보정해 이전 프레임과 비교합니다. 고정 물체가 차량의 움직임 때문에 이동한 것처럼 보이는 문제를 다룹니다.

## 센서 입력부터 이동 판단까지

| 단계 | 구현과 판단 기준 |
| --- | --- |
| 시간 정렬 | [SensorBuffer](sensor_sync.py)는 GPS, IMU, LiDAR, 카메라별로 최대 50개를 보관합니다. 네 입력이 갖춰지면 각 센서에서 타임스탬프가 가장 큰 샘플을 꺼냅니다. |
| 인식과 좌표 변환 | [융합 노드](fusion_node.py)에서 박스와 점군을 연결한 뒤 군집 중심을 차량 좌표에서 전역 좌표로 변환합니다. |
| 프레임 간 대응 | [객체별 처리](fusion_objects_node.py)와 기본 노드에서 이전 위치 주변 후보를 비교합니다. 기본 노드의 사람 탐색 반경은 0.25 m, 차량은 2.09 m입니다. |
| 다른 주행 과제 | [정적 장애물](static_object_detection.py) · [횡단보도와 신호등](crosswalk_signal_node.py) · [데이터 준비](dataset_tools/) |

기존 반복문은 시간 차가 더 큰 샘플을 꺼낸 뒤 그 값으로 처리를 종료할 수 있었습니다. 공통 버퍼로 두 노드의 중복 코드를 정리하고, 역순 도착·동일 시각·누락 입력을 [회귀 테스트](tests/test_sensor_sync.py)로 확인합니다.

## 통합 조건

ROS 1, MORAI, VLP-16 계열 점군, `macaron_6_svac` 메시지와 별도 투영·보정 모듈이 필요합니다. 최신 샘플 선택은 네 센서 사이의 최대 시차를 보장하지 않습니다. 센서 지연이 큰 환경에서는 시간 차 제한과 실제 로그 검증이 필요합니다.


## 로컬 검증

```bash
python3 -m unittest discover -s tests -v
```
