**한국어** · [English](README.en.md)　 /　[전체 프로젝트](https://github.com/KIM-WAN-TAE)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# 자율주행 센서 융합 | MACARON

카메라가 검출한 사람과 차량을 LiDAR 군집에 연결하고, GPS·IMU로 자차 움직임을 보정해 이전 프레임과 비교합니다. 고정 물체가 차량의 움직임 때문에 이동한 것처럼 보이는 문제를 다룹니다.

<img src="docs/portfolio/simulation.png" alt="LiDAR rings beside the driving simulator" width="800">

왼쪽은 LiDAR 관측, 오른쪽은 같은 실험의 도로 시뮬레이터입니다. 먼저 도로 옆 고정 물체를 기준으로 자차 움직임을 보정한 뒤, 프레임 사이에 남는 위치 변화를 봅니다.

## System architecture

Each channel contributes the message with its newest timestamp. The buffer imposes no maximum time difference between channels. Camera boxes and LiDAR clusters meet in image space, then GPS and yaw place the centers in world coordinates.

[![Four-stream fusion and object association](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Camera · /image_jpeg/compressed"])
    B(["LiDAR · /velodyne_points"])
    C(["Ego pose · /gps · /imu"])
    D[("SensorBuffer · 4 queues · 50 messages each")]
    E["Bounding boxes · image_processor.bounding_box()"]
    F["Point clusters · LiDAR → image"]
    G["Ego transform · GPS · IMU yaw"]
    H["link_cluster_to_bbox · Center and radius"]
    I["tf2tm inputs · x · y · heading"]
    J["moving_object_detect · World coordinates · match previous frame"]
    K(["/label_center_radius · objects_info · ID, center, radius, status"])
    A -->|"JPEG"| D
    B -->|"PointCloud2"| D
    C -->|"GPSMessage · Imu"| D
    D -->|"BGR"| E
    D -->|"points"| F
    D -->|"position · yaw"| G
    E -->|"boxes"| H
    F -->|"projection"| H
    G -->|"pose"| I
    H -->|"local centers"| J
    I -->|"transform"| J
    J -->|"pedestrian 0.25 m · vehicle 2.09 m"| K
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Buffer](sensor_sync.py) | Timestamp and message per sensor | Keep up to 50 samples per channel. Equal timestamps favor the last arrival. |
| [Fusion node](fusion_node.py) | Image boxes, points and ego pose | Transform cluster centers before comparing positions across frames. Check calibration before tuning association radii. |
| [Regression tests](tests/test_sensor_sync.py) | Reordered, tied or missing messages | Verify selection and clearing. An explicit maximum inter-sensor skew would require another gate. |

### Batch lifecycle

A late image with stamp 10 cannot displace stamp 12. The lock covers selection and clearing, then the caller processes the batch.

[![SensorBuffer.take() under delayed delivery](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Camera callback · stamp 12 → 10"])
    B(["Other callbacks · GPS · IMU · LiDAR"])
    C{"SensorBuffer.take() · All four queues populated?"}
    D(["Return None · Keep every queued sample"])
    E["Newest timestamp · Last arrival wins ties"]
    F[("Batch · Image 12 · clear all queues")]
    G(["Fusion loop · Process after lock release"])
    A -->|"add()"| C
    B -->|"add()"| C
    C -->|"no"| D
    C -->|"yes"| E
    D -.->|" next arrival"| C
    E -->|"one per sensor"| F
    F -->|"return batch"| G
```

</details>

## 늦게 도착한 과거 프레임 검사

설명용으로 센서를 두 개만 등록했습니다. LiDAR가 들어오기 전에는 대기하고, 이후에는 늦게 도착한 시각 10 대신 시각 12의 영상을 선택합니다.

```bash
python3 - <<'PY'
from sensor_sync import SensorBuffer
q = SensorBuffer(("camera", "lidar"))
q.add("camera", 12, "new")
q.add("camera", 10, "late")
print(q.take())
q.add("lidar", 11, "scan")
print(q.take())
PY
```

```text
None
{'camera': (12, 'new'), 'lidar': (11, 'scan')}
```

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
