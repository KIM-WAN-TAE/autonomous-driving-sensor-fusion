**한국어** · [English](README.en.md)　 /　[전체 프로젝트](https://github.com/KIM-WAN-TAE?tab=repositories)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# 자율주행 센서 융합 | MACARON

## 언제 사용하나요?

달리는 차량에서 정지한 보행자를 보면 화면 속 위치가 계속 바뀝니다. 카메라가 찾은 대상에 LiDAR 거리를 붙이고 차량의 이동을 보정해, 실제로 움직인 대상을 구분합니다.

> **예시** · 시각 12의 영상 뒤에 시각 10의 영상이 늦게 도착해도 시각 12를 선택합니다. 단, LiDAR 시각이 11이면 두 관측의 시간 차이는 여전히 남습니다.

## 핵심 기능과 동작 원리

| 기능별 코드 | 처리 방식과 결과 |
| --- | --- |
| [시점 선택](sensor_sync.py#L21-L36) | 모든 센서에 관측이 쌓일 때까지 기다린 뒤 각 센서에서 타임스탬프가 가장 큰 값을 꺼냅니다. |
| [대상 연결](fusion_node.py#L193-L266) | LiDAR 군집을 영상에 투영하고 카메라가 검출한 사람·차량과 연결합니다. |
| [이동 판단](fusion_node.py#L268-L366) | GPS 위치와 IMU 방향으로 지도 좌표를 계산한 뒤 이전 프레임의 가까운 대상과 변위를 비교합니다. |

**주요 기여** · 두 융합 노드에 같은 버퍼 구현을 적용하고 늦은 도착, 같은 시각, 누락 입력을 테스트했습니다. 센서 간 최대 시간 차이 제한은 별도 설정이 필요합니다.

[아키텍처](#system-architecture) · [빠른 실행](#빠른-실행)

## System architecture

**How does a box in an image become a tracked object?** The camera identifies the object and LiDAR locates it in 3D. GPS and IMU readings put its center in world coordinates so the tracker can compare successive frames as the car moves. The buffer picks the newest message per sensor without enforcing a time limit between sensors.

[![Four-stream fusion and object association](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Camera · /image_jpeg/compressed"])
    B(["LiDAR · /velodyne_points"])
    C(["Vehicle pose · /gps · /imu"])
    D[("SensorBuffer · Up to 50 messages per sensor")]
    E["Image detections · 2D bounding boxes"]
    F["LiDAR clusters · Project points onto image"]
    G["Vehicle pose · GPS position + IMU yaw"]
    H["link_cluster_to_bbox · Match boxes to 3D clusters"]
    I["tf2tm inputs · Position and heading"]
    J["moving_object_detect · Match centers across frames"]
    K(["/label_center_radius · Object ID, center, radius and motion state"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,C,D source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class E,F,G,H,I,J operation
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class K result
    A -->|"JPEG"| D
    B -->|"PointCloud2"| D
    C -->|"GPSMessage · Imu"| D
    D -->|"BGR"| E
    D -->|"points"| F
    D -->|"position · yaw"| G
    E -->|"boxes"| H
    F -->|"projection"| H
    G -->|"pose"| I
    H -->|"3D centers"| J
    I -->|"world transform"| J
    J -->|"person ≤ 0.25 m · vehicle ≤ 2.09 m"| K
```

</details>

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Buffer](sensor_sync.py) | Timestamp and message per sensor | Keep up to 50 samples per channel. Equal timestamps favor the last arrival. |
| [Fusion node](fusion_node.py) | Image boxes, points and ego pose | Transform cluster centers before comparing positions across frames. Check calibration before tuning association radii. |
| [Regression tests](tests/test_sensor_sync.py) | Reordered, tied or missing messages | Verify selection and clearing. An explicit maximum inter-sensor skew would require another gate. |

[`sensor_sync.py`](sensor_sync.py) · [`fusion_node.py`](fusion_node.py) · [`test_sensor_sync.py`](tests/test_sensor_sync.py)

</details>

### Batch lifecycle

**Which image wins if the older one arrives last?** An image stamped 12 arrives before one stamped 10. The buffer waits for the other sensors and then selects image 12. If two timestamps tie, the last arrival wins. The fusion loop processes the batch after releasing the lock.

[![SensorBuffer.take() under delayed delivery](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TB
    A(["Camera callback · Image 12 arrives, then image 10"])
    B(["Other callbacks · GPS · IMU · LiDAR"])
    C{"SensorBuffer.take() · Does every queue have a message?"}
    D(["Return None · Keep the partial batch"])
    E["Newest timestamp · Last arrival wins ties"]
    F[("Selected batch · Use image 12 and clear the queues")]
    G(["Fusion loop · Process after lock release"])
    classDef source fill:#f2f5f9,stroke:#728399,color:#2b435e,stroke-width:2px
    class A,B,F source
    classDef operation fill:#ebf4ff,stroke:#447bbc,color:#123f77,stroke-width:2px
    class E operation
    classDef decision fill:#fff5dc,stroke:#b7761a,color:#7a4505,stroke-width:2px
    class C,D decision
    classDef result fill:#e4f7f1,stroke:#238270,color:#085949,stroke-width:2px
    class G result
    A -->|"add()"| C
    B -->|"add()"| C
    C -->|"no"| D
    C -->|"yes"| E
    D -.->|"next arrival"| C
    E -->|"one per sensor"| F
    F -->|"return batch"| G
```

</details>

## 빠른 실행

<details>
<summary>이 브랜치 내려받기</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion.git
cd autonomous-driving-sensor-fusion
```

</details>

**Python 3.12** · 저장소 루트에서 실행합니다.

```bash
python3 -m unittest discover -s tests -v
```

4개 테스트가 통과하면 `OK`가 표시됩니다. 입력 하나가 비어 있으면 나머지 관측을 다음 호출까지 보존합니다.

### 실제 구동 조건과 순서

ROS 1 작업 공간에 MORAI 메시지, `macaron_6_svac`, 카메라·LiDAR 보정 모듈을 올린 뒤 `python3 fusion_node.py`를 실행합니다. 정지 물체가 자차 이동 중에도 같은 지도 좌표에 남는지 먼저 확인하세요.

## 실험 화면

<img src="docs/portfolio/simulation.png" alt="LiDAR rings beside the driving simulator" width="800">

왼쪽은 LiDAR 관측, 오른쪽은 같은 실험의 도로 시뮬레이터입니다. 먼저 도로 옆 고정 물체를 기준으로 자차 움직임을 보정한 뒤, 프레임 사이에 남는 위치 변화를 봅니다.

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
