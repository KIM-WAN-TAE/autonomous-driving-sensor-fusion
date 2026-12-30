[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE?tab=repositories)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# Camera and LiDAR fusion | MACARON

## When to use it

A stationary pedestrian moves across the image as the vehicle drives past. This pipeline pairs camera detections with LiDAR positions and compensates for the vehicle’s own motion before classifying movement.

> **Example** · If an image stamped 10 arrives after one stamped 12, the buffer keeps 12. A LiDAR sample stamped 11 still leaves a time offset.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Select samples](sensor_sync.py#L21-L36) | Wait for every sensor, then take the greatest timestamp in each channel. |
| [Associate](fusion_node.py#L193-L266) | Project LiDAR clusters into the image and associate them with detected people or vehicles. |
| [Track](fusion_node.py#L268-L366) | Transform positions into map coordinates using GPS and IMU heading, then compare displacement against nearby prior observations. |

**My contribution** · I shared the buffer implementation across two fusion nodes and tested late, tied and missing observations. A maximum time-skew check remains a separate requirement.

[Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.md#시스템-아키텍처) · **English**

A stationary pedestrian appears closer as the car moves forward. The tracker uses GPS and IMU readings to place LiDAR centers in **one map frame** before comparing displacement across frames.

[![Sensor fusion · Object tracking with ego-motion compensation](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Collect a batch** · The buffer waits for camera, LiDAR, GPS and IMU data, retaining partial batches. It takes the newest timestamp on each channel without enforcing a maximum gap between sensors.
2. **Recover depth** · Project LiDAR points into the image and match clusters to detection boxes. The box supplies the class and the cluster supplies a 3D center and radius.
3. **Compensate for ego motion** · Use GPS position and IMU heading to transform the center into map coordinates. A stationary pedestrian should stay near the same map point as the car approaches.
4. **Publish tracks** · Match centers across frames using a class-specific distance gate. Use displacement to infer motion and publish the ID, center, radius and motion state on `/label_center_radius`.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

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
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,C,D source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class E,F,G,H,I,J operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

### Out-of-order frames

Frame 12 wins even if frame 10 arrives later. Arrival order breaks ties only. The buffer clears its queues and releases the lock before fusion so incoming messages can form the next batch.

[![SensorBuffer · Selecting a frame by timestamp, regardless of arrival order](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TB
    A(["Camera callback · Image 12 arrives, then image 10"])
    B(["Other callbacks · GPS · IMU · LiDAR"])
    C{"SensorBuffer.take() · Does every queue have a message?"}
    D(["Return None · Keep the partial batch"])
    E["Newest timestamp · Last arrival wins ties"]
    F[("Selected batch · Use image 12 and clear the queues")]
    G(["Fusion loop · Process after lock release"])
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,B,F source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class E operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class C,D decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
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

<details>
<summary>Component interfaces and source files</summary>

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Buffer](sensor_sync.py) | Timestamp and message per sensor | Keep up to 50 samples per channel. Equal timestamps favor the last arrival. |
| [Fusion node](fusion_node.py) | Image boxes, points and ego pose | Transform cluster centers before comparing positions across frames. Check calibration before tuning association radii. |
| [Regression tests](tests/test_sensor_sync.py) | Reordered, tied or missing messages | Verify selection and clearing. An explicit maximum inter-sensor skew would require another gate. |

[`sensor_sync.py`](sensor_sync.py) · [`fusion_node.py`](fusion_node.py) · [`test_sensor_sync.py`](tests/test_sensor_sync.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion.git
cd autonomous-driving-sensor-fusion
```

</details>

**Python 3.12** · From the repository root

```bash
python3 -m unittest discover -s tests -v
```

Expect `OK` after 4 tests. A missing channel leaves the other samples available for the next call.

### Run the full workflow

Source a ROS 1 workspace with MORAI messages, `macaron_6_svac` and the camera–LiDAR calibration modules. Run `python3 fusion_node.py` and check that a stationary object stays fixed in map coordinates while the vehicle moves.

## Reference image

<img src="docs/portfolio/simulation.png" alt="LiDAR rings beside the driving simulator" width="800">

The left view shows the sensor returns and the right view shows the simulated road. Use a stationary roadside object to check ego-motion compensation before judging a moving target.

## Check a late frame

This two-stream example waits for LiDAR and then selects the image at time 12 despite the later arrival of the image at time 10.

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

## Processing stages

| Stage | Implementation |
| --- | --- |
| Timestamps | [SensorBuffer](sensor_sync.py) retains up to 50 samples per stream. Once all four report, it selects the latest timestamp in each queue. |
| Coordinates | The [fusion node](fusion_node.py) associates boxes and clusters and transforms their centers into global coordinates. |
| Association | The [object variant](fusion_objects_node.py) and primary node match nearby candidates. The primary node uses a 0.25 m radius for pedestrians and 2.09 m for vehicles. |
| Related work | [Static objects](static_object_detection.py) · [Crosswalks and lights](crosswalk_signal_node.py) · [Dataset tools](dataset_tools/) |

The earlier queue loops could return the first worse match after finding a closer sample. Both nodes now use one buffer. [Regression tests](tests/test_sensor_sync.py) cover delayed samples, equal timestamps and missing streams.

## Integration limits

Full integration requires ROS 1, MORAI, VLP-16 point clouds, external calibration modules and `macaron_6_svac` messages. Latest-per-stream selection does not bound inter-sensor skew. High-latency deployments need a skew threshold and recorded sensor validation.
