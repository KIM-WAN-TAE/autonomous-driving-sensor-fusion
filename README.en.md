[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# Camera and LiDAR fusion | MACARON

An obstacle can appear to move simply because the vehicle moved. This project associates camera detections with LiDAR clusters, then uses GPS and IMU measurements to compare object positions in a common frame.

<img src="docs/portfolio/simulation.png" alt="LiDAR rings beside the driving simulator" width="800">

The left view shows the sensor returns and the right view shows the simulated road. Use a stationary roadside object to check ego-motion compensation before judging a moving target.

## System architecture

Four independent callbacks feed a bounded buffer. The processing loop takes one batch under a lock and releases it before projection and object association.

[![Tracking objects from a moving car](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
flowchart TD
A["/gps and /imu"] --> C["SensorBuffer"]
B["/velodyne_points and /image_jpeg/compressed"] --> C
C --> D{"All four streams present?"}
D -->|No| E["Keep partial batch"]
D -->|Yes| F["Select newest stamp per stream"]
F --> G["Associate camera boxes and LiDAR points"]
G --> H["Transform to world coordinates"]
H --> I["Compare with previous objects"]
I --> J["/label_center_radius"]
```

</details>

### Component interfaces

| Component | Input | Output and design decision |
| --- | --- | --- |
| [Buffer](sensor_sync.py) | Timestamp and message per sensor | Keep up to 50 samples per channel. Equal timestamps favor the last arrival. |
| [Fusion node](fusion_node.py) | Image boxes, points and ego pose | Transform cluster centers before comparing positions across frames. Check calibration before tuning association radii. |
| [Regression tests](tests/test_sensor_sync.py) | Reordered, tied or missing messages | Verify selection and clearing. An explicit maximum inter-sensor skew would require another gate. |

### Batch lifecycle

[![Handling an out-of-order camera frame](docs/architecture/runtime.svg)](docs/architecture/runtime.svg)

<details>
<summary>View the Mermaid diagram</summary>

```mermaid
sequenceDiagram
    participant CB as Sensor callbacks
    participant Q as SensorBuffer
    participant N as Fusion loop
    CB->>Q: Image at 12, then delayed image at 10
    N->>Q: take()
    Q-->>N: None while a channel is missing
    CB->>Q: Remaining sensor messages
    N->>Q: take()
    Q-->>N: Complete batch with image at 12
    N->>N: Project and associate outside the lock
```

</details>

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

## Local checks

```bash
python3 -m unittest discover -s tests -v
```
