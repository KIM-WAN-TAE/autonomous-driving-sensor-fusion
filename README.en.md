[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# Camera and LiDAR fusion | MACARON

An obstacle can appear to move simply because the vehicle moved. This project associates camera detections with LiDAR clusters, then uses GPS and IMU measurements to compare object positions in a common frame.

<img src="docs/portfolio/simulation.png" alt="LiDAR rings beside the driving simulator" width="800">

The left view shows the sensor returns and the right view shows the simulated road. Use a stationary roadside object to check ego-motion compensation before judging a moving target.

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
