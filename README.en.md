[한국어](README.md) · **English**　 /　[All projects](https://github.com/KIM-WAN-TAE/KIM-WAN-TAE/blob/main/README.en.md)　 /　[CI](https://github.com/KIM-WAN-TAE/autonomous-driving-sensor-fusion/actions/workflows/checks.yml)

# Camera and LiDAR fusion | MACARON

An obstacle can appear to move simply because the vehicle moved. This project associates camera detections with LiDAR clusters, then uses GPS and IMU measurements to compare object positions in a common frame.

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
