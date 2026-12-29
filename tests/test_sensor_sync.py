import unittest
from sensor_sync import SensorBuffer


class SensorTests(unittest.TestCase):
    def test_incomplete_batch_is_preserved(self):
        b = SensorBuffer(["gps", "lidar"])
        b.add("gps", 1, "fix")
        self.assertIsNone(b.take())
        b.add("lidar", 2, "cloud")
        self.assertEqual(b.take()["gps"], (1, "fix"))
        self.assertIsNone(b.take())

    def test_nearest_is_not_overwritten_by_an_older_sample(self):
        b = SensorBuffer(["camera", "imu"])
        for t in (1, 5, 2):
            b.add("imu", t, t)
        b.add("camera", 6, "frame")
        self.assertEqual(b.take()["imu"][0], 5)

    def test_bounded_buffer_and_equal_stamps(self):
        b = SensorBuffer(["gps"], capacity=2)
        for t, msg in [(9, "evicted"), (3, "old"), (3, "new")]:
            b.add("gps", t, msg)
        self.assertEqual(b.take()["gps"], (3, "new"))

    def test_invalid_stamp(self):
        with self.assertRaises(ValueError):
            SensorBuffer(["gps"]).add("gps", float("nan"), None)
