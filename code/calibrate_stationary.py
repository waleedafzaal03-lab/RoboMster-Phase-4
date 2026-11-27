"""Record stationary T3 bearing and odometry noise; sends no commands."""

import csv
import statistics
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from experiment_config import TARGET_ID
from tag_pose import detect_target

DURATION_S = 20.0

rclpy.init()
node = rclpy.create_node("phase4_stationary_calibration")
data = {"info": None, "images": 0, "matched": 0,
        "tag": [], "odom": []}

def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9

def on_info(msg):
    data["info"] = msg

def on_image(msg):
    data["images"] += 1
    info = data["info"]
    if info is None or msg.encoding != "bgr8":
        return
    if (msg.width, msg.height) != (info.width, info.height):
        return
    data["matched"] += 1

    image = np.frombuffer(msg.data, dtype=np.uint8)
    image = image.reshape(msg.height, msg.step)
    image = image[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    result = detect_target(image, info.k, info.d, TARGET_ID)
    if result is not None:
        bearing, camera_depth = result
        data["tag"].append((stamp_s(msg.header),
                            bearing, camera_depth))

def on_odom(msg):
    twist = msg.twist.twist
    data["odom"].append((
        stamp_s(msg.header),
        twist.linear.x, twist.linear.y, twist.angular.z,
    ))

node.create_subscription(CameraInfo, "/camera/camera_info", on_info, 10)
node.create_subscription(
    Image, "/camera/image_color", on_image, qos_profile_sensor_data
)
node.create_subscription(
    Odometry, "/odom", on_odom, qos_profile_sensor_data
)

print(f"Recording stationary sensors for {DURATION_S:.0f} seconds...")
try:
    end = time.monotonic() + DURATION_S
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    node.destroy_node()
    rclpy.try_shutdown()

folder = Path.home() / "robomaster_phase4/logs"
folder.mkdir(parents=True, exist_ok=True)
session = datetime.now().strftime("%Y%m%d_%H%M%S")

for name, header, rows in (
    ("tag", ("stamp_s", "bearing_rad", "camera_depth_m"), data["tag"]),
    ("odom", ("stamp_s", "vx_mps", "vy_mps", "wz_radps"), data["odom"]),
):
    path = folder / f"stationary_{name}_{session}.csv"
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(header)
        writer.writerows(rows)
    print("Saved:", path)

print("Images received:", data["images"])
print("Images with matching calibration:", data["matched"])
print("T3 detections:", len(data["tag"]))
print("Odometry samples:", len(data["odom"]))

if len(data["tag"]) >= 2:
    bearings = [row[1] for row in data["tag"]]
    print(f"Bearing median: {statistics.median(bearings):.6f} rad")
    print(f"Bearing SD: {statistics.stdev(bearings):.6f} rad")

if len(data["odom"]) >= 2:
    for index, label in ((1, "vx"), (2, "vy"), (3, "wz")):
        values = [row[index] for row in data["odom"]]
        print(f"{label} stationary SD: "
              f"{statistics.stdev(values):.6f}")
