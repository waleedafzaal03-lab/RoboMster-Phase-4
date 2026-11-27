"""Phase 4 curved pilot and bearing EKF. Motion is disabled by default."""

import csv
import math
import re
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Range

from bearing_ekf import BearingEKF
from curved_reference import sample
from experiment_config import (
    BEARING_STD_RAD, CAMERA_X_OFFSET_M, CAMERA_Y_OFFSET_M,
    CAMERA_YAW_OFFSET_RAD, ODOM_VX_STD_MPS, ODOM_VY_STD_MPS,
    ODOM_WZ_STD_RADPS, START_HEADING_STD_RAD, START_XY_STD_M,
    TAG_X_M, TAG_Y_M, TARGET_ID, TOF_SAFETY_ABORT_M,
)
from motion_model import wrap_angle
from path_controller import goal_errors, tracking_command
from safety_logic import MAX_PAUSE_S, decide
from tag_pose import detect_target


def stamp_s(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class Phase4Pilot(Node):
    COLUMNS = (
        "wall_stamp_s", "active_s", "state", "stop_reason",
        "odom_x_m", "odom_y_m", "odom_heading_rad",
        "ekf_x_m", "ekf_y_m", "ekf_heading_rad",
        "P_xx_m2", "P_yy_m2", "P_heading_rad2",
        "sigma_x_m", "sigma_y_m",
        "ref_x_m", "ref_y_m", "ref_heading_rad",
        "cmd_vx_mps", "cmd_vy_mps", "cmd_wz_radps",
        "odom_vx_mps", "odom_vy_mps", "odom_wz_radps",
        "tof_m", "tof_age_s", "tag_bearing_rad", "tag_age_s",
        "tag_camera_depth_m", "innovation_rad",
        "gain_x_m_per_rad", "gain_y_m_per_rad", "gain_heading",
        "bearing_updates", "goal_position_error_m", "goal_heading_error_rad",
        "odom_stamp_s", "tag_stamp_s",
    )

    def __init__(self):
        super().__init__("phase4_bearing_pilot")
        self.motion = bool(self.declare_parameter("enable_motion", False).value)
        self.label = str(self.declare_parameter("trial_label", "preview").value)
        self.test_stop_after_s = float(
            self.declare_parameter("test_stop_after_s", 0.0).value
        )
        if not 0.0 <= self.test_stop_after_s <= 10.0:
            raise ValueError("test_stop_after_s must be 0 to 10 seconds")
        if not re.fullmatch(r"[A-Za-z0-9_]{1,32}", self.label):
            raise ValueError("trial_label must contain only letters, numbers, _")
        if not (0 < TOF_SAFETY_ABORT_M < 0.222):
            raise ValueError("ToF emergency limit must be below measured goal reading")

        # Preview mode does not even create a /cmd_vel publisher.
        self.publisher = (self.create_publisher(Twist, "/cmd_vel", 10)
                          if self.motion else None)
        self.info = None
        self.odom = None  # (arrival_monotonic, header_stamp_s, message)
        self.tof = None   # (arrival_monotonic, metres)
        self.tag = None   # (arrival_monotonic, bearing, depth, header_stamp_s)
        self.origin = None  # Raw odometry pose at start.
        self.ekf = None
        self.last_odom_stamp = None
        self.last_odom_pose = None
        self.last_bearing_update = -float("inf")
        self.bearing_updates = 0
        self.innovation = float("nan")
        self.gain = np.full(3, np.nan)
        self.fault = None
        self.started = False
        self.finished = False
        self.stop_reason = ""
        self.pause_since = None
        self.active_s = 0.0
        self.start_wall = None
        self.last_tick = time.monotonic()
        self.created_at = self.last_tick
        self.last_state = None
        self.last_print = 0.0
        self.commanded = (0.0, 0.0, 0.0)

        folder = Path.home() / "robomaster_phase4/logs"
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / (f"{self.label}_{datetime.now():%Y%m%d_%H%M%S}.csv")
        self.log_file = path.open("w", newline="")
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(self.COLUMNS)

        self.create_subscription(CameraInfo, "/camera/camera_info", self.on_info, 10)
        self.create_subscription(Image, "/camera/image_color", self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Range, "/range_0", self.on_range,
                                 qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"Motion enabled: {self.motion}; log: {path}")

    def on_info(self, msg):
        self.info = msg

    def on_range(self, msg):
        value = float(msg.range)
        if math.isfinite(value) and msg.min_range <= value <= msg.max_range:
            self.tof = (time.monotonic(), value)

    def on_odom(self, msg):
        now = time.monotonic()
        stamp = stamp_s(msg.header)
        self.odom = (now, stamp, msg)
        if self.ekf is None or self.finished:
            return
        dt = stamp - self.last_odom_stamp
        if dt <= 0:
            return
        if dt > 0.5:
            self.fault = "ABORT_ODOM_GAP"
            return

        p = msg.pose.pose.position
        current = (float(p.x), float(p.y),
                   yaw_from_quaternion(msg.pose.pose.orientation))
        previous = self.last_odom_pose
        if previous is None or not all(math.isfinite(v) for v in current):
            self.fault = "ABORT_ODOM_INVALID"
            return

        dx = current[0] - previous[0]
        dy = current[1] - previous[1]
        c, s = math.cos(previous[2]), math.sin(previous[2])
        vx = (c * dx + s * dy) / dt
        vy = (-s * dx + c * dy) / dt
        wz = wrap_angle(current[2] - previous[2]) / dt
        if abs(vx) > 0.5 or abs(vy) > 0.5 or abs(wz) > 1.5:
            self.fault = "ABORT_ODOM_JUMP"
            return

        self.last_odom_stamp = stamp
        self.last_odom_pose = current
        self.ekf.predict(vx, vy, wz, dt)

    def on_image(self, msg):
        info = self.info
        if info is None or msg.encoding != "bgr8":
            return
        if (msg.width, msg.height) != (info.width, info.height):
            return
        image = np.frombuffer(msg.data, dtype=np.uint8)
        image = image.reshape(msg.height, msg.step)
        image = image[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        result = detect_target(image, info.k, info.d, TARGET_ID)
        if result is None:
            return
        now = time.monotonic()
        bearing, depth = result
        if self.ekf is not None and not self.finished:
            expected, _ = self.ekf.expected_bearing()
            if abs(wrap_angle(bearing - expected)) > 0.25:
                return  # Reject a clear bearing outlier; do not refresh tag age.
            if now - self.last_bearing_update >= 0.20:
                self.innovation, self.gain, _ = self.ekf.correct_bearing(bearing)
                self.last_bearing_update = now
                self.bearing_updates += 1
        self.tag = (now, bearing, depth, stamp_s(msg.header))

    def local_odom(self):
        if self.odom is None or self.origin is None:
            return None
        msg = self.odom[2]
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        x0, y0, yaw0 = self.origin
        dx, dy = p.x - x0, p.y - y0
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        return (c0 * dx + s0 * dy, -s0 * dx + c0 * dy,
                wrap_angle(yaw - yaw0))

    def command(self, vx=0.0, vy=0.0, wz=0.0):
        self.commanded = (float(vx), float(vy), float(wz))
        if self.publisher is not None and rclpy.ok():
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = self.commanded
            self.publisher.publish(msg)

    def finish(self, reason):
        if not self.finished:
            self.stop_reason = reason
            self.finished = True
            self.command()
            self.get_logger().info(f"{reason} | active={self.active_s:.2f} s")

    def tick(self):
        now = time.monotonic()
        dt = max(0.0, min(0.3, now - self.last_tick))
        self.last_tick = now
        if self.started and self.last_state == "TRACKING":
            self.active_s += dt

        tag_age = now - self.tag[0] if self.tag else float("inf")
        tof_age = now - self.tof[0] if self.tof else float("inf")
        odom_age = now - self.odom[0] if self.odom else float("inf")
        tof_m = self.tof[1] if self.tof else None

        if self.finished:
            state = self.stop_reason
            self.command()
        elif self.fault:
            state = self.fault
            self.finish(state)
        elif not self.started:
            self.command()
            if now - self.created_at > 15.0:
                state = "ABORT_START_TIMEOUT"
                self.finish(state)
            elif tof_age > 0.5:
                state = "WAIT_TOF"
            elif odom_age > 0.5:
                state = "WAIT_ODOM"
            elif tag_age > 0.35:
                state = "WAIT_TAG"
            elif tof_m <= TOF_SAFETY_ABORT_M:
                state = "SAFETY_TOF"
                self.finish(state)
            elif tof_m < 0.80:
                state = "ABORT_BAD_START_CLEARANCE"
                self.finish(state)
            elif abs(wrap_angle(self.tag[1] - (
                    CAMERA_YAW_OFFSET_RAD - math.atan2(
                        TAG_Y_M - CAMERA_Y_OFFSET_M,
                        TAG_X_M - CAMERA_X_OFFSET_M)))) > 0.20:
                state = "ABORT_BAD_START_BEARING"
                self.finish(state)
            else:
                raw = self.odom[2]
                p = raw.pose.pose.position
                self.origin = (p.x, p.y,
                               yaw_from_quaternion(raw.pose.pose.orientation))
                self.last_odom_stamp = self.odom[1]
                self.last_odom_pose = self.origin
                self.ekf = BearingEKF(
                    [0.0, 0.0, 0.0],
                    np.diag([START_XY_STD_M**2, START_XY_STD_M**2,
                             START_HEADING_STD_RAD**2]),
                    (TAG_X_M, TAG_Y_M),
                    np.diag([ODOM_VX_STD_MPS**2, ODOM_VY_STD_MPS**2,
                             ODOM_WZ_STD_RADPS**2]),
                    BEARING_STD_RAD**2,
                    (CAMERA_X_OFFSET_M, CAMERA_Y_OFFSET_M),
                    CAMERA_YAW_OFFSET_RAD,
                )
                self.started = True
                self.start_wall = now
                state = "STARTED"
        else:
            if self.test_stop_after_s and self.active_s >= self.test_stop_after_s:
                state = "TEST_STOP"
                self.finish(state)
            elif now - self.start_wall > 70.0:
                state = "ABORT_WALL_TIMEOUT"
                self.finish(state)
            else:
                state = decide(self.ekf.x, self.active_s, tof_m,
                               tof_age, odom_age, tag_age)
                if state.startswith("PAUSE_"):
                    if self.pause_since is None:
                        self.pause_since = now
                    self.command()
                    if now - self.pause_since > MAX_PAUSE_S:
                        state = "ABORT_" + state[6:] + "_LOST"
                        self.finish(state)
                else:
                    self.pause_since = None
                    if state == "TRACKING":
                        command, _ = tracking_command(self.ekf.x,
                                                       self.active_s, tof_m)
                        self.command(*command)
                    else:
                        self.finish(state)

        self.write_row(now, state, tof_m, tof_age, tag_age)
        if state != self.last_state or now - self.last_print > 1.0:
            pos_err = goal_errors(self.ekf.x)[0] if self.ekf else float("nan")
            self.get_logger().info(
                f"{state} | active={self.active_s:.1f}s | goal_err={pos_err:.3f}m"
                f" | ToF={tof_m if tof_m is not None else float('nan'):.3f}m"
                f" | cmd={self.commanded}"
            )
            self.last_print = now
        self.last_state = state

    def write_row(self, now, state, tof_m, tof_age, tag_age):
        raw = self.local_odom()
        pose = self.ekf.x if self.ekf else (None, None, None)
        P = self.ekf.P if self.ekf else None
        diag = np.diag(P) if P is not None else (None, None, None)
        sigma_x = math.sqrt(max(0.0, diag[0])) if P is not None else None
        sigma_y = math.sqrt(max(0.0, diag[1])) if P is not None else None
        reference = sample(self.active_s)[:3]
        errors = goal_errors(pose) if self.ekf else (None, None)
        twist = self.odom[2].twist.twist if self.odom else None
        self.writer.writerow([
            time.time(), self.active_s, state, self.stop_reason,
            *(raw or (None, None, None)), *pose,
            *diag, sigma_x, sigma_y, *reference, *self.commanded,
            *(tuple((twist.linear.x, twist.linear.y, twist.angular.z))
              if twist else (None, None, None)),
            tof_m, tof_age if self.tof else None,
            self.tag[1] if self.tag else None,
            tag_age if self.tag else None,
            self.tag[2] if self.tag else None,
            self.innovation, *self.gain, self.bearing_updates,
            *errors,
            self.odom[1] if self.odom else None,
            self.tag[3] if self.tag else None,
        ])
        self.log_file.flush()


def main():
    rclpy.init()
    node = Phase4Pilot()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        node.finish("MANUAL_STOP")
    finally:
        try:
            for _ in range(10):
                if rclpy.ok():
                    node.command()
                    time.sleep(0.05)
        except Exception:
            pass
        node.log_file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
