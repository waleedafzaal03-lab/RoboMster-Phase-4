"""Phase 4 pose EKF: odometry prediction and T3 bearing correction."""

import math
import numpy as np

from motion_model import predict, wrap_angle


class BearingEKF:
    """State [x, y, heading]; camera bearing is right-positive."""

    def __init__(self, state, covariance, tag_xy, Q, R,
                 camera_offset_xy=(0.0, 0.0), camera_yaw=0.0):
        self.x = np.asarray(state, dtype=float).copy()
        self.P = np.asarray(covariance, dtype=float).copy()
        self.Q = np.asarray(Q, dtype=float).copy()
        self.R = float(R)
        self.tag_x, self.tag_y = map(float, tag_xy)
        self.camera_x, self.camera_y = map(float, camera_offset_xy)
        self.camera_yaw = float(camera_yaw)

        if self.x.shape != (3,) or self.P.shape != (3, 3):
            raise ValueError("Expected a 3-state pose and 3x3 P")
        if self.Q.shape != (3, 3) or self.R <= 0:
            raise ValueError("Expected 3x3 Q and positive bearing R")
        if not all(np.isfinite(a).all()
                   for a in (self.x, self.P, self.Q)):
            raise ValueError("State, P and Q must be finite")

    def predict(self, vx, vy, wz, dt):
        """x- = f(x,u); P- = F P F' + G Q G'."""
        self.x, F, G = predict(self.x, vx, vy, wz, dt)
        self.P = F @ self.P @ F.T + G @ self.Q @ G.T
        self.P = (self.P + self.P.T) / 2.0
        return self.x.copy()

    def expected_bearing(self):
        """Return predicted right-positive bearing h(x) and Jacobian H."""
        x, y, heading = self.x
        c, s = math.cos(heading), math.sin(heading)

        camera_x = x + self.camera_x * c - self.camera_y * s
        camera_y = y + self.camera_x * s + self.camera_y * c
        dx = self.tag_x - camera_x
        dy = self.tag_y - camera_y
        distance_squared = dx * dx + dy * dy
        if distance_squared < 0.01:
            raise ValueError("Tag is too close for the bearing model")

        dcamera_x = -self.camera_x * s - self.camera_y * c
        dcamera_y = self.camera_x * c - self.camera_y * s

        expected = wrap_angle(
            heading + self.camera_yaw - math.atan2(dy, dx)
        )
        H = np.array([
            -dy / distance_squared,
             dx / distance_squared,
            1.0 + (dx * dcamera_y - dy * dcamera_x)
                  / distance_squared,
        ])
        return expected, H

    def correct_bearing(self, measured_bearing):
        """Wrapped innovation, Kalman gain, state and Joseph P update."""
        if not math.isfinite(measured_bearing):
            raise ValueError("Bearing must be finite")

        expected, H = self.expected_bearing()
        innovation = wrap_angle(measured_bearing - expected)
        S = float(H @ self.P @ H + self.R)
        if not math.isfinite(S) or S <= 0:
            raise ValueError("Invalid innovation variance")

        K = self.P @ H / S
        self.x += K * innovation
        self.x[2] = wrap_angle(self.x[2])

        I_KH = np.eye(3) - np.outer(K, H)
        self.P = (I_KH @ self.P @ I_KH.T
                  + np.outer(K, K) * self.R)
        self.P = (self.P + self.P.T) / 2.0
        return innovation, K.copy(), S
