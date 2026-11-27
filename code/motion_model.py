"""Phase 4 pose prediction from body-frame odometry velocities."""

import math
import numpy as np


def wrap_angle(angle):
    """Return an angle between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


def predict(state, vx, vy, wz, dt):
    """Return (predicted [x,y,heading], state Jacobian F, input Jacobian G).

    vx, vy: odometry velocity in the robot frame, metres/second
    wz: odometry turn rate, radians/second
    dt: time between odometry readings, seconds
    """
    state = np.asarray(state, dtype=float)
    values = (vx, vy, wz, dt)

    if state.shape != (3,) or not np.isfinite(state).all():
        raise ValueError("State must contain finite x, y, heading")
    if not all(math.isfinite(v) for v in values) or not 0 < dt <= 0.5:
        raise ValueError("Velocities must be finite; 0 < dt <= 0.5 s")

    x, y, heading = state
    c, s = math.cos(heading), math.sin(heading)
    world_vx = vx * c - vy * s
    world_vy = vx * s + vy * c

    next_state = np.array([
        x + world_vx * dt,
        y + world_vy * dt,
        wrap_angle(heading + wz * dt),
    ])

    # F = derivative of the motion model with respect to [x,y,heading].
    F = np.eye(3)
    F[0, 2] = (-vx * s - vy * c) * dt
    F[1, 2] = (vx * c - vy * s) * dt

    # G = derivative with respect to body-frame [vx,vy,wz].
    G = np.array([
        [c * dt, -s * dt, 0.0],
        [s * dt,  c * dt, 0.0],
        [0.0,     0.0,   dt],
    ])
    return next_state, F, G
