"""Smooth curved reference from the start to the Phase 4 goal."""

import math

from experiment_config import GOAL_X_M, GOAL_Y_M

DURATION_S = 26.0


def sample(elapsed_s):
    """Return desired (x, y, heading, forward_speed, turn_rate)."""
    elapsed_s = float(elapsed_s)
    if not math.isfinite(elapsed_s):
        raise ValueError("Elapsed time must be finite")

    tau = max(0.0, min(1.0, elapsed_s / DURATION_S))

    # Cubic forward progress: starts and ends at zero speed.
    u = 3.0 * tau**2 - 2.0 * tau**3
    du_dt = 6.0 * tau * (1.0 - tau) / DURATION_S
    x = GOAL_X_M * u
    x_dot = GOAL_X_M * du_dt

    # Sideways displacement bends the path; it is not a diagonal line.
    y = GOAL_Y_M * (3.0 * u**2 - 2.0 * u**3)
    dy_dx = (GOAL_Y_M / GOAL_X_M) * 6.0 * u * (1.0 - u)
    d2y_dx2 = (GOAL_Y_M / GOAL_X_M**2) * 6.0 * (1.0 - 2.0 * u)

    heading = math.atan(dy_dx)
    forward_speed = x_dot * math.sqrt(1.0 + dy_dx**2)
    turn_rate = x_dot * d2y_dx2 / (1.0 + dy_dx**2)
    return x, y, heading, forward_speed, turn_rate
