"""Phase 4 goal test and bounded curved-path commands."""

import math

from curved_reference import DURATION_S, sample
from experiment_config import GOAL_X_M, GOAL_Y_M
from motion_model import wrap_angle

GOAL_POSITION_TOL_M = 0.025
GOAL_HEADING_TOL_RAD = 0.10
MAX_FORWARD_MPS = 0.14
MAX_SIDEWAYS_MPS = 0.05
MAX_TURN_RADPS = 0.25
NEAR_BOX_TOF_M = 0.60
NEAR_BOX_SPEED_MPS = 0.04
MAX_ACTIVE_TIME_S = 45.0


def limit(value, lower, upper):
    return max(lower, min(upper, value))


def goal_errors(state):
    x, y, heading = state
    position_error = math.hypot(GOAL_X_M - x, GOAL_Y_M - y)
    heading_error = abs(wrap_angle(heading))
    return position_error, heading_error


def goal_reached(state, active_time_s):
    """Normal completion uses estimated position and heading."""
    position_error, heading_error = goal_errors(state)
    return (
        active_time_s >= 0.70 * DURATION_S
        and position_error <= GOAL_POSITION_TOL_M
        and heading_error <= GOAL_HEADING_TOL_RAD
    )


def tracking_command(state, active_time_s, tof_m):
    """Return robot-frame (forward, sideways, turn) and reference pose."""
    x, y, heading = state
    ref_x, ref_y, ref_heading, ref_speed, ref_turn = sample(active_time_s)

    error_x = ref_x - x
    error_y = ref_y - y
    c, s = math.cos(heading), math.sin(heading)
    along = c * error_x + s * error_y
    sideways = -s * error_x + c * error_y
    heading_error = wrap_angle(ref_heading - heading)

    forward = limit(ref_speed + 0.55 * along, 0.0, MAX_FORWARD_MPS)
    lateral = limit(0.45 * sideways,
                    -MAX_SIDEWAYS_MPS, MAX_SIDEWAYS_MPS)
    turn = limit(ref_turn + 1.2 * heading_error,
                 -MAX_TURN_RADPS, MAX_TURN_RADPS)

    # Small remaining forward errors need enough speed to overcome friction.
    if along > GOAL_POSITION_TOL_M and 0 < forward < 0.025:
        forward = 0.025

    # Slow both translation directions near the box.
    if tof_m < NEAR_BOX_TOF_M:
        speed = math.hypot(forward, lateral)
        if speed > NEAR_BOX_SPEED_MPS:
            scale = NEAR_BOX_SPEED_MPS / speed
            forward *= scale
            lateral *= scale

    return (forward, lateral, turn), (ref_x, ref_y, ref_heading)
