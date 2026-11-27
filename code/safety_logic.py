"""Decide normal completion, temporary pauses, and safety aborts."""

import math

from experiment_config import TOF_SAFETY_ABORT_M
from path_controller import MAX_ACTIVE_TIME_S, goal_reached

MAX_TOF_AGE_S = 0.5
MAX_ODOM_AGE_S = 0.5
MAX_TAG_AGE_S = 0.35
MAX_PAUSE_S = 2.0


def decide(pose, active_time_s, tof_m, tof_age_s,
           odom_age_s, tag_age_s):
    """Return a named state; never treat a ToF abort as goal completion."""
    if tof_m is None or tof_age_s > MAX_TOF_AGE_S:
        return "PAUSE_TOF"
    if not math.isfinite(tof_m) or tof_m <= TOF_SAFETY_ABORT_M:
        return "SAFETY_TOF"
    if odom_age_s > MAX_ODOM_AGE_S:
        return "PAUSE_ODOM"
    if tag_age_s > MAX_TAG_AGE_S:
        return "PAUSE_TAG"
    if goal_reached(pose, active_time_s):
        return "GOAL_REACHED"
    if active_time_s >= MAX_ACTIVE_TIME_S:
        return "ABORT_TIMEOUT"
    return "TRACKING"
