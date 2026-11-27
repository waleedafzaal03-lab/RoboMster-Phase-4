TARGET_ID = 3
TAG_EDGE_M = 0.073
TAG_LOWER_EDGE_HEIGHT_M = 0.253
WHEEL_RADIUS_M = 0.05
# Set only after checking ToF at the marked goal.
# Emergency abort only; goal ToF median was 0.222 m at 20 cm front gap.
TOF_SAFETY_ABORT_M = 0.19

WHEEL_NAMES = (
    "front_right_wheel_joint",
    "front_left_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
)

# Phase 4 floor coordinates; starting robot centre is (0, 0).
TAG_X_M = 2.350
TAG_Y_M = 0.700
GOAL_X_M = 2.005
GOAL_Y_M = 0.700

ROBOT_CENTRE_TO_FRONT_M = 0.145
GOAL_FRONT_GAP_M = 0.200

# Lens is approximately 3.2 to 3.5 cm behind body centre.
CAMERA_X_OFFSET_M = -0.0335
CAMERA_Y_OFFSET_M = 0.0000
# Provisional effective offset from the stationary start check.
CAMERA_YAW_OFFSET_RAD = 0.020954

# Pretrial noise settings. Review with the uncounted pilot; then lock.
# Q is covariance of body-frame odometry velocity errors [vx, vy, wz].
ODOM_VX_STD_MPS = 0.030
ODOM_VY_STD_MPS = 0.040
ODOM_WZ_STD_RADPS = 0.050

# R is the variance of one camera tag-bearing observation.
BEARING_STD_RAD = 0.020

# Uncertainty when manually placing the robot at the start mark.
START_XY_STD_M = 0.020
START_HEADING_STD_RAD = 0.035
