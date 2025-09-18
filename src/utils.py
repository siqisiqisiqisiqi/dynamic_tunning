import numpy as np
import rospy

offset = 115


def angle_thres(yaw):
    while yaw > 180 + offset:
        yaw = yaw - 360
    while yaw < offset - 180:
        yaw = yaw + 360
    return yaw


def create_robot_pose(x, y, z, theta):
    """
    Create a homogeneous transformation matrix from position and rotation (about Z-axis).

    Parameters:
    x, y, z : float  -> Translation in meters
    theta   : float  -> Rotation about the Z-axis in radians

    Returns:
    numpy.ndarray (4x4) -> Homogeneous transformation matrix
    """
    cos_t = np.cos(theta)
    sin_t = np.sin(theta)

    T_robot = np.array([
        [cos_t, -sin_t, 0, x],
        [sin_t, cos_t, 0, y],
        [0, 0, 1, z],
        [0, 0, 0, 1]
    ], dtype=np.float32)
    rospy.loginfo(f"T value is {T_robot}.")
    return T_robot
