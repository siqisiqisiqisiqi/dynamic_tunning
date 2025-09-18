import numpy as np

robot_pose = "./EIH_calibration/robot_pose.npy"
data = np.load(robot_pose)

print(data)