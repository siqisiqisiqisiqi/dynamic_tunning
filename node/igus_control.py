#!/usr/bin/env python3

import sys
import os

current = os.path.dirname(os.path.realpath(__file__))
parent = os.path.dirname(current)
sys.path.insert(1, parent)

import rospy
import numpy as np
from numpy.linalg import norm
from std_msgs.msg import String
from dynamic_reconfigure.server import Server
from dynamic_tunning.cfg import MyParamsConfig
from std_srvs.srv import Trigger, TriggerResponse

from src.igus_driver import IgusDriverEncoder
from igus_fruit_packaging.msg import RobotFeedback
from src.utils import angle_thres, create_robot_pose


class IgusController():
    def __init__(self):
        rospy.init_node("igus_controller")

        # Init robot feedback subscribers
        rospy.Subscriber("/actual_position", RobotFeedback,
                         self.get_robot_data)
        # Init igus message publisher to control the robot
        self.robot_pub = rospy.Publisher("igus_message", String, queue_size=10)

        # Init server
        rospy.Service('/save_pose', Trigger, self.save_robot_pose)
        rospy.Service('/append_pose', Trigger, self.append_robot_pose)

        # Init igus driver
        self.encoder = IgusDriverEncoder()

        # system home in millimeter
        self.home = np.array([0, 0, 280])
        self.actual_pose = None
        self.append_pose = None
        self.end_effector_pose = []

        # system frequency
        self.rate = rospy.Rate(10)

    def save_robot_pose(self, req):
        rospy.loginfo("Saving robot end-effector pose...")
        if len(self.end_effector_pose) > 0:
            np.save(f"{parent}/EIH_calibration/robot_pose.npy",
                    self.end_effector_pose)
        return TriggerResponse(success=True, message="Pose saved successfully!")

    def append_robot_pose(self, req):
        rospy.loginfo("Append robot end-effector pose...")
        self.end_effector_pose.append(self.append_pose)
        return TriggerResponse(success=True, message="Pose appended successfully!")

    def dynamic_call_back(self, config, level):
        rospy.loginfo(
            """Reconfigure Request: {x_axis}, {y_axis}, {z_axis}, {yaw_axis}""".format(**config))
        x = config.x_axis
        y = config.y_axis
        z = config.z_axis
        yaw = angle_thres(config.yaw_axis)
        target_p = np.array([x, y, z])
        self.robot_move(target_p, yaw)
        self.append_pose = create_robot_pose(x, y, z, yaw * np.pi / 180)
        return config

    def get_robot_data(self, data):
        self.actual_pose = [data.x, data.y, data.z, data.yaw]

    def robot_move(self, p, yaw: int = 0):
        # desired grasp pose in millimeter
        move_message = self.encoder.cartesian_move(p, yaw)

        # In case losing the message
        for i in range(2):
            self.robot_pub.publish(move_message)
            rospy.sleep(0.05)

        desired_pose = [*p, yaw]
        while norm(np.array(self.actual_pose) - np.array(desired_pose)) > 3:
            rospy.sleep(0.05)

    def gripper_open(self):
        message = self.encoder.gripper(D21=1)
        self.robot_pub.publish(message)
        rospy.sleep(0.5)

    def gripper_open_release(self):
        message = self.encoder.gripper(D21=0)
        self.robot_pub.publish(message)
        rospy.sleep(0.5)

    def gripper_close_release(self):
        message = self.encoder.gripper(D20=0)
        self.robot_pub.publish(message)
        rospy.sleep(1)

    def gripper_close(self):
        message = self.encoder.gripper(D20=1)
        self.robot_pub.publish(message)
        rospy.sleep(1)

    def run(self):
        rospy.loginfo(
            f"Robot will start in 3 seconds, make sure no one is around!")
        rospy.sleep(3)

        self.robot_move(self.home)
        self.srv = Server(MyParamsConfig, self.dynamic_call_back)

        while not rospy.is_shutdown():

            self.rate.sleep()


if __name__ == "__main__":
    print("start the igus controller")
    client = IgusController()
    rospy.sleep(1)
    client.run()
