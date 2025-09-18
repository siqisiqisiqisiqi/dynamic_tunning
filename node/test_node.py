#!/usr/bin/env python3
import rospy

from dynamic_reconfigure.server import Server
from dynamic_tunning.cfg import MyParamsConfig

def callback_test(config, level):
    # rospy.loginfo("""Reconfigure Request: {x_axis}, {y_axis},\ 
    #       {z_axis}, {yaw_axis}""".format(**config))
    rospy.loginfo(f"config value is {config.x_axis}")
    return config

if __name__ == "__main__":
    rospy.init_node("test_node", anonymous = False)

    srv = Server(MyParamsConfig, callback_test)
    rospy.spin()