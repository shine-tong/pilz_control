#!/usr/bin/env python3
import math
import rospy

from geometry_msgs.msg import Point
from pilz_robot_programming import *

__REQUIRED_API_VERSION__ = "1"

class PilzControl:
    def __init__(self):
        rospy.loginfo("正在初始化 pilz_robot_programming...")
        self.robot = Robot(__REQUIRED_API_VERSION__)
        self.planning_group = "manipulator"
        self.relative = False
        self.reference_frame = "base_link"
        self.target_link = "link_tool"
        self.vel_scale = 0.4
        self.acc_scale = 0.4
        rospy.loginfo("初始化完成!")
        
    def move_PTP(self, target_joints: list):
        self.robot.move(Ptp(
            goal=joint_target,
            vel_scale=self.vel_scale,
            reference_frame=self.reference_frame,
            target_link=self.target_link
        ))
        
    def move_LIN(self, target_pose: list):
        self.robot.move(Lin(
            goal=Pose(position=Point(target_pose[0],target_pose[1],target_pose[2]),
                      orientation=from_euler(target_pose[3],target_pose[4],target_pose[5])),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=self.vel_scale,
            acc_scale=self.acc_scale
        ))
        
    def move_CIRC(self, target_pose, via_pose):
        pass
    
    def move_blend_sequence(self, target_poses):
        pass
        
        
    
if __name__ == "__main__":
    rospy.init_node("pilz_control_node")
    pilz_control = PilzControl()
    joint_target = [0.0, 0.0, 0.0, 0.0, 0.0, 1.58, 0.0]
    pose_target = [1.54, 0.0, 1.0, -3.11, -0.56, 3.11]
    pilz_control.move_PTP(joint_target)
    # pilz_control.move_LIN(pose_target)