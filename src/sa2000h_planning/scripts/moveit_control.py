#!/usr/bin/env python3
import os, sys
import time
import rospy
import moveit_commander
import numpy as np
import subprocess
import json
import math
import generator_jobfile

from moveit_commander import MoveGroupCommander
from geometry_msgs.msg import PoseStamped
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from moveit_msgs.msg import MoveItErrorCodes, RobotTrajectory
from pilz_robot_programming import *

__REQUIRED_API_VERSION__ = "1"

class MoveItControl:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        self.arm: MoveGroupCommander = moveit_commander.MoveGroupCommander('manipulator')
        
        self.arm.set_goal_joint_tolerance(0.0001)
        self.arm.set_goal_position_tolerance(0.0005)
        self.arm.set_goal_orientation_tolerance(0.1)
        
        self.end_effector_link = self.arm.get_end_effector_link()
        self.reference_frame = 'base_link'
        self.arm.set_pose_reference_frame(self.reference_frame)
        
        self.arm.set_planning_time(10.0)
        self.arm.allow_replanning(True)
        
        self.arm.set_max_acceleration_scaling_factor(1.0)
        self.arm.set_max_velocity_scaling_factor(1.0)
        
    def go_home(self):
        self.arm.set_named_target('home')
        rospy.loginfo('机器人正在移动至 home 点...')
        self.arm.go()
        rospy.loginfo('机器人到达 home 点.')
        self.get_current_pose()
        
    def check_joint_flip(slef, traj: RobotTrajectory):
        """
        检查特定关节的相邻轨迹点是否存在较大的角度变化
        """
        joint_name = "joint6"   # srdf 中所定义的关节
        threshold = math.pi / 2 # 90deg
        
        jt = traj.joint_trajectory
        try:
            idx = jt.joint_names.index(joint_name)
        except ValueError:
            rospy.logerr(f'关节不存在!')
            
        positions = [p.positions[idx] for p in jt.points]
        
        flipped = False
        for i in range(1, len(positions)):
            delta = abs(positions[i] - positions[i-1])
            if delta > threshold:
                rospy.logwarn(f'[{joint_name}角度翻转] point {i-1} → {i} | Δ = {delta:.3f} rad')
                flipped = True
                
        if flipped:
            rospy.logwarn(f"检测到 {joint_name} 发生大幅度翻转!")
        else:
            rospy.loginfo(f"{joint_name} 关节轨迹正常，无翻转.")
        
        return flipped
    
    def get_current_pose(self):
        pose = self.arm.get_current_pose(self.end_effector_link)
        x = pose.pose.position.x
        y = pose.pose.position.y
        z = pose.pose.position.z
        
        qx = pose.pose.orientation.x
        qy = pose.pose.orientation.y
        qz = pose.pose.orientation.z
        qw = pose.pose.orientation.w
        
        angle_rpy = euler_from_quaternion([qx, qy, qz, qw])
        roll = angle_rpy[0]
        pitch = angle_rpy[1]
        yaw = angle_rpy[2]
        
        rospy.loginfo(f'当前 [x, y, z]: {x, y, z}')
        rospy.loginfo(f'当前 [r, p, y]: {roll, pitch, yaw}')
        
    def construct_posestamped(self, input_pose):
        pose = PoseStamped()
        q = quaternion_from_euler(input_pose[3], input_pose[4], input_pose[5]) 
                
        pose.header.frame_id = 'linear_axis_base'
        pose.pose.position.x = input_pose[0]
        pose.pose.position.y = input_pose[1]
        pose.pose.position.z = input_pose[2]
        
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        
        return pose
        
    def move_target_pose(self, target_pose: list):
        self.arm.set_start_state_to_current_state()
        self.arm.set_pose_target(self.construct_posestamped(target_pose))
        
        max_retries = 5
        for i in range(max_retries):
            plan_result = self.arm.plan()
            success = plan_result[0]
            traj = plan_result[1]
            if success != MoveItErrorCodes.SUCCESS:
                rospy.logwarn(f"第{i+1}次规划失败，继续尝试…")
                continue
            
            if self.check_joint_flip(traj):
                rospy.logwarn(f"第{i+1}次规划出现 J6 翻转，重新规划…")
                continue
            
            rospy.loginfo(f"规划成功 (第{i+1}次)，且没有 J6 翻转!")
            self.arm.execute(traj)
            rospy.loginfo("执行完成.")
            return traj
        
        rospy.logerr("在最大次数内仍无法生成无翻转轨迹")
        return None
        
    def move_PTP(self, joints):
        self.arm.set_planning_pipeline_id("pilz_industrial_motion_planner")
        self.arm.set_planner_id("PTP")
        self.arm.set_start_state_to_current_state()
        self.arm.set_joint_value_target(joints)
        
        plan_result = self.arm.plan()
        success = plan_result[0]
        if success:
            rospy.loginfo("PTP 规划成功.")
            traj = plan_result[1]
            self.arm.execute(traj)
            rospy.loginfo("执行完成.")
        return traj
            
    def move_LIN(self, target_pose):
        self.arm.set_planning_pipeline_id("pilz_industrial_motion_planner")
        self.arm.set_planner_id("LIN")
        
        self.arm.set_start_state_to_current_state()
        self.arm.set_pose_target(self.construct_posestamped(target_pose))
        
        plan_result = self.arm.plan()
        success = plan_result[0]
        if success:
            rospy.loginfo("LIN 规划成功.")
            traj = plan_result[1]
            self.arm.execute(traj)
            rospy.loginfo("执行完成.")
        return traj

    def move_CIRC(self, via, target):
        goal = self.construct_posestamped(target)
        goal.header.stamp = rospy.Time(0)
        goal.pose.orientation = self.arm.get_current_pose(self.end_effector_link).pose.orientation         
        
def launch_rviz():
    rospy.loginfo('正在启动 MoveGroup 服务...')
    command = "roslaunch sa2000h_urdf_moveit_config demo.launch"
    subprocess.Popen(['gnome-terminal', '--', 'bash', '-c', command])
    time.sleep(5.0)
    
def save_traj_to_json(traj):
    ros_pkg_path = os.getenv("ROS_PACKAGE_PATH", None)
    if not ros_pkg_path:
        raise EnvironmentError("未设置 ROS_PACKAGE_PATH 环境变量")
    
    ros_ws = ros_pkg_path.split(":")[0]
    data_path = "sa2000h_planning/data/planresult.json"
    save_path = os.path.join(ros_ws, data_path)

    folder = os.path.dirname(save_path)
    if not os.path.exists(folder):
        os.makedirs(folder)

    data = {}
    jt = traj.joint_trajectory
    data = {
        "joint_names": jt.joint_names,
        "points": []
    }
    for idx, p in enumerate(jt.points):
        data["points"].append({
            "id": idx,              # 轨迹点编号
            "positions": list(p.positions)
        })
        
    with open(save_path, "w") as f:
        json.dump(data, f, indent=4)
    rospy.loginfo(f'规划结果已保存到{save_path}')
    
def main():
    launch_rviz()
    rospy.loginfo('MoveGroup 启动完毕!')
    rospy.loginfo('正在初始化路径规划模块...')
    rospy.init_node('moveit_control_node', anonymous=False)
    moveit_control = MoveItControl()
    # default_goal_pose = [0.5, 3.5, 1.5, 0.0, 0.0, 0.0]    # 测试外部轴联动
    default_via_pose = [1.34, 0.0, 0.86, -3.11, -0.56, 3.11]
    default_goal_pose = [1.54, 0.0, 1.16, -3.11, -0.56, 3.11]
    default_joint_values = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # [E1, J1, ..., J6]
    rospy.loginfo('路径规划模块初始化完成.')
    
    while not rospy.is_shutdown():
        moveit_control.go_home()
        time.sleep(1.0)
        try:
            user_input = input("输入目标姿态(使用空格分割,回车使用默认姿态)...\n")
            if not user_input:
                via_pose = default_via_pose
                goal_pose = default_goal_pose
                joint_values = default_joint_values
            else:
                vals = [float(v) for v in user_input.strip().split()]
                if len(vals) != 6:
                    rospy.logwarn("请输入正确的姿态!")
                    continue
                goal_pose = vals
        except ValueError:
            rospy.logwarn("输入无效, 请重新输入!")
            continue
        
        # moveit_control.move_PTP(joint_values)
        # moveit_control.move_LIN(goal_pose)
        traj = moveit_control.move_target_pose(goal_pose)
        if traj:
            save_traj_to_json(traj)
            generator_jobfile.run()
        else:
            rospy.logwarn("作业文件生成失败! 请检查 traj 是否存在...")
        time.sleep(0.5)
    
if __name__ == '__main__':
    main()