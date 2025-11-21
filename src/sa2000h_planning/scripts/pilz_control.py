#!/usr/bin/env python3
import rospy
import json

from geometry_msgs.msg import Point
from moveit_msgs.msg import DisplayTrajectory
from trajectory_msgs.msg import JointTrajectory
from tf.transformations import quaternion_from_euler
from pilz_robot_programming import *

__REQUIRED_API_VERSION__ = "1"

class PilzControl:
    def __init__(self):
        rospy.loginfo("正在初始化 pilz_robot_programming...")
        self.robot = Robot(__REQUIRED_API_VERSION__)
        self.planning_group = "manipulator"
        self.reference_frame = "base_link"
        self.target_link = "link_tool"
        self.relative = False
        self.vel_scale = 0.4
        self.acc_scale = 0.4
        rospy.loginfo("初始化完成!")
        
        # 初始化记录轨迹相关参数
        self.recording = False
        self.traj_points = []
        self.joint_names = []
        
        rospy.Subscriber(
            "/move_group/display_planned_path",
            DisplayTrajectory,
            self.display_traj_callback,
            queue_size=1
        )
             
    def display_traj_callback(self, msg: DisplayTrajectory):
        """
        记录规划后的轨迹
        : param msg: DisplayTrajectory 类
        """
        if not self.recording:
            return
        
        traj: JointTrajectory = msg.trajectory[0].joint_trajectory
        if not self.joint_names:
            self.joint_names = traj.joint_names
             
        for idx, p in enumerate(traj.points):
            self.traj_points.append({
                "id": len(self.traj_points),
                "positions": list(p.positions)
            })
    
    def start_recording(self):
        """
        开始记录轨迹辅助函数
        """
        self.traj_points = []
        self.joint_names = []
        self.recording = True
        rospy.loginfo("开始记录轨迹...")
    
    def save_traj_json(self, file_path):
        """
        将规划结果转换为 json 格式并保存到本地目录
        :param file_path: json 文件保存目录
        """
        self.recording = False
        
        data = {
            "joint_names": self.joint_names,
            "points": []
        }
        
        for idx, point in enumerate(self.traj_points):
            data["points"].append({
                "id": idx,
                "positions": point["positions"]
            })
        json_string = json.dumps(data, indent=4)
    
        with open(file_path, "w") as f:
            f.write(json_string)
            
        rospy.loginfo(f"规划结果已保存到: {file_path}.")
        
    def move_PTP(self, target_joints: list):
        """
        PTP 点到点运动
        :param target_joints: 目标关节点
        """
        self.robot.move(Ptp(
            goal=target_joints,
            vel_scale=self.vel_scale,
            reference_frame=self.reference_frame,
            target_link=self.target_link
        ))
             
    def move_LIN(self, target_pose: list):
        """
        LIN 直线运动
        :param target_pose: 目标位姿 [x, y, z, roll, pitch, yaw]
        """
        q = quaternion_from_euler(target_pose[3], target_pose[4], target_pose[5])
        self.robot.move(Lin(
            goal=Pose(position=Point(target_pose[0], target_pose[1], target_pose[2]),
                      orientation=Quaternion(q[0], q[1], q[2], q[3])),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=self.vel_scale,
            acc_scale=self.acc_scale
        ))
        
    def move_CIRC(self, target_pose, via_pose):
        """
        CIRC 圆弧运动
        :param target_pose: 目标位姿 [x, y, z, roll, pitch, yaw]
        :param via_pose: 中间点 [x, y, z]
        """
        q = quaternion_from_euler(target_pose[3], target_pose[4], target_pose[5])
        self.robot.move(Circ(
            goal=Pose(position=Point(target_pose[0], target_pose[1], target_pose[2]),
                        orientation=Quaternion(q[0], q[1], q[2], q[3])),
            interim=Point(via_pose[0], via_pose[1], via_pose[2]),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=0.01,
            acc_scale=0.01
        ))
    
    def move_sequence(self, targets: list):
        """
        使用序列命令重复执行指定运动
        :param targets: 目标位姿列表 [[x, y, z, roll, pitch, yaw]...]
        """
        q = quaternion_from_euler(targets[1][3], targets[1][4], targets[1][5])
        sequence = Sequence()
        sequence.append(Ptp(
            goal=targets[0],
            vel_scale=self.vel_scale,
            reference_frame=self.reference_frame,
            target_link=self.target_link
        ))
        sequence.append(Lin(
            goal=Pose(position=Point(targets[1][0], targets[1][1], targets[1][2]),
                      orientation=Quaternion(q[0], q[1], q[2], q[3])),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=self.vel_scale,
            acc_scale=self.acc_scale
        ))
        self.robot.move(sequence)
    
    def move_blend_sequence(self, targets):
        """
        带 blend_radius 参数的序列运动
        :param targets: 目标位姿列表 [[x, y, z, roll, pitch, yaw]...]
        """
        q1 = quaternion_from_euler(targets[0][3], targets[0][4], targets[0][5])
        q2 = quaternion_from_euler(targets[1][3], targets[1][4], targets[1][5])
        blend_sequence = Sequence()
        blend_sequence.append(Lin(
            goal=Pose(position=Point(targets[0][0], targets[0][1], targets[0][2]),
                      orientation=Quaternion(q1[0], q1[1], q1[2], q1[3])),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=self.vel_scale,
            acc_scale=self.acc_scale
        ), blend_radius=0.0)
        blend_sequence.append(Lin(
            goal=Pose(position=Point(targets[1][0], targets[1][1], targets[1][2]),
                      orientation=Quaternion(q2[0], q2[1], q2[2], q2[3])),
            reference_frame=self.reference_frame,
            target_link=self.target_link,
            vel_scale=self.vel_scale,
            acc_scale=self.acc_scale
        ))
        
        self.robot.move(blend_sequence)
    
if __name__ == "__main__":
    rospy.init_node("pilz_control_node")
    file_path = "/home/tong/pliz_ws/src/sa2000h_planning/data/planresult_pliz.json"
    pilz_control = PilzControl()
    joints_target = [0.0, 0.0, 0.0, 0.0, 0.0, 1.58, 0.0]
    pose_target = [1.54, 0.0, 1.0, -3.11, -0.56, 3.11]
    pose_target1 = [1.54, 0.0, 0.8, -3.11, -0.56, 3.11]
    pose_target2 = [1.54, -0.5, 0.8, -3.11, -0.56, 3.11]
    pose_via = [1.7, -0.3, 0.8]
    targets = [joints_target, pose_target]
    targets1 = [pose_target, pose_target1]
    pilz_control.start_recording()
    pilz_control.move_PTP(joints_target)
    pilz_control.move_LIN(pose_target1)
    pilz_control.move_sequence(targets)
    pilz_control.move_PTP(joints_target)
    pilz_control.move_blend_sequence(targets1)
    # pilz_control.move_CIRC(pose_target2, pose_via)  # 该位置暂时无法求解
    pilz_control.move_PTP(joints_target)
    pilz_control.save_traj_json(file_path)