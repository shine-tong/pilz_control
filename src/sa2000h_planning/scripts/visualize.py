#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import os
import json
import tf.transformations as tft
import math


def read_circles_from_json(file_path):
    """
    从JSON文件读取圆数据
    XYZ单位 mm -> m
    RPY单位 deg -> rad
    :param file_path: JSON文件路径
    :return: 列表 [[(x, y, z, qx, qy, qz, qw), ...], ...]
    """
    circles = []
    with open(file_path, 'r') as f:
        data = json.load(f)

    for weld in data.get("welds", []):
        circle_points = []

        # start 点
        start = weld.get("start")
        if start:
            xyz = [v * 0.001 for v in start[:3]]  # mm -> m
            rpy = [math.radians(v) for v in start[3:]]  # deg -> rad
            quat = tft.quaternion_from_euler(*rpy)
            circle_points.append(tuple(xyz + list(quat)))

        # mid 点
        for mid_point in weld.get("mid", []):
            xyz = [v * 0.001 for v in mid_point[:3]]
            rpy = [math.radians(v) for v in mid_point[3:]]
            quat = tft.quaternion_from_euler(*rpy)
            circle_points.append(tuple(xyz + list(quat)))

        # end 点
        end = weld.get("end")
        if end:
            xyz = [v * 0.001 for v in end[:3]]
            rpy = [math.radians(v) for v in end[3:]]
            quat = tft.quaternion_from_euler(*rpy)
            circle_points.append(tuple(xyz + list(quat)))

        if circle_points:
            circles.append(circle_points)
    return circles


def read_reference_points_from_json(file_path):
    """
    从JSON文件读取参考点（取 start 和 end 点）
    XYZ单位 mm -> m
    """
    ref_points = []
    with open(file_path, 'r') as f:
        data = json.load(f)

    for weld in data.get("welds", []):
        start = weld.get("start")
        end = weld.get("end")
        if start:
            ref_points.append(tuple(v * 0.001 for v in start[:3]))
        if end:
            ref_points.append(tuple(v * 0.001 for v in end[:3]))
    return ref_points


def visualize_circles_and_points_once(json_file, topic_name="/circle_markers", frame_id="base_link"):
    """
    可视化圆、参考点以及姿态（所有 Marker 只发布一次）
    """
    rospy.init_node('circle_visualizer', anonymous=True)
    pub = rospy.Publisher(topic_name, Marker, queue_size=100)
    rospy.sleep(0.5)  # 等待publisher初始化

    circles = read_circles_from_json(json_file)
    ref_points = read_reference_points_from_json(json_file)

    arrow_id = 2000  # XYZ轴Marker的起始ID

    # 发布圆和姿态箭头
    for idx, circle in enumerate(circles):
        # LINE_STRIP 圆
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = rospy.Time.now()
        marker.ns = "circles"
        marker.id = idx
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        for x, y, z, qx, qy, qz, qw in circle:
            pt = Point(x=x, y=y, z=z)
            marker.points.append(pt)
        if circle:
            # 闭合圆
            pt = Point(x=circle[0][0], y=circle[0][1], z=circle[0][2])
            marker.points.append(pt)

        marker.scale.x = 0.006
        marker.color.r = 0.5
        marker.color.g = 0.0
        marker.color.b = 0.5
        marker.color.a = 1.0
        pub.publish(marker)

        # 所有点姿态箭头
        for x, y, z, qx, qy, qz, qw in circle:
            rot_mat = tft.quaternion_matrix([qx, qy, qz, qw])
            origin = [x, y, z]

            axes = [
                ([1, 0, 0], (1, 0, 0)),  # X轴 红
                ([0, 1, 0], (0, 1, 0)),  # Y轴 绿
                ([0, 0, 1], (0, 0, 1)),  # Z轴 蓝
            ]

            for axis_vec, color in axes:
                axis_rotated = rot_mat[:3, :3].dot(axis_vec)
                arrow = Marker()
                arrow.header.frame_id = frame_id
                arrow.header.stamp = rospy.Time.now()
                arrow.ns = "axes"
                arrow.id = arrow_id
                arrow_id += 1
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.orientation.w = 1.0

                start = Point(*origin)
                end = Point(origin[0] + axis_rotated[0] * 0.05,
                            origin[1] + axis_rotated[1] * 0.05,
                            origin[2] + axis_rotated[2] * 0.05)
                arrow.points = [start, end]
                arrow.scale.x = 0.002
                arrow.scale.y = 0.004
                arrow.scale.z = 0.0
                arrow.color.r, arrow.color.g, arrow.color.b = color
                arrow.color.a = 1.0
                pub.publish(arrow)

    # 发布参考点
    marker_pts = Marker()
    marker_pts.header.frame_id = frame_id
    marker_pts.header.stamp = rospy.Time.now()
    marker_pts.ns = "reference_points"
    marker_pts.id = 1000
    marker_pts.type = Marker.SPHERE_LIST
    marker_pts.action = Marker.ADD
    marker_pts.pose.orientation.w = 1.0
    marker_pts.scale.x = marker_pts.scale.y = marker_pts.scale.z = 0.02
    marker_pts.color.r = 0.0
    marker_pts.color.g = 0.0
    marker_pts.color.b = 1.0
    marker_pts.color.a = 1.0
    for x, y, z in ref_points:
        marker_pts.points.append(Point(x=x, y=y, z=z))
    pub.publish(marker_pts)

    rospy.loginfo("All markers published.")
    rospy.spin()


if __name__ == "__main__":
    json_file = os.path.join("/home/tong/pliz_ws/src/sa2000h_planning/data/response_1763453655574.json")
    visualize_circles_and_points_once(json_file, frame_id="base_link")