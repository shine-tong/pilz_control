#!/usr/bin/env python3
import rospy
import numpy as np
import open3d as o3d
import tf.transformations as tf

from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2
from std_msgs.msg import Header 

def load_binary_pointcloud(path):
    pts = np.fromfile(path, dtype=np.float32).reshape(-1, 3)
    return pts / 1000

def transform_pointcloud(points, trans, rotate, degrees=True):
    tx, ty, tz = trans
    roll, pitch, yaw = rotate
    
    if degrees:
        roll = np.deg2rad(roll)
        pitch = np.deg2rad(pitch)
        yaw = np.deg2rad(yaw)
    
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(roll), -np.sin(roll)],
        [0, np.sin(roll), np.cos(roll)]
    ])
    Ry = np.array([
        [np.cos(pitch), 0, np.sin(pitch)],
        [0, 1, 0],
        [-np.sin(pitch), 0, np.cos(pitch)]
    ])
    Rz = np.array([
        [np.cos(yaw), -np.sin(yaw), 0],
        [np.sin(yaw), np.cos(yaw), 0],
        [0, 0, 1]
    ])
    
    R = Rz @ Ry @ Rx    
    rotated = points @ R.T
    
    return rotated + np.array([tx, ty, tz])
        
if __name__ == "__main__":
    rospy.init_node("pub_pointcloud_node")
    file_path = "/home/tong/pliz_ws/data/pointcloud.txt"
    points = load_binary_pointcloud(file_path)
    
    trans = (3.5, -1.5, 0.0)
    rotate = (0.0, 0.0, 90.0)
    points = transform_pointcloud(points, trans, rotate)
    
    pub = rospy.Publisher("/pointcloud/output", PointCloud2, queue_size=1)
    rate = rospy.Rate(1)
    
    rospy.sleep(0.5)
    header = Header()
    header.stamp = rospy.Time.now()
    header.frame_id = "base_link"
    
    pointcloud_msg = pc2.create_cloud_xyz32(header, points)
    pub.publish(pointcloud_msg)
    rospy.loginfo("点云信息已发布")
    rospy.signal_shutdown('PointCloud published')