#!/usr/bin/env python3
import trimesh
import numpy as np
import open3d as o3d

save_dir = "/home/tong/pliz_ws/data"

def stl_to_pointcloud():
    mesh = trimesh.load(f"{save_dir}/workpiece.STL")
    points = mesh.sample(50000 * 2).astype(np.float32)
    binary_data = points.tobytes()
    
    with open(f"{save_dir}/pointcloud.txt", "wb") as f:
        f.write(binary_data)
        
    print('转换成功!')
    
def visualize_pointcloud():
    points = np.fromfile(f"{save_dir}/pointcloud.txt", dtype=np.float32).reshape(-1, 3)
    
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    
    o3d.visualization.draw_geometries([pcd])
        
if __name__ == '__main__':
    stl_to_pointcloud()
    visualize_pointcloud()