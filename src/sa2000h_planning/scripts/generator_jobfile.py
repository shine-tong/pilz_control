#!/usr/bin/env python3
import os
import json
import math
import rospy

def generate_jobfile_to_json(
    json_file_path,
    job_file_path,
    speed='',
    zone='',
    tool='',
    refsys=''
):
    """
    根据 JSON 文件生成机器人作业文件(txt格式)
    JSON positions顺序: [E1, J1, J2, J3, J4, J5, J6]
    作业文件顺序: EPOINTJ(J1-J6, E1-E6)
    """
    with open(json_file_path, 'r') as jf:
        data = json.load(jf)
        
    points = data.get("points", [])
    
    with open(job_file_path, 'w') as f:
        for idx, point in enumerate(points):
            pose = point.get("positions", [])
            if len(pose) < 7:
                raise ValueError("positions 数据长度不足7: 必须包含 E1 + J1-J6")
            
            j_positions_deg = [round(math.degrees(p), 3) for p in pose[1:7]]
            e_positions_mm = [round(pose[0] * 1000,3)] + [0.0]*5

            epj_name = f"epj{idx}"
            epj_line = f"{epj_name} :=EPOINTJ({', '.join(map(str,j_positions_deg))}, {', '.join(map(str,e_positions_mm))});"
            f.write(epj_line + "\n")
        f.write("\n")
        
        for idx, _ in enumerate(points):
            epj_name = f"epj{idx}"
            mjoint_line = f"MJOINT({epj_name}, {speed}, {zone}, {tool}"
            if refsys:
                mjoint_line += f", {refsys}"
            mjoint_line += ")"
            f.write(mjoint_line + "\n")
    rospy.loginfo(f"机器人作业文件已生成: {job_file_path}")

def file_path():
    ros_pkg_path = os.getenv("ROS_PACKAGE_PATH", None)
    if not ros_pkg_path:
        raise EnvironmentError("未设置 ROS_PACKAGE_PATH 环境变量")
    
    ros_ws = ros_pkg_path.split(":")[0]
    json_path = "sa2000h_planning/data/planresult.json"
    job_path = "sa2000h_planning/data/TEST.txt"
    output_json_file_path = os.path.join(ros_ws, json_path)
    output_job_file_path = os.path.join(ros_ws, job_path)
    
    return output_json_file_path, output_job_file_path
    
def run():
    speed = 'v50perc'
    zone = 'fine'
    tool = 'tool0'
    refsys = 'wbj0'
    json_file_path, job_file_path = file_path()
    
    generate_jobfile_to_json(
        json_file_path,
        job_file_path,
        speed,
        zone,
        tool,
        refsys
    )
    
# if __name__ == '__main__':
#     run()