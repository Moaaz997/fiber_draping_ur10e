#!/usr/bin/env python3

import rospy
from ur10_fiber_draping.ConicSection import ConicSection
from geometry_msgs.msg import Point
import numpy as np
from math import pi
from tf.transformations import quaternion_from_euler
from scipy.spatial.transform import Rotation as R
from ur10_fiber_draping.srv import TrajectoriesService, TrajectoriesServiceResponse
from ur10_fiber_draping.msg import Trajectory

# ── SETUP-SPECIFIC: measure and set these for your robot/workspace ──────────
# Translation of the 3D-printed mold origin in the robot base frame (units: cm).
# tx, ty: horizontal position of the mold centre on the table.
# tz_base: vertical offset from robot base to table surface minus mold height.
#          Formula: table_height_cm - mold_height_cm
#          (brush_pressure is subtracted at runtime to press the brush into the surface)
MOLD_TX_CM = 81.0
MOLD_TY_CM = 31.0
MOLD_TZ_BASE_CM = 9.0 - 8.9   # table_height - mold_height

# Rotation of the mold frame relative to the robot base frame (quaternion xyzw).
# Identity quaternion below means the mold axes are aligned with the robot base axes.
MOLD_QUAT_X = 0.0
MOLD_QUAT_Y = 0.0
MOLD_QUAT_Z = 0.0
MOLD_QUAT_W = 1.0
# ────────────────────────────────────────────────────────────────────────────


def transform_point_to_global_frame(point_in_local_frame, brush_pressure):

    tx, ty, tz = MOLD_TX_CM, MOLD_TY_CM, (MOLD_TZ_BASE_CM - brush_pressure)
    quat = quaternion_from_euler(0, 0, 0)
    qx, qy, qz, qw = MOLD_QUAT_X, MOLD_QUAT_Y, MOLD_QUAT_Z, MOLD_QUAT_W

    rotation = R.from_quat([qx, qy, qz, qw])
    rotation_matrix = rotation.as_matrix()

    translation_vector = np.array([tx, ty, tz])

    point_local = np.array(point_in_local_frame)
    point_global = rotation_matrix.dot(point_local) + translation_vector
   
    return point_global

def reformate_trajectories(trajectories_dict, brush_pressure):
    rospy.loginfo("Reformating Trajectories") 
    trajectories=[]
    for k,v in trajectories_dict.items():
        trajectory = Trajectory()
        trajectory.id = k
        for p in v:
            point_global = transform_point_to_global_frame(p, brush_pressure)
            point=Point(point_global[0]/100.0,point_global[1]/100.0,point_global[2]/100.0)
            trajectory.points.append(point)
        trajectories.append(trajectory)
    
    return trajectories

def handle_request(req):
    rospy.loginfo("Received request for variable number of trajectories.")
    top_diamter= req.top_diameter
    bottom_diamter= req.bottom_diameter
    height= req.height
    brush_size= req.brush_size
    
    cone = ConicSection(top_diamter, bottom_diamter, height, 500)
    cone.split_surface(brush_size)

    trajectories = reformate_trajectories(cone.trajectory_planer(), req.brush_pressure)
    for trajectory in trajectories:
        rospy.loginfo(f"Trajectory ID: {trajectory.id}")
        for point in trajectory.points:
            rospy.loginfo(f"  Point: ({point.x}, {point.y}, {point.z})")

    response = TrajectoriesServiceResponse()
    response.trajectories = trajectories
    return response

def service_server():
    rospy.init_node('trajectory_service_server')
    service = rospy.Service('trajectory_service', TrajectoriesService, handle_request)
    rospy.loginfo("Service server is ready to provide variable trajectories.")
    rospy.spin()

if __name__ == "__main__":
    service_server()