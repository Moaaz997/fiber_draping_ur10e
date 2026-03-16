#!/usr/bin/env python3
import rospy
import math
from ur10_fiber_draping.srv import DrapingService, DrapingServiceResponse
from ur10_fiber_draping.msg import Trajectory
from geometry_msgs.msg import Pose, PoseStamped, Point, Twist
from moveit_commander import MoveGroupCommander, RobotCommander, PlanningSceneInterface
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA, Bool
from tf.transformations import quaternion_from_euler
from trajectory_msgs.msg import JointTrajectoryPoint

# ── SETUP-SPECIFIC: measure and set these for your robot/workspace ───────────
# All positions are in metres in the robot base link (measured through moving the robot eef to these positions and reading tf from eef to base_link).
#
# RESIN_DIPPING_POSE: position of the brush tip inside the resin tray.
RESIN_X = 0.558
RESIN_Y = 0.042
RESIN_Z = -0.02

# RESIN_REMOVAL_POSES: waypoints used to wipe excess resin off the brush
# after each dip (move left → right → up-left → up-right).
RESIN_REMOVE_1 = (0.513, 0.042, 0.032)
RESIN_REMOVE_2 = (0.603, 0.042, 0.032)
RESIN_REMOVE_3 = (0.558, 0.067, 0.106)
RESIN_REMOVE_4 = (0.558, 0.125, 0.106)

# Yaw of the end-effector when approaching the resin tray (radians).
RESIN_YAW = -math.pi / 2
# ────────────────────────────────────────────────────────────────────────────

class DrapingServiceServer:

    def __init__(self):
        rospy.init_node('draping_service_server')
        self.robot = RobotCommander()
        self.arm = MoveGroupCommander("manipulator")  
        self.arm.set_num_planning_attempts(50)

        self.max_eef_velocity = 0.0
        self.average_eef_velocity= 0.0
        self.eef_velocity_counter= 0

        self.add_negative_z_obstacle()

        self.service = rospy.Service('/draping_service', DrapingService, self.handle_draping_request)

        # Marker publisher for RViz visualization
        self.marker_pub = rospy.Publisher('/trajectory_marker', Marker, queue_size=10)

        self.calc_eef_velocity_trigger = rospy.Publisher("/calculate_velocity", Bool, queue_size=10)
        
        rospy.Subscriber("/end_effector_velocity", Twist, self.eef_velocity_callback)


    def update_running_average(self, new_velocity):
        self.eef_velocity_counter += 1
        self.average_eef_velocity +=(new_velocity - self.average_eef_velocity)/self.eef_velocity_counter 
        
        
    def eef_velocity_callback(self, eef_velocity):
        linear_velocity = eef_velocity.linear

        resultant_velocity = math.sqrt(linear_velocity.x**2 + linear_velocity.y**2 + linear_velocity.z**2)

        if resultant_velocity> self.max_eef_velocity:
            self.max_eef_velocity = resultant_velocity

        self.update_running_average(resultant_velocity)
        

    
    def create_trajectory_marker(self, points, color):
        marker = Marker()
        marker.header.frame_id = "base_link"  
        marker.ns = "trajectory_markers"
        marker.id = 0  
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.02
        marker.scale.y = 0.02  

        marker.color = ColorRGBA(color[0], color[1], color[2], 1.0)  

        marker.lifetime = rospy.Duration(0)

        for point in points:
            p = self.point_to_pose(point).position
            marker.points.append(p)

        return marker

    def add_negative_z_obstacle(self):
        scene = PlanningSceneInterface()
        rospy.sleep(1)  

        obstacle_pose = PoseStamped()
        obstacle_pose.header.frame_id = "base_link"  
        obstacle_pose.pose.position.x = 0.0
        obstacle_pose.pose.position.y = 0.0
        obstacle_pose.pose.position.z = -0.03
        box_size = (2.0, 2.0, 0.01)  

        scene.add_box("negative_z_block", obstacle_pose, size=box_size)
        rospy.loginfo("Added virtual obstacle in the negative z-axis region.")
        rospy.sleep(1)  
    
    def set_model_ceilling(self, trajectories):
        ceilling = 0.0
        for trajectory in trajectories:
            for point in trajectory.points:
                if point.z > ceilling:
                    ceilling = point.z
        self.ceilling = ceilling
        rospy.loginfo("Ceiling is: %f", ceilling)
        return ceilling
  
    def entry_pose(self, trajectory):
        rospy.loginfo("moving to entry point")
        points = trajectory.points
        point = points[0]
        z_rot = 0
        if (points[0].y==points[-1].y):
            z_rot = -math.pi/2
        
        pose = Pose()
        pose.position.x = point.x
        pose.position.y = point.y
        pose.position.z = self.ceilling + 0.05
        quat = quaternion_from_euler( math.pi, 0, z_rot)
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]

        return pose
    
    def exit_pose(self):
        rospy.loginfo("moving to exit point")
        current_pose = self.arm.get_current_pose().pose

        current_pose.position.z = self.ceilling + 0.05

        return current_pose
    
    def _make_pose(self, x, y, z, roll=math.pi, pitch=0.0, yaw=RESIN_YAW):
        """Helper: build a Pose from position + RPY angles."""
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        quat = quaternion_from_euler(roll, pitch, yaw)
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]
        return pose

    def resin_pose(self):
        return self._make_pose(RESIN_X, RESIN_Y, RESIN_Z)

    def entry_resin_pose(self):
        return self._make_pose(RESIN_X, RESIN_Y, self.ceilling + 0.05)

    def remove_extra_resin_pose_1(self):
        rospy.loginfo("Getting rid of extra resin..")
        return self._make_pose(*RESIN_REMOVE_1)

    def remove_extra_resin_pose_2(self):
        return self._make_pose(*RESIN_REMOVE_2)

    def remove_extra_resin_pose_3(self):
        return self._make_pose(*RESIN_REMOVE_3)

    def remove_extra_resin_pose_4(self):
        return self._make_pose(*RESIN_REMOVE_4)
    
    def point_to_pose(self, point):
        pose = Pose()
        pose.position = point
        pose.orientation.x = 1
        pose.orientation.y = 0
        pose.orientation.z = 0
        pose.orientation.w = 0  
        return pose
    
    def points_to_trajectory(self, points):
        z_rot=0
        tilt_angle= math.atan(8.9/12.5) 
        poses = []
        if (points[0].y==points[-1].y):
            z_rot = -math.pi/2
        for point in points:
            x_tilt_angle=0
            y_tilt_angle=0
            pose= Pose()
            pose.position= point
            if (point.z==points[0].z==points[1].z):
                x_tilt_angle= 0
            elif (points[0].x<points[-1].x):
                x_tilt_angle= -tilt_angle
            elif (points[0].x>points[-1].x):
                x_tilt_angle= tilt_angle
            elif (points[0].y<points[-1].y):
                x_tilt_angle= -tilt_angle
            elif (points[0].y>points[-1].y):
                x_tilt_angle= tilt_angle
            quat = quaternion_from_euler( x_tilt_angle + math.pi, y_tilt_angle, z_rot)
            pose.orientation.x = quat[0]
            pose.orientation.y = quat[1]
            pose.orientation.z = quat[2]
            pose.orientation.w = quat[3]
            poses.append(pose)
        return poses
    
    def inter_trajectory_tilt_enhancer(self, trajectory_poses):
        enhanced_trajectory_poses = []
        for i in range(len(trajectory_poses)):
            current_pose = trajectory_poses[i]
            enhanced_trajectory_poses.append(current_pose)
            if current_pose.position.z == self.ceilling and current_pose.position.z != trajectory_poses[i + 1].position.z:
                inter_trajectory_pose = Pose()
                inter_trajectory_pose.position.x = current_pose.position.x
                inter_trajectory_pose.position.y = current_pose.position.y
                inter_trajectory_pose.position.z = current_pose.position.z + 0.02
                inter_trajectory_pose.orientation = trajectory_poses[i + 1].orientation
                enhanced_trajectory_poses.append(inter_trajectory_pose)
                next_pose = Pose()
                next_pose.position = current_pose.position
                next_pose.orientation = trajectory_poses[i + 1].orientation
                enhanced_trajectory_poses.append(next_pose)
        return enhanced_trajectory_poses
  
    def get_resin(self):
        rospy.loginfo("Getting resin..")
        self.move_to_point(self.entry_resin_pose())
        rospy.sleep(0.1)
        self.move_to_point(self.resin_pose()) 
        rospy.sleep(3)
        rospy.loginfo("Getting rid of extra resin..")
        self.move_to_point(self.remove_extra_resin_pose_1()) 
        rospy.sleep(1)
        self.move_to_point(self.remove_extra_resin_pose_2())
        rospy.sleep(1)
        self.move_to_point(self.remove_extra_resin_pose_3())
        self.move_to_point(self.remove_extra_resin_pose_4())
    
    def scale_trajectory_speed(self, plan, scale):
        """Scales the speed of a trajectory, including velocities and accelerations."""
        new_plan = plan

        for point in new_plan.joint_trajectory.points:

            point.time_from_start = point.time_from_start / scale

            point.velocities = list(point.velocities)
            point.accelerations = list(point.accelerations)

            for i in range(len(point.velocities)):
                point.velocities[i] *= scale
                point.accelerations[i] *= scale * scale  

            point.velocities = tuple(point.velocities)
            point.accelerations = tuple(point.accelerations)

        return new_plan


    def execute_trajectory(self, points, scale):
        rospy.loginfo("Processing trajectory with speed scaled to: %f", scale)

        poses = self.points_to_trajectory(points)
        waypoints = self.inter_trajectory_tilt_enhancer(poses)
        eef_step = 0.001

        self.arm.set_planner_id("RRTConnectkConfigDefault")
        self.arm.set_max_velocity_scaling_factor(0.1)
        self.arm.set_max_acceleration_scaling_factor(0.1)
        self.arm.set_planning_time(5.0)  

        max_retries = 3
        attempts = 0
        success = False
        while attempts < max_retries and not success:
            
            plan, fraction = self.arm.compute_cartesian_path(waypoints, eef_step, avoid_collisions=False)
            if fraction >= 1.0:
                success = True
            else:
                attempts += 1
                rospy.logwarn("Retrying Cartesian path planning. Attempt: %d", attempts)
                rospy.sleep(1.5)  # Small delay before retrying

        if not success:
            rospy.logwarn("Failed to compute full Cartesian path after retries.")
            return False
        
        scaled_plan= self.scale_trajectory_speed(plan=plan, scale=scale)


        if not self.arm.execute(scaled_plan, wait=True):
            rospy.logerr("Failed to execute Cartesian path.")
            return False

        color = [1.0, 0.0, 0.0]  
        trajectory_marker = self.create_trajectory_marker(points, color)
        self.marker_pub.publish(trajectory_marker)

        self.arm.clear_pose_targets()
        return True
        
    def move_to_point(self, pose):
        waypoints = [pose]
        eef_step = 0.005 

        max_retries = 3
        attempts = 0
        success = False
        while attempts < max_retries and not success:
            plan, fraction = self.arm.compute_cartesian_path(waypoints, eef_step, avoid_collisions=True)
            if fraction >= 1.0:
                success = True
            else:
                attempts += 1
                rospy.logwarn("Retrying Cartesian path planning. Attempt: %d", attempts)
                rospy.sleep(1)  

        if fraction < 1.0:
            rospy.logwarn("Only a partial Cartesian path was planned. Fraction: {:.2f}".format(fraction))

        success = self.arm.execute(plan, wait=True)
        if not success:
            rospy.logerr("Failed to execute Cartesian path.")
            return False
        
        self.arm.clear_pose_targets()
        return True

    def trajectory_length_calculator(self, points):
        length = 0
        for i in range(len(points)-1):
            x_difference = points[i].x - points[i+1].x
            y_difference = points[i].y - points[i+1].y
            z_difference = points[i].z - points[i+1].z
            length += math.sqrt(x_difference*x_difference + y_difference*y_difference + z_difference*z_difference)
        return length

    def handle_draping_request(self, req):
        rospy.loginfo("Received draping request with patch length: %f", req.paths_length_per_patch)
        length_accumalator = 0.0
        trajectories = req.trajectories

        self.set_model_ceilling(trajectories=trajectories)

        if not req.dry_run:
            self.get_resin()
            
        for trajectory in trajectories:
            rospy.loginfo("Accumilated path length: %f", length_accumalator)
            if length_accumalator >= req.paths_length_per_patch and not req.dry_run:
                self.get_resin()
                length_accumalator=0
            points = trajectory.points
            self.move_to_point(self.entry_pose(trajectory=trajectory))
            rospy.sleep(0.3)
            rospy.loginfo("Processing trajectory ID: %d", trajectory.id)
            if len(points)>3:
                self.calc_eef_velocity_trigger.publish(True)
                if points[0].z==self.ceilling:
                    execution_success= self.execute_trajectory(points=points, scale=req.long_trajectory_speed_scale)
                else:
                    execution_success= self.execute_trajectory(points=points, scale=req.short_trajectory_speed_scale)
                
                self.calc_eef_velocity_trigger.publish(False)
            else:
                continue
            rospy.loginfo("Top eef velocity yet: %f", self.max_eef_velocity)
            rospy.loginfo("Average eef velocity yet: %f", self.average_eef_velocity)

            if not execution_success:
                return DrapingServiceResponse(success=False)
            rospy.sleep(2)
            self.move_to_point(self.exit_pose())
            rospy.sleep(0.1)
            rospy.loginfo("Executed a path of length: %f", self.trajectory_length_calculator(trajectory.points))
            length_accumalator += self.trajectory_length_calculator(trajectory.points)
        return DrapingServiceResponse(success=True)


        

if __name__ == "__main__":
    server = DrapingServiceServer()
    rospy.spin()