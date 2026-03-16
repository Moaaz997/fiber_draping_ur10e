#!/usr/bin/env python3
import rospy
from ur10_fiber_draping.srv import DrapingService, DrapingServiceRequest
from ur10_fiber_draping.srv import TrajectoriesService, TrajectoriesServiceRequest

def trajectories_service_client(top_diameter, bottom_diameter, height, brush_size, brush_pressure):
    rospy.wait_for_service('trajectory_service')

    try:
        trajectory_service = rospy.ServiceProxy('trajectory_service', TrajectoriesService)
        
        request = TrajectoriesServiceRequest(top_diameter, bottom_diameter, height, brush_size, brush_pressure)
        
        response = trajectory_service(request)
        
        rospy.loginfo("Service call successful, received variable trajectories:")
        return response.trajectories  
    
    except rospy.ServiceException as e:
        rospy.logerr("Service call to 'trajectory_service' failed: %s", e)
        return None


def main():
    rospy.init_node('draping_service_client')


    top_diameter = rospy.get_param('~top_diameter', 9)
    bottom_diameter = rospy.get_param('~bottom_diameter', 34)
    height = rospy.get_param('~height', 8.9)
    brush_size = rospy.get_param('~brush_size', 2.5)
    brush_pressure_in_cm = rospy.get_param('~brush_pressure_in_cm', 2.5)


    paths_length_per_patch = rospy.get_param('~paths_length_per_patch', 0.2)
    long_trajectory_speed_scale =rospy.get_param('~long_trajectory_speed_scale', 1)
    short_trajectory_speed_scale =rospy.get_param('~short_trajectory_speed_scale', 1)
    dry_run =rospy.get_param('~dry_run', 1)
    


    rospy.wait_for_service('/draping_service')
    
    trajectories = trajectories_service_client(top_diameter, bottom_diameter, height, brush_size, brush_pressure_in_cm)
    for trajectory in trajectories:
            rospy.loginfo(f"Trajectory ID: {trajectory.id}")
            for point in trajectory.points:
                rospy.loginfo(f"  Point: ({point.x}, {point.y}, {point.z})")

    
    if trajectories is None:
        rospy.logerr("Failed to retrieve trajectories. Exiting.")
        return
    
    try:
        draping_service = rospy.ServiceProxy('/draping_service', DrapingService)

        request = DrapingServiceRequest(trajectories=trajectories,
                                        paths_length_per_patch=paths_length_per_patch,
                                        long_trajectory_speed_scale=long_trajectory_speed_scale,
                                        short_trajectory_speed_scale=short_trajectory_speed_scale,
                                        dry_run= dry_run)
        response = draping_service(request)
        rospy.loginfo("Draping service response: Success = %s", response.success)
        rospy.signal_shutdown(reason="Process was successfull")

    except rospy.ServiceException as e:
        rospy.logerr("Service call to '/draping_service' failed: %s", e)
        rospy.signal_shutdown()


if __name__ == '__main__':
    main()