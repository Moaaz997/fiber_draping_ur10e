#!/usr/bin/env python3

import rospy
from ur10_fiber_draping.srv import TrajectoriesService, TrajectoriesServiceRequest

def service_client():
    rospy.init_node('service_client')
    rospy.wait_for_service('custom_service')

    try:
        custom_service = rospy.ServiceProxy('custom_service', TrajectoriesService)
        request=TrajectoriesServiceRequest(9,35,8.9,2)
        
        response = custom_service(request)
        
        rospy.loginfo("Service call successful, received variable trajectories:")
        
        for trajectory in response.trajectories:
            rospy.loginfo(f"Trajectory ID: {trajectory.id}")
            for point in trajectory.points:
                rospy.loginfo(f"  Point: ({point.x}, {point.y}, {point.z})")

    except rospy.ServiceException as e:
        rospy.logerr("Service call failed: %s", e)

if __name__ == "__main__":
    service_client()
