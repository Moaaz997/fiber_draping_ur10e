#!/usr/bin/env python3

import rospy
from ur10_fiber_draping.ConicSection import ConicSection  

def main():
    rospy.init_node('my_node')
    cone = ConicSection(9.0, 35.0, 8.9, 3.0)
    cone.trajectory_planer()
    print(cone.trajectories[1])
    print(cone.trajectories[2])
    print(cone.trajectories[3])
    rospy.loginfo("done")
    rospy.spin()

if __name__ == "__main__":
    main()
