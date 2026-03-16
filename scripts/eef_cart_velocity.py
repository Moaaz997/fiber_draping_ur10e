#!/usr/bin/env python3
import rospy
from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from moveit_commander import MoveGroupCommander
import numpy as np

class VelocityTrackingNode:
    def __init__(self):
        rospy.init_node("velocity_tracking_node")

        rospy.Subscriber("/calculate_velocity", Bool, self.calculate_velocity_callback)
        rospy.Subscriber("/joint_states", JointState, self.joint_state_callback)

        self.velocity_pub = rospy.Publisher("/end_effector_velocity", Twist, queue_size=10)

        self.arm = MoveGroupCommander("manipulator")  
        self.calc_velocity = False
        self.last_joint_state = None

    def calculate_velocity_callback(self, msg):
        self.calc_velocity = msg.data



    def joint_state_callback(self, msg):

        if self.calc_velocity==True:
            if self.last_joint_state:
                dt = (msg.header.stamp - self.last_joint_state.header.stamp).to_sec()

                if dt > 0:
                    joint_velocities = np.array(list(msg.velocity))
                    jacobian = np.array(self.arm.get_jacobian_matrix(list(msg.position)))
                    try:
                        ee_velocity = np.dot(jacobian, joint_velocities)
                    except ValueError as error:
                        rospy.logerr_once("Could not retrieve join velocities!")
                        return 

                    velocity_msg = Twist()
                    velocity_msg.linear.x, velocity_msg.linear.y, velocity_msg.linear.z = ee_velocity[:3]
                    velocity_msg.angular.x, velocity_msg.angular.y, velocity_msg.angular.z = ee_velocity[3:]
                    self.velocity_pub.publish(velocity_msg)
            
            self.last_joint_state = msg

if __name__ == "__main__":
    try:
        tracking_node = VelocityTrackingNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
