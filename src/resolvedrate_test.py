#!/usr/bin/env python
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
import numpy as np
from manipulator import Manipulator
from scipy.spatial.transform import Rotation as R
from common import *

class ResolvedRateController:
    def __init__(self):
        self.manipulator = Manipulator(0, 0, 0, 0)
        self.q = self.manipulator.q

        self.goals = [
            np.array([0.1853, 0.1502, -0.1230]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([0.20, 0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055]),
        ]
        self.goal_idx = 0
        self.wait_counter = 0
        self.goal_wait_steps = 100

        rospy.Subscriber('/swiftpro/joint_states', JointState, self.joint_state_callback)
        self.joint_velocity_pub = rospy.Publisher("/swiftpro/joint_velocity_controller/command", Float64MultiArray, queue_size=10)
        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)
        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.run)

    def joint_state_callback(self, data):
        if data.name == ['swiftpro/joint1', 'swiftpro/joint2', 'swiftpro/joint3', 'swiftpro/joint4']:
            q = np.array(data.position).reshape(4, 1)
            self.q = q
            self.manipulator.update_joints(q)
            self.publish_pose()

    def publish_pose(self):
        T = self.manipulator.kinematics_chain()[-1]
        quat = R.from_matrix(T[:3, :3]).as_quat()
        p = PoseStamped()
        p.header.frame_id = "swiftpro/manipulator_base_link"
        p.header.stamp = rospy.Time.now()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = T[0, 3], T[1, 3], T[2, 3]
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = quat
        self.pose_EE_pub.publish(p)

    # def DLS(self, A, damping):
    #     x = A @ A.T
    #     return A.T @ np.linalg.inv(x + damping**2 * np.identity(x.shape[0]))

    def send_velocity(self, velocities):
        msg = Float64MultiArray()
        msg.data = velocities.flatten().tolist()
        self.joint_velocity_pub.publish(msg)

    def run(self, event):
        # Initialize transformation
        self.manipulator.update(np.zeros((4, 1)), 0)

        T = self.manipulator.kinematics_chain()[-1] #
        J = self.manipulator.Jacobian_chain()
        J_pos = J[:3, :]
        pos = T[:3, 3].reshape(3, 1)
        goal = self.goals[self.goal_idx].reshape(3, 1)
        err = goal - pos

        dq = DLS(J_pos, 0.1) @ err
        s = np.max(np.abs(dq) / 0.1)
        if s > 1:
            dq = dq / s

        self.q += (1.0 / 60.0) * dq
        self.manipulator.update_joints(self.q)
        self.send_velocity(dq)
        self.visualize_goal(goal)
        print(err)
        if np.linalg.norm(err) < 0.01:
            if self.wait_counter < self.goal_wait_steps:
                self.wait_counter += 1
                return
            self.wait_counter = 0
            self.goal_idx = (self.goal_idx + 1) % len(self.goals)

    def visualize_goal(self, goal):
        pose = PoseStamped()
        pose.header.frame_id = "swiftpro/manipulator_base_link"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = goal.flatten()
        self.goal_pub.publish(pose)

        marker = Marker()
        marker.header.frame_id = "swiftpro/manipulator_base_link"
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = goal.flatten()
        marker.scale.x = marker.scale.y = marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

if __name__ == '__main__':
    rospy.init_node('resolved_rate_controller')
    ResolvedRateController()
    rospy.spin()
