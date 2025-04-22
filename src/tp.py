#!/usr/bin/env python
import rospy
import numpy as np
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker 
from manipulator import Manipulator         
from common import *
from subtasks import Position3D
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation as R

class TaskPriority:
    def __init__(self):
        self.robot = Manipulator()
        self.q = self.robot.q

        self.goals = [
            np.array([0.1853, 0.1502, -0.1230]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([0.20,   0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055])
        ]
        self.goal_idx = 0
        self.wait_counter = 0
        self.goal_wait_steps = 100

        rospy.Subscriber('/swiftpro/joint_states', JointState, self.joint_state_callback)

        self.vel_pub = rospy.Publisher("/swiftpro/joint_velocity_controller/command", Float64MultiArray, queue_size=10)
        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)

        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.control_loop)

    def joint_state_callback(self, data):
        if data.name == ['swiftpro/joint1', 'swiftpro/joint2', 'swiftpro/joint3', 'swiftpro/joint4']:
            q = np.array(data.position).reshape(4, 1)
            self.q = q
            self.robot.update_joints(q)

    def solve_task_priority(self, tasks):
        P = np.eye(self.robot.getDOF())
        dq = np.zeros((self.robot.getDOF(), 1))
        self.robot.update(0.0, 0.0)
        for task in tasks:
            task.update(self.robot)
            J = task.getJacobian()
            err = task.getError()
            J_bar = J @ P
            J_DLS = DLS(J_bar, 0.1)
            J_pinv = np.linalg.pinv(J_bar)
            dq += J_DLS @ (err - J @ dq)
            P -= J_pinv @ J_bar

        dq = np.clip(dq, -0.3, 0.3)
        return dq.reshape(4, 1)

    def visualize_goal(self, goal):
        pose = PoseStamped()
        pose.header.frame_id = "swiftpro/manipulator_base_link"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = goal.flatten()
        self.goal_pub.publish(pose)

        marker = Marker()
        marker.header.frame_id = "swiftpro/manipulator_base_link"
        marker.header.stamp = rospy.Time.now()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = goal.flatten()
        marker.scale.x = marker.scale.y = marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

    def publish_EE_pose(self):
        T = self.robot.getEETransform()
        quat = R.from_matrix(T[:3, :3]).as_quat()
        p = PoseStamped()
        p.header.frame_id = "swiftpro/manipulator_base_link"
        p.header.stamp = rospy.Time.now()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = T[0, 3], T[1, 3], T[2, 3]
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = quat
        self.pose_EE_pub.publish(p)

    def control_loop(self, event):
        current_goal = self.goals[self.goal_idx].reshape(3, 1)
        task = Position3D("EE Position", current_goal, link=3)
        dq = self.solve_task_priority([task])

        self.q += (1.0 / 20.0) * dq
        self.robot.update_joints(self.q)
        self.publish_EE_pose()
        self.visualize_goal(current_goal)

        error = task.getError()
        print(error)
        if np.linalg.norm(error) < 0.01:
            self.wait_counter += 1
            if self.wait_counter >= self.goal_wait_steps:
                self.goal_idx = (self.goal_idx + 1) % len(self.goals)
                self.wait_counter = 0
        else:
            self.wait_counter = 0

        msg = Float64MultiArray()
        msg.data = dq.flatten().tolist()
        self.vel_pub.publish(msg)

def main():
    rospy.init_node('task_priority_node', anonymous=True)
    TaskPriority()
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
