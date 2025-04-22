#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation as R
from std_msgs.msg import Float64MultiArray
import numpy as np

class Visualizer:
    def __init__(self): 
        rospy.init_node('trajectory_visualizer', anonymous=True)
        # self.robot = robot
        self.marker_pub = rospy.Publisher("/visualization_marker", Marker, queue_size=1)
        self.goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=1)
        # self.pose_EE_pub = rospy.Publisher("/pose_EE", PoseStamped, queue_size=1)
        rospy.Subscriber("/vis_goal_n_pose", Float64MultiArray, self.vis_cb, queue_size=1)
   
    def vis_cb(self, msg):
        data = np.array(msg.data)
        goal = data[:3]
        # T = data[3:19].reshape(4, 4)
        self.visualize_goal(goal)
        # self.publish_EE_pose(T)


    def visualize_goal(self, goal):
        goal = np.array(goal).flatten()

        # PoseStamped goal
        pose = PoseStamped()
        pose.header.frame_id = "swiftpro/manipulator_base_link"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = goal[0]
        pose.pose.position.y = goal[1]
        pose.pose.position.z = goal[2]
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 1.0
        self.goal_pub.publish(pose)

        # Marker goal
        marker = Marker()
        marker.header.frame_id = "swiftpro/manipulator_base_link"
        marker.header.stamp = rospy.Time.now()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = goal[0]
        marker.pose.position.y = goal[1]
        marker.pose.position.z = goal[2]
        marker.pose.orientation.x = 0.0
        marker.pose.orientation.y = 0.0
        marker.pose.orientation.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.01
        marker.scale.y = 0.01
        marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration(0)
        self.marker_pub.publish(marker)

    # TODO: Need Revisions
    # def publish_EE_pose(self,T):  
    #     # T = self.robot.getEETransform()
    #     quat = R.from_matrix(T[:3, :3]).as_quat()
    #     quat /= np.linalg.norm(quat)
    #     p = PoseStamped()
    #     p.header.frame_id = "swiftpro/manipulator_base_link"
    #     p.header.stamp = rospy.Time.now()
    #     p.pose.position.x, p.pose.position.y, p.pose.position.z = T[0, 3], T[1, 3], T[2, 3]
    #     p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = quat
    #     self.pose_EE_pub.publish(p)

if __name__ == '__main__':
    vis = Visualizer()
    rospy.spin()