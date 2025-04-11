#!/usr/bin/env python
import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
import numpy as np
from scipy.spatial.transform import Rotation as R


class Manipulator():

    def __init__(self, theta, theta2, theta3, theta4):
        # joint angles
        self.theta = theta
        self.theta2 = theta2
        self.theta3 = theta3
        self.theta4 = theta4
        self.q = np.array([[theta], [theta2], [theta3], [theta4]])

        # link params
        self.a1 = 0.0132
        self.a2 = 0.1588
        self.a3 = 0.056
        self.d2 = 0.142
        self.a13 = self.a1 + self.a3
        self.tool_drop = 0.0385

        # goal list and tracking
        #Horizontal (radial) reach:
        # rmax​=a13+a2=0.0692+0.1588=0.228m
        #rmin​=a13−(d2+a2)=0.0692−(0.142+0.1588)=−0.2316m

        #Vertical reach:
        #Z range: -0.16 m to -0.05 m (below base frame)

        self.goals = [
            np.array([0.1853, 0.1502, -0.1230]),
            # np.array([0.11, 0.11, -0.03]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([0.20, 0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055]),
        ]
        self.goal_idx = 0

        self.wait_counter = 0  # add to track goal delay
        self.goal_wait_steps = 100

        # ros publishers/subscribers
        rospy.Subscriber('/swiftpro/joint_states', JointState, self.JointState_callback)
        self.joint_velocity_pub = rospy.Publisher("/swiftpro/joint_velocity_controller/command", Float64MultiArray, queue_size=10)
        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)

        # control loop timer
        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.run)  # 20 Hz

    def JointState_callback(self, data):
        if data.name == ['swiftpro/joint1', 'swiftpro/joint2', 'swiftpro/joint3', 'swiftpro/joint4']:
            self.theta, self.theta2, self.theta3, self.theta4 = data.position
            self.q = np.array([[self.theta], [self.theta2], [self.theta3], [self.theta4]])
            self.pose_EE()

    def pose_EE(self):
        T = self.Kinematics()
        rot = R.from_matrix(T[:3, :3])
        quat = rot.as_quat()

        p = PoseStamped()
        p.header.frame_id = "swiftpro/manipulator_base_link"
        p.header.stamp = rospy.Time.now()
        p.pose.position.x = T[0, 3]
        p.pose.position.y = T[1, 3]
        p.pose.position.z = T[2, 3]
        p.pose.orientation.x = quat[0]
        p.pose.orientation.y = quat[1]
        p.pose.orientation.z = quat[2]
        p.pose.orientation.w = quat[3]

        self.pose_EE_pub.publish(p)

    def Kinematics(self):
        a2 = self.a2
        d2 = self.d2
        a13 = self.a13
        tool_drop = self.tool_drop

        theta = self.theta
        theta2 = self.theta2
        theta3 = self.theta3
        theta4 = self.theta4

        val = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3) # common term
        x = val * np.cos(theta) #x-coordinate depends on joint1 (base rotation)
        y = val * np.sin(theta) #y-coordinate depends on joint1 (base rotation)
        z = -(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3)) #z-coordinate (vertical)
        yaw = theta + theta4 # Orientation (yaw = joint1 + joint4 rotation)
        cy = np.cos(yaw)
        sy = np.sin(yaw)

        T = np.array([
            [cy, -sy, 0, x],
            [sy,  cy, 0, y],
            [ 0,   0, 1, z],
            [ 0,   0, 0, 1]
        ])

        return T

    def Jacobian(self):
        a2 = self.a2
        d2 = self.d2
        a13 = self.a13

        theta = self.theta
        theta2 = self.theta2
        theta3 = self.theta3

        cos1 = np.cos(theta)
        sin1 = np.sin(theta)
        cos2 = np.cos(theta2)
        sin2 = np.sin(theta2)
        cos3 = np.cos(theta3)
        sin3 = np.sin(theta3)

        common = a13 - d2 * sin2 + a2 * cos3
        
        #linear velocity Jacobian
        Jv = np.array([
            [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
            [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
            [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
        ])

        #angular velocity Jacobian
        Jw = np.array([
            [0, 0, 0, 0], # no rotation around X or Y axes
            [0, 0, 0, 0],
            [1, 0, 0, 1] # rotation around Z axis (joint 4)
        ])

        return np.vstack((Jv, Jw))

    def DLS(self, A, damping):
        x = A @ A.T
        return A.T @ np.linalg.inv(x + damping**2 * np.identity(x.shape[0]))

    def send_velocity(self, velocities):
        msg = Float64MultiArray()
        msg.data = velocities.flatten().tolist()
        self.joint_velocity_pub.publish(msg)

    def run(self, event):
        T = self.Kinematics()
        J = self.Jacobian()
        J_pos = J[:3, :]
        pos = T[:3, 3].reshape(3, 1)

        goal = self.goals[self.goal_idx].reshape(3, 1)
        err = goal - pos

        dq = self.DLS(J_pos, 0.1) @ err
        s = np.max(np.abs(dq) / 0.1)
        if s > 1:
            dq = dq / s

        self.q += (1.0 / 60.0) * dq
        self.send_velocity(dq)

        # visualize goal
        pose = PoseStamped()
        pose.header.frame_id = "swiftpro/manipulator_base_link"
        pose.pose.position.x = goal[0, 0]
        pose.pose.position.y = goal[1, 0]
        pose.pose.position.z = goal[2, 0]
        self.goal_pub.publish(pose)

        marker = Marker()
        marker.header.frame_id = "swiftpro/manipulator_base_link"
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = goal[0, 0]
        marker.pose.position.y = goal[1, 0]
        marker.pose.position.z = goal[2, 0]
        marker.scale.x = marker.scale.y = marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        if np.linalg.norm(err) < 0.01:
            if self.wait_counter < self.goal_wait_steps:
                self.wait_counter += 1
                return
            self.wait_counter = 0
            self.goal_idx = (self.goal_idx + 1) % len(self.goals)

if __name__ == '__main__':
    try:
        rospy.init_node('kinematics_node', anonymous=True)
        Manipulator(0, 0, 0, 0)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
