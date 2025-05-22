#!/usr/bin/env python

import rospy
import matplotlib.pyplot as plt
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf.transformations import euler_from_quaternion
from mobilemanipulator import MobileManipulator

# Globals
ee_positions = []
base_positions = []
q = None
base_state = None
robot = MobileManipulator()

# Callbacks
def joint_state_callback(msg):
    global q
    q = np.array(msg.position).reshape(4, 1)

def base_pose_callback(msg):
    global base_state
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
    _, _, yaw = euler_from_quaternion([
        msg.pose.pose.orientation.x,
        msg.pose.pose.orientation.y,
        msg.pose.pose.orientation.z,
        msg.pose.pose.orientation.w
    ])
    base_state = np.array([[x], [y], [yaw]])

    # Store for plotting
    base_positions.append([x, -y])
    if len(base_positions) > 2000:
        base_positions.pop(0)

def update_plot():
    global q, base_state, robot

    if q is None or base_state is None:
        return

    robot.update_joints(q, base_state)
    try:
        T = robot.getEETransform()
    except AttributeError:
        return

    ee_pos = T[:3, 3]
    ee_positions.append([ee_pos[0], -ee_pos[1]])
    if len(ee_positions) > 2000:
        ee_positions.pop(0)

    ax.clear()
    ax.set_title("XY Trajectories (NED Frame)")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.axis('equal')

    if base_positions:
        base_np = np.array(base_positions)
        ax.plot(base_np[:, 0], base_np[:, 1], 'b-', label="Base")

    if ee_positions:
        ee_np = np.array(ee_positions)
        ax.plot(ee_np[:, 0], ee_np[:, 1], 'r-', label="End Effector")

    ax.legend()
    plt.draw()
    plt.pause(0.01)

def listener():
    rospy.init_node('trajectory_plotter_xy', anonymous=True)
    rospy.Subscriber("/turtlebot/joint_states", JointState, joint_state_callback)
    rospy.Subscriber("/turtlebot/kobuki/odom", Odometry, base_pose_callback)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        update_plot()
        rate.sleep()

# Matplotlib setup
plt.ion()
fig, ax = plt.subplots()

if __name__ == '__main__':
    try:
        listener()
    except rospy.ROSInterruptException:
        pass