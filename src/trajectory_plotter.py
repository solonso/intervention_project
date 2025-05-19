#!/usr/bin/env python


import rospy
import matplotlib.pyplot as plt
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

# Data containers
ee_positions = []
base_positions = []

# Callback for EE pose (PoseStamped)
def ee_pose_callback(msg):
    x = msg.pose.position.x
    y = msg.pose.position.y
    ee_positions.append([x, y])
    if len(ee_positions) > 1000:
        ee_positions.pop(0)

# Callback for base pose (Odometry)
def base_pose_callback(msg):
    x = msg.pose.pose.position.x
    y = msg.pose.pose.position.y
    base_positions.append([x, y])
    if len(base_positions) > 1000:
        base_positions.pop(0)

# Plotting setup
plt.ion()
fig, ax = plt.subplots()
ee_line, = ax.plot([], [], 'r-', label="End Effector")
base_line, = ax.plot([], [], 'b-', label="Base")
# ax.set_xlim(-100, 100)
# ax.set_ylim(-100, 100)
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_title("EE and Base Trajectories")
ax.legend()

def update_plot(event=None):
    if ee_positions:
        ee_np = np.array(ee_positions)
        ee_line.set_data(ee_np[:, 0], ee_np[:, 1])
    if base_positions:
        base_np = np.array(base_positions)
        base_line.set_data(base_np[:, 0], base_np[:, 1])
    ax.relim()
    ax.autoscale_view()
    plt.draw()
    plt.pause(0.001)

# ROS node initialization
def listener():
    rospy.init_node('trajectory_plotter', anonymous=True)
    rospy.Subscriber("/pose_EE", PoseStamped, ee_pose_callback)
    rospy.Subscriber("/turtlebot/kobuki/odom", Odometry, base_pose_callback)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        update_plot()
        rate.sleep()

# Only run the node if this script is executed directly
if __name__ == '__main__':
    try:
        listener()
    except rospy.ROSInterruptException:
        pass
