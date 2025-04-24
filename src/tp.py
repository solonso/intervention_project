#!/usr/bin/env python
import rospy
import numpy as np
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker 
from manipulator import Manipulator         
from common import *
from subtasks import *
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

        # self.goals = [
        #     np.array([0.1853, 0.1502, -0.1230, np.pi/2]),
        #     np.array([0.1701, 0.1561, -0.161, np.pi/2]),
        #     np.array([0.20,   0.1968, -0.1000, np.pi/2]),
        #     np.array([0.0656, 0.1760, -0.055, np.pi/2])
        # ]

        self.goal_idx = 0
        self.wait_counter = 0
        self.goal_wait_steps = 150

        ### error log ###
        self.error_log = []

        rospy.on_shutdown(self.save_error_log)  # save error log on shutdown


        rospy.Subscriber('/swiftpro/joint_states', JointState, self.joint_state_callback)

        self.vel_pub = rospy.Publisher("/swiftpro/joint_velocity_controller/command", Float64MultiArray, queue_size=10)
        # self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        # self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        # self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)
        
        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.control_loop)
        self.visualizer = rospy.Publisher("/vis_goal_n_pose",Float64MultiArray,queue_size=1)
    
    def save_error_log(self):
        np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", self.error_log, delimiter=",")
        rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")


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
            if task.isActive():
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

    def control_loop(self, event):
        current_goal = self.goals[self.goal_idx].reshape(3, 1)
        # current_goal = self.goals[self.goal_idx].reshape(4, 1)
        tasks = [
            JointLimits(
                "Joint 1 limit",
                np.array([-0.5, 0.5]),
                np.array([0.01, 0.04]),
                0,         # joint_num
                self.robot
            ),

            Position3D("EE Position", current_goal, self.robot, link=4),
            # Orientation3D("end effector orientation", np.array([0]), self.robot, link=4), 
            # Configuration3D("joint configuration", current_goal, self.robot, link=4),
            # JointPosition("Joint 1 position", np.array([0]).reshape(1,1), self.robot, joint=3)  # Ensure shape (1,1)
        ]
        dq = self.solve_task_priority(tasks)

        self.q += (1.0 / 20.0) * dq
        self.robot.update_joints(self.q)
        # self.visualizer.publish()
        # msg = Float64MultiArray(data=[current_goal,self.robot.getEETransform])
        # self.visualizer.publish(msg)
        T = self.robot.getEETransform()
        goal = current_goal.flatten() 
        # msg = Float64MultiArray(data=goal)
        pose = T[:3, 3]
        msg = Float64MultiArray(data=np.concatenate((goal, pose)).tolist())

        self.visualizer.publish(msg)

        error = tasks[0].getError()
        print(error)
        err_norm = np.linalg.norm(error)

        ### error log ###
        self.error_log.append(err_norm)

        if err_norm < 0.01:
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