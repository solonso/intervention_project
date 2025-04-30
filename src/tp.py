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
from mobilemanipulator import MobileManipulator

class TaskPriority:
    def __init__(self):
        # self.robot = MobileManipulator()
        # self.robot = MobileManipulator(np.zeros((4, 1)), np.zeros((3, 1)))
        self.robot = MobileManipulator(
        initial_joint_angles=[0.0, 0.0, 0.0, 0.0],
        initial_base_pose=np.zeros((3, 1)))


        self.q = self.robot.q

        self.wheel_radius = 0.035
        self.wheel_base = 0.23

        self.goals = [
            np.array([0.1853, 0.1502, -0.1230]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([0.20,   0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055])
        ]

        self.goal_idx = 0
        self.wait_counter = 0
        self.goal_wait_steps = 150
        self.error_log = []

        rospy.on_shutdown(self.save_error_log)

        self.joint_state_topic = rospy.get_param("~joint_state_topic", "/swiftpro/joint_states")
        self.velocity_command_topic = rospy.get_param("~velocity_command_topic", "/swiftpro/joint_velocity_controller/command")
        joint_names_str = rospy.get_param("~joint_names", "swiftpro/joint1,swiftpro/joint2,swiftpro/joint3,swiftpro/joint4")
        self.joint_names = joint_names_str.split(",")

        rospy.Subscriber(self.joint_state_topic, JointState, self.joint_state_callback)
        self.vel_pub = rospy.Publisher(self.velocity_command_topic, Float64MultiArray, queue_size=10)
        self.wheel_pub = rospy.Publisher("/turtlebot/kobuki/commands/wheel_velocities", Float64MultiArray, queue_size=10)

        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        self.visualizer = rospy.Publisher("/vis_goal_n_pose", Float64MultiArray, queue_size=1)
        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.control_loop)

    def save_error_log(self):
        tasks_array = np.array(self.tasks_log).T
        np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", tasks_array, delimiter=",")
        rospy.loginfo("Saved error norm log to error_log.csv")

    def joint_state_callback(self, data):
        if data.name == self.joint_names:
            q = np.array(data.position).reshape(4, 1)
            self.q = q

    def solve_task_priority(self, tasks):
        P = np.eye(self.robot.getDOF())
        dq = np.zeros((self.robot.getDOF(), 1))
        # self.robot.update(0.0, 0.0)
        # self.robot.update(np.zeros((6, 1)), 0.0)
        self.robot.update(dq, dt=0.05)  # match control loop rate



        for task in tasks:
            task.update(self.robot)
            if task.isActive():
                J = task.getJacobian()
                err = task.getError()
                J_bar = J @ P
                J_DLS = DLS(J_bar, 0.01)
                J_pinv = np.linalg.pinv(J_bar)
                dq += J_DLS @ (err - J @ dq)
                P -= J_pinv @ J_bar

        dq *= 0.3

        if not hasattr(self, 'tasks_log'):
            self.tasks_log = [[] for _ in range(len(tasks))]

        for i, task in enumerate(tasks):
            if len(task.error_norm) > 0:
                self.tasks_log[i].append(task.error_norm[-1])
            else:
                self.tasks_log[i].append(0.0)

        return dq.reshape(self.robot.getDOF(), 1)

    def send_velocity(self, dq):
        joint_msg = Float64MultiArray()
        joint_msg.data = dq[2:, 0].tolist()
        self.vel_pub.publish(joint_msg)

        w = dq[0, 0]
        v = dq[1, 0]
        v_r = (2 * v + w * self.wheel_base) / (2 * self.wheel_radius)
        v_l = (2 * v - w * self.wheel_base) / (2 * self.wheel_radius)

        wheel_msg = Float64MultiArray()
        wheel_msg.data = [v_r, v_l]
        self.wheel_pub.publish(wheel_msg)

    def control_loop(self, event):
        current_goal = self.goals[self.goal_idx].reshape(3, 1)

        tasks = [
            Position3D("EE Position", current_goal, self.robot, link=4),
        ]
        
        self.robot.update_joints(self.q)
        dq = self.solve_task_priority(tasks)
        # Refresh stored joint configuration after update
        self.q = self.robot.q


        for task in tasks:
            task.update(self.robot)

        T = self.robot.getEETransform()
        goal = current_goal.flatten() 
        T_flat = T.flatten()
        msg = Float64MultiArray(data=np.concatenate((goal, T_flat)).tolist())
        self.visualizer.publish(msg)

        pos = T[:3, 3]
        rospy.loginfo("Current EE position: x=%.4f, y=%.4f, z=%.4f", pos[0], pos[1], pos[2])

        error = tasks[-1].getError()
        err_norm = np.linalg.norm(error)
        self.error_log.append(err_norm)

        if err_norm < 0.01:
            self.wait_counter += 1
            if self.wait_counter >= self.goal_wait_steps:
                self.goal_idx = (self.goal_idx + 1) % len(self.goals)
                self.wait_counter = 0
        else:
            self.wait_counter = 0

        self.send_velocity(dq)

def main():
    rospy.init_node('task_priority_node', anonymous=True)
    rospy.sleep(1)
    TaskPriority()
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass


# #!/usr/bin/env python
# import rospy
# import numpy as np
# from std_msgs.msg import Float64MultiArray
# from geometry_msgs.msg import PoseStamped
# from visualization_msgs.msg import Marker 
# from manipulator import Manipulator         
# from common import *
# from subtasks import *
# from sensor_msgs.msg import JointState
# from scipy.spatial.transform import Rotation as R 
# from mobilemanipulator import MobileManipulator

# class TaskPriority:
#     def __init__(self):
#         # self.robot = Manipulator()
#         self.robot = MobileManipulator()
#         self.q = self.robot.q

#         self.goals = [
#             np.array([0.1853, 0.1502, -0.1230]),
#             np.array([0.1701, 0.1561, -0.161]),
#             np.array([0.20,   0.1968, -0.1000]),
#             np.array([0.0656, 0.1760, -0.055])
#         ]

#         # for testing
#         # self.goals = [

#         #     #  x=0.3026, y=-0.1851, z=-0.1063
#         #     np.array([0.30, -0.2, -0.1]),
#         #     # np.array([0.40, 0.0, -0.20]),
#         #     # # np.array([0.25, -0.3, -0.1]),
#         #     # np.array([0.1701, 0.1561, -0.161]),
#         #     # np.array([-0.20,   -0.1968, -0.1000]),
#         #     # np.array([0.0656, 0.1760, -0.055])
#         # ]


#         # for Configuration3D
#         # self.goals = [
#         #     np.array([0.1853, 0.1502, -0.1230, np.pi/2]),
#         #     np.array([0.1701, 0.1561, -0.161, np.pi/2]),
#         #     np.array([0.20,   0.1968, -0.1000, np.pi/2]),
#         #     np.array([0.0656, 0.1760, -0.055, np.pi/2])
#         # ]

#         self.goal_idx = 0
#         self.wait_counter = 0
#         self.goal_wait_steps = 150

#         ### error log ###
#         self.error_log = []

#         rospy.on_shutdown(self.save_error_log)  # save error log on shutdown

#         self.joint_state_topic = rospy.get_param("~joint_state_topic", "/swiftpro/joint_states")
#         self.velocity_command_topic = rospy.get_param("~velocity_command_topic", "/swiftpro/joint_velocity_controller/command")
#         # self.joint_names = rospy.get_param("~joint_names", ['swiftpro/joint1', 'swiftpro/joint2', 'swiftpro/joint3', 'swiftpro/joint4'])
#         joint_names_str = rospy.get_param("~joint_names", "swiftpro/joint1,swiftpro/joint2,swiftpro/joint3,swiftpro/joint4")
#         self.joint_names = joint_names_str.split(",")


#         rospy.Subscriber(self.joint_state_topic, JointState, self.joint_state_callback)
#         self.vel_pub = rospy.Publisher(self.velocity_command_topic, Float64MultiArray, queue_size=10)


#         self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
#         # self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
#         # self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)
        
#         self.control_timer = rospy.Timer(rospy.Duration(0.05), self.control_loop)
#         self.visualizer = rospy.Publisher("/vis_goal_n_pose",Float64MultiArray,queue_size=1)
    
#     # def save_error_log(self):
#     #     np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", self.error_log, delimiter=",")
#     #     rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")

#     def save_error_log(self):
#         tasks_array = np.array(self.tasks_log).T  # shape (time_steps, num_tasks)
#         np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", tasks_array, delimiter=",")
#         rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")



#     def joint_state_callback(self, data):
#         if data.name == self.joint_names:
#             q = np.array(data.position).reshape(4, 1)
#             self.q = q
#             #self.robot.update_joints(q)

#     def solve_task_priority(self, tasks):
#         P = np.eye(self.robot.getDOF())
#         dq = np.zeros((self.robot.getDOF(), 1))
#         self.robot.update(0.0, 0.0)
#         for task in tasks:
#             task.update(self.robot)
#             if task.isActive():
#                 J = task.getJacobian()
#                 err = task.getError()
#                 J_bar = J @ P
#                 J_DLS = DLS(J_bar, 0.01)
#                 J_pinv = np.linalg.pinv(J_bar)
#                 dq += J_DLS @ (err - J @ dq)
#                 P -= J_pinv @ J_bar

#         dq *= 0.3 #scaling factor

#         if not hasattr(self, 'tasks_log'):
#             self.tasks_log = [[] for _ in range(len(tasks))]

#         for i, task in enumerate(tasks):
#             if len(task.error_norm) > 0:
#                 self.tasks_log[i].append(task.error_norm[-1])
#             else:
#                 self.tasks_log[i].append(0.0)

#         return dq.reshape(self.robot.getDOF(), 1)

#     def control_loop(self, event):
#         current_goal = self.goals[self.goal_idx].reshape(3, 1)
#         # current_goal = self.goals[self.goal_idx].reshape(4, 1)
#         tasks = [
#             #[upper_limit, upper_activation, lower_limit, lower_activation]
#             # JointLimits(
#             #     "Joint 1 limit",
#             #     np.array([[0.0]]),
#             #     np.array([0.5, 0.05, -0.5, 0.05]),
#             #     1
#             # ),

#             # JointLimits(
#             #     "Joint 2 limit",
#             #     np.array([[0.0]]),
#             #     np.array([0.5, 0.05, -0.5, 0.05]),
#             #     2
#             # ),

#             # JointLimits(
#             #     "Joint 3 limit",
#             #     np.array([[0.0]]),
#             #     np.array([0.5, 0.05, -0.5, 0.05]),
#             #     3
#             # ),

#             # JointLimits(
#             #     "Joint 4 limit",
#             #     np.array([[0.0]]),
#             #     np.array([0.5, 0.05, -0.5, 0.05]),
#             #     4
#             # ),
            
#             Position3D("EE Position", current_goal, self.robot, link=4),
#             # Orientation3D("end effector orientation", np.array([0]), self.robot, link=4), 
#             # Configuration3D("joint configuration", current_goal, self.robot, link=4),
#             # JointPosition("Joint 1 position", np.array([0]).reshape(1,1), self.robot, joint=0)  # Ensure shape (1,1)
#         ]
        
#         self.robot.update_joints(self.q)
#         dq = self.solve_task_priority(tasks)

#         for task in tasks:
#             task.update(self.robot)




    
#         T = self.robot.getEETransform()
#         goal = current_goal.flatten() 
#         T_flat = T.flatten()
#         msg = Float64MultiArray(data=np.concatenate((goal, T_flat)).tolist())
#         self.visualizer.publish(msg)

#         # NEW: Print EE position
#         pos = T[:3, 3]
#         rospy.loginfo("Current EE position: x=%.4f, y=%.4f, z=%.4f", pos[0], pos[1], pos[2])

#         error = tasks[-1].getError()
#         print(error)
#         err_norm = np.linalg.norm(error)

#         ### error log ###
#         self.error_log.append(err_norm)


#         if err_norm < 0.01:
#             self.wait_counter += 1
#             if self.wait_counter >= self.goal_wait_steps:
#                 self.goal_idx = (self.goal_idx + 1) % len(self.goals)
#                 self.wait_counter = 0
#         else:
#             self.wait_counter = 0

#         msg = Float64MultiArray()
#         msg.data = dq.flatten().tolist()
#         self.vel_pub.publish(msg)

# def main():
#     rospy.init_node('task_priority_node', anonymous=True)
#     rospy.sleep(1)
#     TaskPriority()
#     rospy.spin()

# if __name__ == '__main__':
#     try:
#         main()
#     except rospy.ROSInterruptException:
#         pass