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

        ####For time based goal switching
        self.goal_duration = rospy.Duration(10.0)  # time to stay at each goal (in seconds)
        self.goal_start_time = rospy.Time.now()


        # self.goals = [
        #     np.array([0.1853, 0.1502, -0.1230]),
        #     np.array([0.1701, 0.1561, -0.161]),
        #     np.array([0.20,   0.1968, -0.1000]),
        #     np.array([0.0656, 0.1760, -0.055])
        # ]

        # for testing
        self.goals = [

            #  x=0.3026, y=-0.1851, z=-0.1063
            np.array([0.05, -0.20, -0.05]),
            np.array([0.30, -0.2, -0.1]),
            np.array([0.40, 0.0, -0.20]),
            np.array([0.25, -0.3, -0.1]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([-0.20,   -0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055])
        ]


        # for Configuration3D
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
        self.tasks_log = None  # placeholder
        self.task_names = None # placeholder
        self.task_limits = None  # placeholder for dynamic joint limits
        self.joint_limit_tasks = []  # will hold references to JointLimits only





        rospy.on_shutdown(self.save_error_log)  # save error log on shutdown

        self.joint_state_topic = rospy.get_param("~joint_state_topic", "/swiftpro/joint_states")
        self.velocity_command_topic = rospy.get_param("~velocity_command_topic", "/swiftpro/joint_velocity_controller/command")
        # self.joint_names = rospy.get_param("~joint_names", ['swiftpro/joint1', 'swiftpro/joint2', 'swiftpro/joint3', 'swiftpro/joint4'])
        joint_names_str = rospy.get_param("~joint_names", "swiftpro/joint1,swiftpro/joint2,swiftpro/joint3,swiftpro/joint4")
        self.joint_names = joint_names_str.split(",")


        rospy.Subscriber(self.joint_state_topic, JointState, self.joint_state_callback)
        self.vel_pub = rospy.Publisher(self.velocity_command_topic, Float64MultiArray, queue_size=10)


        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        # self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        # self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)
        
        self.control_timer = rospy.Timer(rospy.Duration(0.05), self.control_loop)
        self.visualizer = rospy.Publisher("/vis_goal_n_pose",Float64MultiArray,queue_size=1)
    
    # def save_error_log(self):
    #     np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", self.error_log, delimiter=",")
    #     rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")

    # def save_error_log(self):
    #     tasks_array = np.array(self.tasks_log).T  # shape (time_steps, num_tasks)
    #     np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", tasks_array, delimiter=",")
    #     rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")

    def save_error_log(self):
        if self.tasks_log is None:
            rospy.logwarn("No task log data to save.")
            return

        # Flatten nested arrays to scalars
        clean_logs = []
        for log in self.tasks_log:
            # cleaned = [float(np.asscalar(np.array(x))) if isinstance(x, (list, np.ndarray)) else float(x) for x in log]
            cleaned = [float(np.array(x).item()) if isinstance(x, (list, np.ndarray)) else float(x) for x in log]

            clean_logs.append(cleaned)

        max_len = max(len(log) for log in clean_logs)
        padded_logs = [log + [0.0] * (max_len - len(log)) for log in clean_logs]

        tasks_array = np.array(padded_logs).T
        # np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", tasks_array, delimiter=",")
        header = ",".join(self.task_names)

        np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv",
                tasks_array,
                delimiter=",",
                header=header,
                comments='')
        
        if self.task_limits is not None:
            np.savetxt("/home/chibuzo/catkin_ws/src/intervention_project/task_limits.csv",
                    np.array(self.task_limits),
                    delimiter=",",
                    header="upper,upper_activation,lower,lower_activation",
                    comments='')
            
        rospy.loginfo("Saved error norm log to /home/chibuzo/catkin_ws/src/intervention_project/error_log.csv")

    def save_joint_limits_debug(self):
        for task in self.joint_limit_tasks:
            if hasattr(task, 'debug_log') and len(task.debug_log) > 0:
                fname = f"/home/chibuzo/catkin_ws/src/intervention_project/debug_joint{task.joint}_log.csv"
                np.savetxt(
                    fname,
                    np.array(task.debug_log),
                    delimiter=",",
                    header="joint_value,activation_state",
                    comments=''
                )
                rospy.loginfo(f"[TaskPriority] Saved joint {task.joint} debug log to {fname}")
            else:
                rospy.logwarn(f"[TaskPriority] No debug log found for joint {task.joint}")

    def joint_state_callback(self, data):
        if data.name == self.joint_names:
            q = np.array(data.position).reshape(4, 1)
            self.q = q
            #self.robot.update_joints(q)

    def solve_task_priority(self, tasks):
        P = np.eye(self.robot.getDOF())
        dq = np.zeros((self.robot.getDOF(), 1))
        self.robot.update(0.0, 0.0)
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

        dq *= 0.3 #np.clip(dq, -0.3, 0.3)

        # if not hasattr(self, 'tasks_log'):
        #     self.tasks_log = [[] for _ in range(len(tasks))]

        # if self.tasks_log is None:
        #     self.tasks_log = [[] for _ in range(len(tasks))]

        if self.tasks_log is None:
            self.tasks_log = [[] for _ in range(len(tasks))]
            self.task_names = [task.name for task in tasks]
        
        #####
        if self.task_limits is None:
            self.task_limits = []
            for task in tasks:
                if isinstance(task, JointLimits):
                    self.task_limits.append(task.activation.tolist())  # [0.5, 0.05, -0.5, 0.05]
                else:
                    self.task_limits.append([None, None, None, None])

        # for i, task in enumerate(tasks):
        #     if len(task.error_norm) > 0:
        #         self.tasks_log[i].append(task.error_norm[-1])
        #     else:
        #         self.tasks_log[i].append(0.0)

        # for i, task in enumerate(tasks):
        #     if len(task.error_norm) > 0:
        #         val = task.error_norm[-1]
        #         if isinstance(val, (list, np.ndarray)):
        #             val = float(np.linalg.norm(val))  # make scalar
        #         self.tasks_log[i].append(val)
        #     else:
        #         self.tasks_log[i].append(0.0)

        for i, task in enumerate(tasks):
            if isinstance(task, JointLimits):
                if len(task.debug_log) > 0:
                    val = task.debug_log[-1][0]  # log the joint position
                    self.tasks_log[i].append(val)
                else:
                    self.tasks_log[i].append(0.0)
            else:
                if len(task.error_norm) > 0:
                    val = task.error_norm[-1]
                    if isinstance(val, (list, np.ndarray)):
                        val = float(np.linalg.norm(val))  # make scalar
                    self.tasks_log[i].append(val)
                else:
                    self.tasks_log[i].append(0.0)



        return dq.reshape(4, 1)

    def control_loop(self, event):
        current_goal = self.goals[self.goal_idx].reshape(3, 1)
        # current_goal = self.goals[self.goal_idx].reshape(4, 1)
        tasks = [
            #[upper_limit, upper_activation, lower_limit, lower_activation]
            JointLimits(
                "Joint 1 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                0
            ),

            JointLimits(
                "Joint 2 limit",
                np.array([[0.0]]),
                np.array([0.4, 0.05, -0.5, 0.05]),
                1
            ),

            JointLimits(
                "Joint 3 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.1, 0.05]),
                2
            ),

            JointLimits(
                "Joint 4 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                3
            ),


            Position3D("EE Position", current_goal, self.robot, link=4),
            # Orientation3D("end effector orientation", np.array([0]), self.robot, link=4), 
            # Configuration3D("joint configuration", current_goal, self.robot, link=4),
            # JointPosition("Joint 1 position", np.array([0]).reshape(1,1), self.robot, joint=0)  # Ensure shape (1,1)
        ]
        
        self.joint_limit_tasks = [task for task in tasks if isinstance(task, JointLimits)]

        self.robot.update_joints(self.q)
        dq = self.solve_task_priority(tasks)

        for task in tasks:
            task.update(self.robot)

        
        T = self.robot.getEETransform()
        goal = current_goal.flatten() 
        T_flat = T.flatten()
        msg = Float64MultiArray(data=np.concatenate((goal, T_flat)).tolist())
        self.visualizer.publish(msg)

        # NEW: Print EE position
        pos = T[:3, 3]
        rospy.loginfo("Current EE position: x=%.4f, y=%.4f, z=%.4f", pos[0], pos[1], pos[2])

        error = tasks[-1].getError()
        # print(error)
        err_norm = np.linalg.norm(error)

        ### error log ###
        self.error_log.append(err_norm)


        # if err_norm < 0.01:
        #     self.wait_counter += 1
        #     if self.wait_counter >= self.goal_wait_steps:
        #         self.goal_idx = (self.goal_idx + 1) % len(self.goals)
        #         self.wait_counter = 0
        # else:
        #     self.wait_counter = 0

        elapsed_time = rospy.Time.now() - self.goal_start_time
        if elapsed_time > self.goal_duration:
            self.goal_idx = (self.goal_idx + 1) % len(self.goals)
            self.goal_start_time = rospy.Time.now()


        msg = Float64MultiArray()
        msg.data = dq.flatten().tolist()
        self.vel_pub.publish(msg)

def main():
    rospy.init_node('task_priority_node', anonymous=True)
    rospy.sleep(1)
    tp = TaskPriority()
    rospy.spin()
    tp.save_joint_limits_debug()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass