import numpy as np
from tasks import Task
import rospy

# Define ANSI color codes for terminal output
YELLOW = '\033[93m'
RED = '\033[91m'
GREEN = '\033[92m'
RESET = '\033[0m'


'''
    Subclass of Task, representing the 3D position task.
'''
class Position3D(Task):
   
    def __init__(self, name, desired, robot, link):
        super().__init__(name, desired.reshape(3, 1))  # Ensure shape
        self.num_joints = robot.getDOF()
        self.J = np.zeros((3, self.num_joints))
        self.err = np.zeros((3, 1))
        self.link = link
        self.error_norm = []
        self.active = True

    def update(self, robot):
        self.J = robot.getLinkJacobian(self.link)[0:3]
        T = robot.getLinkTransformation(self.link)[0:3]
        sigma = T[:3, 3].reshape(3, 1)
        self.err = self.getDesired().reshape(3,1) - sigma.reshape(3,1)
        self.error_norm.append(np.linalg.norm(self.err))


class Orientation3D(Task):
    def __init__(self, name, desired, robot, link):  # with link index
        """
        Initialize the Orientation3D task.

        Args:
        name (str): Title of the task.
        desired (numpy.ndarray): Desired orientation.
        link (int): The link number.
        """
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()  # number of joints
        self.J = np.zeros((1, self.num_joints))  # initialize Jacobian
        self.link = link  # store selected link index
        self.err = np.array([0]) # initialize error
        self.active = True  # task is active

    def update(self, robot):  
        self.J = robot.getLinkJacobian(self.link)[-1, :].reshape(1, self.num_joints)  # update Jacobian
        angle = np.arctan2(robot.getLinkTransformation(self.link)[1, 0], robot.getLinkTransformation(self.link)[0, 0])  # compute orientation
        self.err = self.getDesired() - angle  # compute orientation error
        self.error_norm.append(np.linalg.norm(self.err))  # store error norm


class Configuration3D(Task):
    def __init__(self, name, desired, robot, link):  # with link index
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()  # number of joints
        self.J = np.zeros((len(desired), self.num_joints))  # initialize Jacobian
        self.link = link  # store selected link index
        self.err = np.zeros((len(desired),1))  # initialize error
        self.active = True  # task is active
    
    def update(self, robot):
        self.J[:len(self.sigma_d)-1, :] = robot.getLinkJacobian(self.link)[:len(self.sigma_d)-1, :]
        self.J[-1, :] = robot.getLinkJacobian(self.link)[-1, :].reshape(1, 4)  # Update orientation Jacobian
        position = robot.getLinkTransformation(self.link)[:3, -1].reshape(3,1)
        orientation = np.arctan2(robot.getLinkTransformation(self.link)[1, 0],
                                robot.getLinkTransformation(self.link)[0, 0])
        sigma = np.vstack([position, [[orientation]]])
        self.err = self.getDesired() - sigma
        self.error_norm.append(np.linalg.norm(self.err))

class JointPosition(Task):
    def __init__(self, name, desired, robot, joint=0):  # default joint is 0
        super().__init__(name, desired)
        self.joint = joint  # selected joint index
        self.num_joints = robot.getDOF()  # number of joints
        self.J = np.zeros((1, self.num_joints))  # initialize jacobian
        self.err = np.zeros((1, 1))  # initialize error
        self.active = True  # task is active

    def update(self, robot):
        self.J = np.zeros((1, robot.getDOF()))  # reset jacobian
        self.J[0, self.joint] = 1  # activate jacobian for selected joint
        
        sigma = robot.getJointPos(self.joint).reshape(1, 1)  # get joint position
        self.err = self.getDesired() - sigma  # compute joint error

# class JointLimits(Task):
#     def __init__(self, name, desired, activation, joint):
#         """
#         Args:
#             name (str): Name of the task
#             desired (np.ndarray): Placeholder (unused, but required by Task superclass)
#             activation (np.ndarray): [upper_limit, upper_margin, lower_limit, lower_margin]
#             link (int): Link number (1-based)
#         """
#         super().__init__(name, desired)
#         self.activation = activation
#         self.joint = joint
#         self.J = np.zeros((1, 4))  # assuming 4-DOF
#         self.err = np.zeros((1, 1))
#         self.a = 0  # activation state: 0 (inactive), 1 (lower), -1 (upper)
#         self.active = False
#         self.error_norm = []

#     def isActive(self):
#         return self.active
    
#     def update(self, robot):
#         orientation = robot.getJointPos(self.joint).reshape(1, 1)
#         upper, upper_margin, lower, lower_margin = self.activation

#         upper_thresh = upper - upper_margin
#         lower_thresh = lower + lower_margin

#         self.J.fill(0)
#         self.J[0, self.joint] = 1

#         self.error_norm.append(orientation)
#         self.debug_log.append([orientation.item(), self.a])

#         # Deactivation
#         if self.a == 1 and orientation >= lower_thresh:
#             rospy.loginfo(f"{YELLOW}[Joint {self.joint}] DEACTIVATE LOWER at {orientation.item():.4f}, threshold = {lower_thresh:.4f}{RESET}")
#             self.a = 0
#             self.active = False
#             self.err[0, 0] = 0.0

#         elif self.a == -1 and orientation <= upper_thresh:
#             rospy.loginfo(f"{YELLOW}[Joint {self.joint}] DEACTIVATE UPPER at {orientation.item():.4f}, threshold = {upper_thresh:.4f}{RESET}")
#             self.a = 0
#             self.active = False
#             self.err[0, 0] = 0.0

#         # Activation
#         elif self.a == 0 and orientation <= lower_thresh:
#             rospy.loginfo(f"{RED}[Joint {self.joint}] ACTIVATE LOWER at {orientation.item():.4f}, threshold = {lower_thresh:.4f}{RESET}")
#             self.a = 1
#             self.active = True
#             self.err[0, 0] = 1.0

#         elif self.a == 0 and orientation >= upper_thresh:
#             rospy.loginfo(f"{RED}[Joint {self.joint}] ACTIVATE UPPER at {orientation.item():.4f}, threshold = {upper_thresh:.4f}{RESET}")
#             self.a = -1
#             self.active = True
#             self.err[0, 0] = -1.0

#         # Always show state
#         rospy.loginfo(f"{GREEN}[Joint {self.joint}] Position = {orientation.item():.4f}, Activation = {self.a}{RESET}")

import csv
from pathlib import Path

log_path = Path("/home/chibuzo/catkin_ws/src/intervention_project/joint_print_log.csv")
if not log_path.exists():
    with open(log_path, mode='w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(["joint", "event", "position", "threshold", "activation"])

class JointLimits(Task):
    def __init__(self, name, desired, activation, joint):
        super().__init__(name, desired)
        self.activation = activation
        self.joint = joint
        self.J = np.zeros((1, 4))  # assuming 4-DOF
        self.err = np.zeros((1, 1))
        self.a = 0  # 0: inactive, 1: lower active, -1: upper active
        self.active = False
        self.error_norm = []
        self.debug_log = []

    def isActive(self):
        return self.active

    def log_event(self, event, position, threshold, activation):
        with open("/home/chibuzo/catkin_ws/src/intervention_project/joint_print_log.csv", mode='a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([self.joint, event, f"{position:.4f}", f"{threshold:.4f}" if threshold is not None else "", activation])

    def update(self, robot):
        orientation = robot.getJointPos(self.joint).reshape(1, 1)
        upper, upper_margin, lower, lower_margin = self.activation

        upper_thresh = upper - upper_margin
        lower_thresh = lower + lower_margin

        self.J.fill(0)
        self.J[0, self.joint] = 1

        self.error_norm.append(orientation)
        self.debug_log.append([orientation.item(), self.a])

        pos = orientation.item()

        # Deactivation
        if self.a == 1 and pos >= lower_thresh:
            msg = f"[Joint {self.joint}] DEACTIVATE LOWER at {pos:.4f}, threshold = {lower_thresh:.4f}"
            rospy.loginfo(f"{YELLOW}{msg}{RESET}")
            self.log_event("DEACTIVATE_LOWER", pos, lower_thresh, self.a)
            self.a = 0
            self.active = False
            self.err[0, 0] = 0.0

        elif self.a == -1 and pos <= upper_thresh:
            msg = f"[Joint {self.joint}] DEACTIVATE UPPER at {pos:.4f}, threshold = {upper_thresh:.4f}"
            rospy.loginfo(f"{YELLOW}{msg}{RESET}")
            self.log_event("DEACTIVATE_UPPER", pos, upper_thresh, self.a)
            self.a = 0
            self.active = False
            self.err[0, 0] = 0.0

        # Activation
        elif self.a == 0 and pos <= lower_thresh:
            msg = f"[Joint {self.joint}] ACTIVATE LOWER at {pos:.4f}, threshold = {lower_thresh:.4f}"
            rospy.loginfo(f"{RED}{msg}{RESET}")
            self.log_event("ACTIVATE_LOWER", pos, lower_thresh, self.a)
            self.a = 1
            self.active = True
            self.err[0, 0] = 1.0

        elif self.a == 0 and pos >= upper_thresh:
            msg = f"[Joint {self.joint}] ACTIVATE UPPER at {pos:.4f}, threshold = {upper_thresh:.4f}"
            rospy.loginfo(f"{RED}{msg}{RESET}")
            self.log_event("ACTIVATE_UPPER", pos, upper_thresh, self.a)
            self.a = -1
            self.active = True
            self.err[0, 0] = -1.0

        # Always show state
        msg = f"[Joint {self.joint}] Position = {pos:.4f}, Activation = {self.a}"
        rospy.loginfo(f"{GREEN}{msg}{RESET}")
        self.log_event("POSITION", pos, None, self.a)
