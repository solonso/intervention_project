import numpy as np
from tasks import Task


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
        T = robot.getLinkTransformation()[0:3]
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
        angle = np.arctan2(robot.getLinkTransformation()[1, 0], robot.getLinkTransformation()[0, 0])  # compute orientation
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
        position = robot.getLinkTransformation()[:3, -1].reshape(3,1)
        orientation = np.arctan2(robot.getLinkTransformation()[1, 0],
                                robot.getLinkTransformation()[0, 0])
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
        # self.J = np.zeros((1, robot.getDOF()))  # reset jacobian
        # self.J[0, self.joint] = 1  # activate jacobian for selected joint
        joint_offset = 2  # if base is [0,1] and arm starts at index 2
        self.J = np.zeros((1, robot.getDOF()))
        self.J[0, joint_offset + self.joint] = 1  # activate jacobian for selected joint

        
        sigma = robot.getJointPos(self.joint).reshape(1, 1)  # get joint position
        self.err = self.getDesired() - sigma  # compute joint error

class JointLimits(Task):
    def __init__(self, name, joint_limits, activation_margin, joint_num, robot):
        super().__init__(name, 0)
        self.joint_limits = joint_limits  # [lower_limit, upper_limit]
        self.activation_margin = activation_margin  # [activation, deactivation]
        self.num_joints = robot.getDOF()
        self.J = np.zeros((1, self.num_joints))  # jacobian matrix for a single joint task
        self.joint_num = joint_num
        self.err = np.zeros((1, 1))  # error vector
        self.active = 0  # State: -1 (upper limit), 0 (inactive), 1 (lower limit)
    
    def isActive(self):
        return self.active

    def update(self, robot):
    
        self.J.fill(0)
        self.J[0, self.joint_num] = 1 #activating the constraint for a joint 
        
        self.err[0, 0] = self.active #erro update based on the activation state
        
        # Get current position and thresholds
        joint_pos = robot.getJointPos(self.joint_num) #current joint position
        lower, upper = self.joint_limits # joint limits
        act_margin, deact_margin = self.activation_margin # activation thresholds

        # store distance norm in error_norm
        self.error_norm.append(joint_pos)
        
        # updating activation state based on thresholds and joint position
        if self.active == 0:
            # Check upper activation threshold
            if joint_pos >= upper - act_margin:
                self.active = -1  # activate upper limit avoidance
            # Check lower activation threshold
            elif joint_pos <= lower + act_margin:
                self.active = 1   # activate lower limit avoidance
        
        elif self.active == -1:
            # Check upper deactivation threshold
            if joint_pos <= upper - deact_margin:
                self.active = 0   # deactivate upper limit
        elif self.active == 1:
            # Check lower deactivation threshold
            if joint_pos >= lower + deact_margin:
                self.active = 0   # deactivate lower limit
