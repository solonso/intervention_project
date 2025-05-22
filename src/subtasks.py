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
        self.J[-1, :] = robot.getLinkJacobian(self.link)[-1, :].reshape(1, self.num_joints)  # Update orientation Jacobian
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

class BasePosition(Task):
    def __init__(self, name, desired, robot, link):
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()  # number of joints
        self.link = link  # store selected link index
        self.J = np.zeros((2, self.link))  # initialize jacobian
        self.err = np.zeros((2, 1))  # initialize error
        self.active = True  # task is active

    def update(self, robot):
        self.J[0:2, :] = robot.getLinkJacobian(self.link)[0:2, :]  # update jacobian
        sigma = robot.getLinkTransformation()[0:2, -1].reshape(2, 1)  # get base position
        self.err = self.getDesired() - sigma  # compute base error
        self.error_norm.append(np.linalg.norm(self.err))  # store error norm

class BaseOrientation(Task):
    def __init__(self, name, desired, robot, link):
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()  # number of joints
        self.link = link  # store selected link index
        self.J = np.zeros((1, self.link))  # initialize jacobian
        self.err = np.zeros((1, 1))  # initialize error
        self.active = True  # task is active

    def update(self, robot):
        self.J = robot.getLinkJacobian(self.link)[-1].reshape(1, self.num_joints) # update jacobian
        angle = np.arctan2(robot.getLinkTransformation()[1, 0], robot.getLinkTransformation()[0, 0])  # compute orientation
        sigma = np.array([[angle]])  # get base orientation
        self.err = self.getDesired() - sigma  # compute base error
        self.error_norm.append(np.linalg.norm(self.err))  # store error norm


class JointLimits(Task):
    def __init__(self, name, desired, activation, joint):
        """
        Args:
            name (str): Name of the task
            desired (np.ndarray): Placeholder (unused, but required by Task superclass)
            activation (np.ndarray): [upper_limit, upper_margin, lower_limit, lower_margin]
            link (int): Link number (1-based)
        """
        super().__init__(name, desired)
        self.activation = activation
        self.joint = joint
        self.J = np.zeros((1, 6))  # 6-DOF
        self.err = np.zeros((1, 1))
        self.a = 0  # activation state: 0 (inactive), 1 (lower), -1 (upper)
        self.active = False
        self.error_norm = []

    def isActive(self):
        return self.active

    def update(self, robot):
        # get orientation of this link
        # transform = robot.getLinkTransformation(self.link)
         # get joint position
        orientation = robot.getJointPos(self.joint).reshape(1, 1)  #np.arctan2(transform[1, 0], transform[0, 0])  # yaw

        # always log joint position
        if not hasattr(self, 'error_norm'):
            self.error_norm = []
        self.error_norm.append(orientation)

        # unpack thresholds
        upper, upper_margin, lower, lower_margin = self.activation

        # update Jacobian: rotation about Z
        joint_offset = 2  # if base is [0,1] and arm starts at index 2
        self.J = np.zeros((1, robot.getDOF()))
        self.J[0, joint_offset + self.joint] = 1  # activate jacobian for selected joint


        # deactivate if moved away from limits
        if self.a == 1 and orientation >= lower + lower_margin:
            self.a = 0
            self.active = False
            self.err[0, 0] = 0.0

        if self.a == -1 and orientation <= upper - upper_margin:
            self.a = 0
            self.active = False
            self.err[0, 0] = 0.0

        # activate lower limit
        if self.a == 0 and orientation <= lower + lower_margin:
            self.a = 1
            self.active = True
            self.err[0, 0] = 1.0

        # activate upper limit
        if self.a == 0 and orientation >= upper - upper_margin:
            self.a = -1
            self.active = True
            self.err[0, 0] = -1.0