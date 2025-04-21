import numpy as np
from common import *
from manipulator import Manipulator
'''
    Class representing a robotic manipulator.
# '''
# class Manipulator(ManipulatorBasic):
#     '''
#         Constructor.

#         Arguments:
#         d (Numpy array): list of displacements along Z-axis
#         theta (Numpy array): list of rotations around Z-axis
#         a (Numpy array): list of displacements along X-axis
#         alpha (Numpy array): list of rotations around X-axis
#         revolute (list of Bool): list of flags specifying if the corresponding joint is a revolute joint
#     '''
#     def __init__(self, d, theta, a, alpha, revolute):
#         self.d = d
#         self.theta = theta
#         self.a = a
#         self.alpha = alpha
#         self.revolute = revolute
#         self.dof = len(self.revolute)
#         self.q = np.zeros(self.dof).reshape(-1, 1)
#         self.update(0.0, 0.0)

#     '''
#         Method that updates the state of the robot.

#         Arguments:
#         dq (Numpy array): a column vector of joint velocities
#         dt (double): sampling time
#     '''
#     def update(self, dq, dt):
#         self.q += dq * dt
#         for i in range(len(self.revolute)):
#             if self.revolute[i]:
#                 self.theta[i] = self.q[i]
#             else:
#                 self.d[i] = self.q[i]
#         self.T = kinematics(self.d, self.theta, self.a, self.alpha)

#     ''' 
#         Method that returns the characteristic points of the robot.
#     '''
#     def drawing(self):
#         return robotPoints3D(self.T)

#     '''
#         Method that returns the end-effector Jacobian.
#     '''
#     def getEEJacobian(self):
#         return jacobian(self.T, self.revolute)

#     '''
#         Method that returns the end-effector transformation.
#     '''
#     def getEETransform(self):
#         return self.T[-1]

#     '''
#         Method that returns the position of a selected joint.

#         Argument:
#         joint (integer): index of the joint

#         Returns:
#         (double): position of the joint
#     '''
#     def getJointPos(self, joint):
#         return self.q[joint]

#     '''
#         Method that returns number of DOF of the manipulator.
#     '''
#     def getDOF(self):
#         return self.dof
    
#     # 2a get the transformation for a selected link
#     def getLinkTransformation(self, link):
#         return self.T[link]
    
#     # 2b get the Jacobian for a selected link
#     def getLinkJacobian(self, link):
#         return jacobianLink(self.T, self.revolute, link)

'''
    Base class representing an abstract Task.
'''
class Task:
    '''
        Constructor.

        Arguments:
        name (string): title of the task
        desired (Numpy array): desired sigma (goal)
    '''
    def __init__(self, name, desired):
        self.name = name # task title
        self.sigma_d = desired # desired sigma
        self.error_norm = [] # list to store the error norm
        self.FeedForwardVelocity = np.zeros_like(desired) # 3a.field holding the feedforward velocity vector.
        self.K = np.eye(len(desired)) # 3b.field holding the gain matrix K.
        
    '''
        Method updating the task variables (abstract).

        Arguments:
        robot (object of class Manipulator): reference to the manipulator
    '''
    def update(self, robot):
        pass

    ''' 
        Method setting the desired sigma.

        Arguments:
        value(Numpy array): value of the desired sigma (goal)
    '''
    def setDesired(self, value):
        self.sigma_d = value

    '''
        Method returning the desired sigma.
    '''
    def getDesired(self):
        return self.sigma_d

    '''
        Method returning the task Jacobian.
    '''
    def getJacobian(self):
        return self.J

    '''
        Method returning the task error (tilde sigma).
    '''    
    def getError(self):
        return self.err
    
    # 3c method to set the feedforward velocity vector
    def setFeedForwardVelocity(self, value):
        self.FeedForwardVelocity = np.full_like(self.sigma_d, value, dtype=np.float64) 
    
    # 3d method to get the feedforward velocity vector.
    def getFeedForwardVelocity(self):
        return self.FeedForwardVelocity
    
    # 3e method to set the gain matrix K
    def setK(self, value):
        self.K = np.eye(len(self.sigma_d)) * value
    
    # 3f method to get the gain matrix K
    def getK(self):
        return self.K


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
        # self.FFVelocity = np.zeros((3, 1))
        # self.K = np.eye(3)
        self.error_norm = []

    def update(self, robot):
        if robot is None:
            raise ValueError("Robot instance is required for update.")

        self.J = robot.getLinkJacobian(self.link)[:3, :]
        T = robot.getLinkTransformation(self.link)
        sigma = T[:3, 3].reshape(3, 1)
        self.err = self.getDesired() - sigma
        self.error_norm.append(np.linalg.norm(self.err))

    # def __init__(self, name, desired, robot):
    #     super().__init__(name, desired)
    #     self.num_joints = robot.getDOF()
    #     self.J = np.zeros((3, self.num_joints))  # linear velocity part
    #     self.err = np.zeros((3, 1))

    # def update(self, robot):
    #     self.J = robot.getEEJacobian()[:3, :][0:3]  # linear part
    #     sigma = robot.getEETransform()[:3, 3].reshape(3, 1)  # position
    #     self.err = self.getDesired() - sigma  # error
    #     self.error_norm.append(np.linalg.norm(self.err))


         
'''
    Subclass of Task, representing the 3D orientation task.
'''
from scipy.spatial.transform import Rotation as R

class Orientation3D(Task):
    def __init__(self, name, desired_rotation_matrix, robot, link):
        super().__init__(name, desired_rotation_matrix)
        self.num_joints = robot.getDOF()
        self.J = np.zeros((3, self.num_joints))  # angular velocity part
        self.FFVelocity = np.zeros(3)
        self.K = np.eye(3)
        self.link = link

    def update(self, robot):
        self.J = robot.getLinkJacobian(self.link)[3:6, :]  # angular part

        R_current = robot.getLinkTransformation(self.link)[0:3, 0:3]
        R_desired = self.getDesired()

        # Orientation error as rotation vector (axis-angle)
        R_err = R.from_matrix(R_desired.T @ R_current)
        self.err = -R_err.as_rotvec()  # 3D vector

        self.error_norm.append(np.linalg.norm(self.err))

'''
    Subclass of Task, representing the 3D configuration task.
'''
from scipy.spatial.transform import Rotation as R
import numpy as np

class Configuration3D(Task):
    def __init__(self, name, desired, robot, link):
        """
        desired: (6, 1) numpy array -> [x, y, z, rx, ry, rz]^T
                 where [rx, ry, rz] is rotation vector (axis-angle)
        """
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()
        self.J = np.zeros((6, self.num_joints))  # 3 pos + 3 rot
        self.FFVelocity = np.zeros(6)
        self.K = np.eye(6)
        self.link = link
        self.err = np.zeros((6, 1))

    def update(self, robot):
        # Get full 6xN Jacobian
        self.J = robot.getLinkJacobian(self.link)

        # Get current transformation
        T = robot.getLinkTransformation(self.link)
        position = T[:3, 3].reshape(3, 1)
        R_current = T[:3, :3]

        # Extract desired position and orientation
        desired_pos = self.getDesired()[:3].reshape(3, 1)
        desired_rotvec = self.getDesired()[3:].flatten()
        R_desired = R.from_rotvec(desired_rotvec).as_matrix()

        # Compute orientation error using log(R_d^T * R)
        R_err = R.from_matrix(R_desired.T @ R_current)
        rotvec_error = -R_err.as_rotvec().reshape(3, 1)

        # Total configuration error
        self.err = np.vstack((desired_pos - position, rotvec_error))
        self.error_norm.append(np.linalg.norm(self.err))


''' 
    Subclass of Task, representing the joint position task.
'''
class JointPositionN(Task):
    def __init__(self, name, desired, robot, joints=None):
        """
        desired: (n, 1) array of desired joint positions
        joints: list of joint indices (default: all joints)
        """
        super().__init__(name, desired)
        self.num_joints = robot.getDOF()
        self.joints = joints if joints is not None else list(range(self.num_joints))
        self.J = np.zeros((len(self.joints), self.num_joints))
        self.err = np.zeros((len(self.joints), 1))

    def update(self, robot):
        self.J = np.zeros((len(self.joints), self.num_joints))
        sigma = np.zeros((len(self.joints), 1))

        for i, j in enumerate(self.joints):
            self.J[i, j] = 1
            sigma[i] = robot.getJointPos(j)

        self.err = self.getDesired() - sigma
        self.error_norm.append(np.linalg.norm(self.err))
