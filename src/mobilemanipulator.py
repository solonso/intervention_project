import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseStamped
from common import *
# from ..task_1.geometric.swift_kinematics import *

class MobileManipulator:
    def __init__(self, theta=0.0, theta2=0.0, theta3=0.0, theta4=0.0):
 
        self.theta = theta
        self.theta2 = theta2
        self.theta3 = theta3
        self.theta4 = theta4
        self.q = np.array( [ [theta], [theta2], [theta3], [theta4]], dtype=np.float64)
        
        self.state= np.zeros(3).reshape(3,1)

        # Robot-specific constants
        self.a1 = 0.0132
        self.a2 = 0.1588
        self.a3 = 0.056
        self.a13 = self.a1 + self.a3
        self.d1 = 0.108
        self.d2 = 0.142
        self.d3 = 0.0722
        self.tool_drop = 0.0385
        # self.tool_drop = 0.0

        # Revolute joints: All four joints are revolute
        self.revolute = [True, False,True, True, True, True]

        # self.update(0.0, 0.0)

    def kinematics(self):
        theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
        a2, d2, a13, tool_drop = self.a2, self.d2, self.a13, self.tool_drop

        d = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)
        x = d * np.cos(theta)
        y = d * np.sin(theta)
        z = self.d3-self.d1-self.d2*np.cos(theta2)-self.a2*np.sin(theta3)#-(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3))
        yaw = theta + theta4
        cy, sy = np.cos(yaw), np.sin(yaw)

        T = np.array([        # Final transform from base to end-effector
            [cy, -sy, 0, x],
            [sy,  cy, 0, y],
            [ 0,   0, 1, z],
            [ 0,   0, 0, 1]
        ])
        return T

    def Jacobian(self):

        psi_r = self.state[2, 0]
        a2, d2, a13 = self.a2, self.d2, self.a13
        theta, theta2, theta3 = self.theta, self.theta2, self.theta3

        cos1, sin1 = np.cos(theta+psi_r), np.sin(theta+psi_r)
        cos2, sin2 = np.cos(theta2), np.sin(theta2)
        cos3, sin3 = np.cos(theta3), np.sin(theta3)
        d = a13 - d2 * sin2 + a2 * cos3
         # Base contribution (derivative wrt yaw motion)
        J1 = np.array([
            [ d * cos1 - 0.0507 * np.sin(psi_r) ],
            [ d * sin1 + 0.0507 * np.cos(psi_r) ],
            [ 0 ],
            [ 0 ],
            [ 0 ],
            [ 1 ]
        ])

        # Base contribution (derivative wrt forward motion)
        J2 = np.array([
            [  np.cos(psi_r) ],
            [  np.sin(psi_r) ],
            [ 0 ],
            [ 0 ],
            [ 0 ],
            [ 0 ]
        ])

        Jv = np.array([
            [-sin1 * d, -d2 * cos1 * cos2,  -a2 * sin3 * cos1, 0],
            [ cos1 * d, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
            [           0,  d2 * sin2       , -a2 * cos3      , 0]
        ])
        Jw = np.array([
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [1, 0, 0, 1]
        ])
        return np.hstack(J1,J2,np.vstack((Jv, Jw)))
     
    def update_joints(self, q):
        self.q = q
        self.theta, self.theta2, self.theta3, self.theta4 = q.flatten()
        self.transforms = self.kinematics()

    
    def base_to_manipulator_transform(self):
        """
        Compute fixed transform from mobile base to manipulator base.

        Returns:
        4x4 numpy array
        """
        angle = -np.pi / 2  # rotate -90 deg about z
        transform = np.array([
            [np.cos(angle), -np.sin(angle), 0, 0.051],  # translation along x
            [np.sin(angle),  np.cos(angle), 0, 0.0],    # no translation along y
            [0,              0,             1, -0.198], # translation down in z
            [0,              0,             0, 1]
        ])
        return transform
    
    def world_to_base_transform(self,x,y,yaw):
        """
        Compute transform from world to mobile base.

        Returns:
        4x4 numpy array
        """ 
        transform = np.array([
            [np.cos(yaw), -np.sin(yaw), 0, x],
            [np.sin(yaw),  np.cos(yaw), 0, y],
            [0,            0,           1, 0],
            [0,            0,           0, 1]
        ])
        return transform
    
    def kinematics_chain(self,q,Tb):
        """Compute the transformation chain based on joint angles."""
        theta, theta2, theta3, theta4 =  q[0,0], q[1,0], q[2,0], q[3,0] 
        Tb_mb = self.base_to_manipulator_transform()
        
        # base_to_link = np.array([
        #     [np.cos(0), -np.sin(0), 0, 0],
        #     [np.sin(0), np.cos(0), 0, 0],
        #     [0, 0, 1, 0],
        #     [0, 0, 0, 1]
        # ])

        # Joint transforms
        T1 = (rotation_z(theta) 
              @ transX(self.a1) 
              @ rotation_x(-math.pi/2) 
              @ transY(self.d1))

        T2 = (transX(-self.d2 * np.sin(theta2)) 
              @ transY(self.d2 * np.cos(theta2)))

        T3 = (transX(self.a2 * np.cos(theta3)) 
              @ transY(self.a2 * np.sin(theta3)) 
              @ rotation_x(math.pi/2) 
              @ transX(self.a3))

        T4 = rotation_z(theta4) @ transZ(self.d3)

        # Build transformation chain:
        transforms = [Tb] 
        for tf in [Tb_mb,T1,T2, T3, T4]: 
            transforms.append(transforms[-1]@tf)
        self.transforms = transforms
        return self.transforms
    
    def Jacobian_chain(self):
        """
        An alternative closed-form Jacobian formulation.
        This example shows a slightly modified derivation. (Adjust the formulas as needed!)
        For instance, you may include extra terms to better capture effects due to parallel joints.
        The final output should be 6x4.
        """
        # Here we reuse many of the same variables as in `Jacobian()`
        theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
        a2, d2, a13 = self.a2, self.d2, self.a13
        
        # Compute intermediate terms
        cos1 = np.cos(theta)
        sin1 = np.sin(theta)
        cos2 = np.cos(theta2)
        sin2 = np.sin(theta2)
        cos3 = np.cos(theta3)
        sin3 = np.sin(theta3)
        
        # For example, suppose our modified closed-form derivation is:
        # (This is only an illustration; you may derive your own based on the robot's geometry.)
        L = 1#a13 - d2 * sin2 + a2 * cos3  # effective arm length
        
        # Linear velocity components
        Jv = np.zeros((3, 4))
        # Column 1: effect of joint1 (rotation about z in base)
        Jv[:, 0] = [(-sin1  + cos1 ) * (0.1588 * cos3 + 0.056) - 0.142 * (-sin1  + cos1 ) * sin2 - 0.0132 * sin1  + 0.0132 * cos1 ,
                    (sin1  +  cos1) * (0.1588 * cos3 + 0.056) - 0.142 * (sin1  +  cos1) * sin2 + 0.0132 * sin1  + 0.0132 *  cos1, 0]
        # Column 2: effect of joint2
        Jv[:, 1] = [ -d2*(sin1+cos1)*cos2, -d2*(sin1-cos1)*cos2, d2 * sin2 ]
        # Column 3: effect of joint3
        Jv[:, 2] = [ -a2*(sin1+cos1)*sin3, -a2*(sin1-cos1)*sin3, -a2 * cos3 ]
        # Column 4: effect of joint4 (assumed purely rotational about z and affecting orientation only)
        Jv[:, 3] = [0, 0, 0]  # may be zero in position if joint4 only affects orientation
        
        # Angular velocity components
        Jw = np.zeros((3, 4))
        # For revolute joints, the angular part is often the joint axis.
        # Here we assume standard axes; adjust if your parallel joint set-up implies a different twist.
        Jw[:, 0] = [0, 0, 1]    # joint1 rotates about base z
        Jw[:, 1] = [0, -1, 0]    # joint2 rotates about y in its own frame
        Jw[:, 2] = [-1, 0, 0]    # joint3 rotates about y as well
        Jw[:, 3] = [0, 0, 1]    # joint4 rotates about z (affecting orientation)
        
        return np.vstack((Jv, Jw))
    
    def jacobianLink(self,link): # Needed in Exercise 2
        '''
            Function builds a Jacobian for the end-effector of a robot,
            described by a list of kinematic transformations and a list of joint types.

            Arguments:
            T (list of Numpy array): list of transformations along the kinematic chain of the robot (from the base frame)
            revolute (list of Bool): list of flags specifying if the corresponding joint is a revolute joint
            link(integer): index of the link for which the Jacobian is computed

            Returns:
            (Numpy array): end-effector Jacobian
        '''
        
        J_link = self.Jacobian()
        # J_link[:, link:] = 0

        return J_link

    def getEETransform(self):
        """Get the end-effector transform from the chain."""
        return self.transforms[-1]

    def getEEJacobian(self):
        """Return the analytical Jacobian (using your closed-form computation)."""
        return self.Jacobian()[:,-1]

    def getJointPos(self, joint):
        return self.q[joint,0]

    def getDOF(self):
        return len(self.revolute)

    def update(self, dq, dt, state):
        self.q += dq[2:].reshape(-1,1) * dt
        # self.theta, self.theta2, self.theta3, self.theta4 = self.q.flatten()
        x,y,yaw = state[0],state[1],state[2]
        Tb = self.world_to_base_transform(x,y,yaw)
        self.T = self.kinematics_chain(self.q,Tb)

    def getLinkJacobian(self, link):
        return self.jacobianLink(link)

    def getLinkTransformation(self, link):
        return self.T[link-1]


# Example usage:
if __name__ == "__main__":
    arm = Manipulator()
    arm.update_joints(np.array([[0.1], [-0.2], [0.3], [0.4]]))
    print("End-effector Transform:\n", arm.getEETransform())
    print("Jacobian (Analytical):\n", arm.getEEJacobian())
    print("Jacobian (Chain-based):\n", arm.jacobian_chain())


