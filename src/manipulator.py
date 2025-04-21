# # manipulator.py
# import numpy as np
# from scipy.spatial.transform import Rotation as R
# from geometry_msgs.msg import PoseStamped
# from common import *
 
# class Manipulator:
#     def __init__(self, theta=0.0, theta2=0.0, theta3=0.0, theta4=0.0):
#         self.theta = theta
#         self.theta2 = theta2
#         self.theta3 = theta3
#         self.theta4 = theta4
#         self.q = np.array([[theta], [theta2], [theta3], [theta4]], dtype=np.float64)

#         # Robot-specific constants
#         self.a1 = 0.0132
#         self.a2 = 0.1588
#         self.a3 = 0.056
#         self.d1 = 0.108
#         self.d2 = 0.142
#         self.d3 = 0.0722
#         self.a13 = self.a1 + self.a3
#         self.tool_drop = 0.0385

#         self.revolute = np.array([True,True,True]) 

#     def update_joints(self, q):
#         self.theta, self.theta2, self.theta3, self.theta4 = q.flatten()
#         self.q = q
    
#     def kinematics(self):
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
#         a2, d2, a13, tool_drop = self.a2, self.d2, self.a13, self.tool_drop

#         val = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)
#         x = val * np.cos(theta)
#         y = val * np.sin(theta)
#         z = -(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3))
#         yaw = theta + theta4
#         cy, sy = np.cos(yaw), np.sin(yaw)

#         T = np.array([        #Final Transform
#             [cy, -sy, 0, x],
#             [sy,  cy, 0, y],
#             [ 0,   0, 1, z],
#             [ 0,   0, 0, 1]
#         ])
#         return T
    
#     def kinematics_chain(self):
#         #  Rotation Frame1 and Baseframe are same
#         T0 = transX(0)
#         T1 = transX(self.a1)@transZ(-self.d1) #frame1 to frame2
#         T2 = transZ(-self.d2)   #frame2 to frame3
#         T3 = transX(self.a2)    #frame3 to frame4 
#         T4 = transX(self.a3)@transZ(self.d3) #frame4 to endeffector

#         Transforms = [T1,T2,T3,T4]
#         tf_chain = [T0]
#         for t in Transforms:
#             tf_chain.append(np.dot(tf_chain[-1], t))
        
#         return tf_chain

#     def Jacobian(self):
#         a2, d2, a13 = self.a2, self.d2, self.a13
#         theta, theta2, theta3 = self.theta, self.theta2, self.theta3

#         cos1, sin1 = np.cos(theta), np.sin(theta)
#         cos2, sin2 = np.cos(theta2), np.sin(theta2)
#         cos3, sin3 = np.cos(theta3), np.sin(theta3)
#         common = a13 - d2 * sin2 + a2 * cos3

#         Jv = np.array([
#             [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
#             [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
#             [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
#         ])
#         Jw = np.array([
#             [0, 0, 0, 0],
#             [0, 0, 0, 0],
#             [1, 0, 0, 1]
#         ])
#         return np.vstack((Jv, Jw))

#     def jacobian_chain(self):
#         tf_chain = self.kinematics_chain()  # T0 to Tn
#         end_effector_pos = tf_chain[-1][:3, 3]

#         Jv = []
#         Jw = []

#         for T in tf_chain:
#             z_axis = T[:3, 2]  # Z-axis of current joint in base frame
#             pos = T[:3, 3]     # Position of current joint in base frame

#             # Linear velocity component: Jv_i = z_i × (p_end - p_i)
#             Jv_i = np.cross(z_axis, end_effector_pos - pos)
#             Jv.append(Jv_i)

#             # Angular velocity component: Jw_i = z_i (for revolute joints)
#             Jw.append(z_axis)

#         Jv = np.array(Jv).T  # 3xN
#         Jw = np.array(Jw).T  # 3xN

#         return np.vstack((Jv, Jw))  # 6xN


#     def getEETransform(self):
#         return self.T

#     def getEEJacobian(self):
#         a2, d2, a13 = self.a2, self.d2, self.a13
#         theta, theta2, theta3 = self.theta, self.theta2, self.theta3

#         cos1, sin1 = np.cos(theta), np.sin(theta)
#         cos2, sin2 = np.cos(theta2), np.sin(theta2)
#         cos3, sin3 = np.cos(theta3), np.sin(theta3)
#         common = a13 - d2 * sin2 + a2 * cos3

#         Jv = np.array([
#             [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
#             [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
#             [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
#         ])
#         Jw = np.array([
#             [0, 0, 0, 0],
#             [0, 0, 0, 0],
#             [1, 0, 0, 1]
#         ])
#         return np.vstack((Jv, Jw))

#     def getJointPos(self, joint):
#         return self.q[joint]

#     def getDOF(self):
#         return len(self.q)
    
#     def getLinkJacobian(self, link):
#         return jacobianLink(self.T, self.revolute, link)
    
#     def getLinkTransformation(self, link):
#         return self.T[link]
    
#     def update(self, dq, dt):
#         self.q += dq * dt
#         self.theta, self.theta2, self.theta3, self.theta4 = self.q.flatten()
#         self.T = self.kinematics_chain()import numpy as np
# import math
# import numpy as np
# from scipy.spatial.transform import Rotation as R
# from geometry_msgs.msg import PoseStamped
# from common import *
# def transX(a):
#     return np.array([
#         [1, 0, 0, a],
#         [0, 1, 0, 0],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# def transY(a):
#     return np.array([
#         [1, 0, 0, 0],
#         [0, 1, 0, a],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# def transZ(d):
#     return np.array([
#         [1, 0, 0, 0],
#         [0, 1, 0, 0],
#         [0, 0, 1, d],
#         [0, 0, 0, 1]
#     ])

# def rotation_x(theta):
#     ct = np.cos(theta)
#     st = np.sin(theta)
#     return np.array([
#         [1, 0, 0, 0],
#         [0, ct, -st, 0],
#         [0, st, ct, 0],
#         [0, 0, 0, 1]
#     ])

# def rotation_z(theta):
#     ct = np.cos(theta)
#     st = np.sin(theta)
#     return np.array([
#         [ct, -st, 0, 0],
#         [st, ct, 0, 0],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# class Manipulator:
#     def __init__(self, theta=0.0, theta2=0.0, theta3=0.0, theta4=0.0):
#         self.theta = theta
#         self.theta2 = theta2
#         self.theta3 = theta3
#         self.theta4 = theta4
#         self.q = np.array([[theta], [theta2], [theta3], [theta4]], dtype=np.float64)

#         # Robot-specific constants
#         self.a1 = 0.0132
#         self.a2 = 0.1588
#         self.a3 = 0.056
#         self.a13 = self.a1 + self.a3
#         self.d1 = 0.108
#         self.d2 = 0.142
#         self.d3 = 0.0722
#         self.tool_drop = 0.0385

#         # Revolute joints: All four joints are revolute
#         self.revolute = [True, True, True, True]

#     def kinematics(self):
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
#         a2, d2, a13, tool_drop = self.a2, self.d2, self.a13, self.tool_drop

#         val = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)
#         x = val * np.cos(theta)
#         y = val * np.sin(theta)
#         z = -(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3))
#         yaw = theta + theta4
#         cy, sy = np.cos(yaw), np.sin(yaw)

#         T = np.array([        #Final Transform
#             [cy, -sy, 0, x],
#             [sy,  cy, 0, y],
#             [ 0,   0, 1, z],
#             [ 0,   0, 0, 1]
#         ])
#         return T

#     def Jacobian(self):
#         a2, d2, a13 = self.a2, self.d2, self.a13
#         theta, theta2, theta3 = self.theta, self.theta2, self.theta3

#         cos1, sin1 = np.cos(theta), np.sin(theta)
#         cos2, sin2 = np.cos(theta2), np.sin(theta2)
#         cos3, sin3 = np.cos(theta3), np.sin(theta3)
#         common = a13 - d2 * sin2 + a2 * cos3

#         Jv = np.array([
#             [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
#             [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
#             [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
#         ])
#         Jw = np.array([
#             [0, 0, 0, 0],
#             [0, 0, 0, 0],
#             [1, 0, 0, 1]
#         ])
#         return np.vstack((Jv, Jw))

#     def update_joints(self, q):
#         self.q = q
#         self.theta, self.theta2, self.theta3, self.theta4 = q.flatten()
#         self.transforms = self.kinematics_chain()

#     def kinematics_chain(self):
#         """Compute the transformation chain based on joint angles."""
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4

#         # Fixed base to arm base transform (from original code)
#         angle = math.pi / 2
#         base_to_link = np.array([
#             [np.cos(angle), -np.sin(angle), 0, 0.051],
#             [np.sin(angle), np.cos(angle), 0, 0],
#             [0, 0, 1, -0.198],
#             [0, 0, 0, 1]
#         ])

#         # Joint transforms (based on original compute_kinematics)
#         # Transform 1: Rotation z(theta) followed by translations and rotations
#         T1 = (rotation_z(theta) 
#               @ transX(self.a1) 
#               @ rotation_x(-math.pi/2) 
#               @ transZ(-self.d1))

#         # Transform 2: Translation based on theta2 (parallel link)
#         T2 = transX(-self.d2 * np.sin(theta2)) @ transY(self.d2 * np.cos(theta2))

#         # Transform 3: Translation based on theta3 and rotations
#         T3 = (transX(self.a2 * np.cos(theta3)) 
#               @ transY(self.a2 * np.sin(theta3)) 
#               @ rotation_x(math.pi/2) 
#               @ transX(self.a3))

#         # Transform 4: Rotation z(theta4) and translation
#         T4 = rotation_z(theta4) @ transZ(self.d3)

#         # Build the transformation chain
#         transforms = [base_to_link]
#         current_tf = base_to_link
#         for tf in [T1, T2, T3, T4]:
#             current_tf = current_tf @ tf
#             transforms.append(current_tf)
#         self.transforms = transforms
#         return self.transforms

#     def getEETransform(self):
#         """Get end-effector transform from the chain."""
#         return self.transforms[-1]

#     def getEEJacobian(self):
#         """Analytical Jacobian based on original code's compute_jacobian."""
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
#         a1, a2, a3, d1, d2, d3 = self.a1, self.a2, self.a3, self.d1, self.d2, self.d3

#         # Common terms
#         cos1, sin1 = np.cos(theta), np.sin(theta)
#         cos2, sin2 = np.cos(theta2), np.sin(theta2)
#         cos3, sin3 = np.cos(theta3), np.sin(theta3)
#         a13 = a1 + a3
#         common = a13 - d2 * sin2 + a2 * cos3

#         # Linear velocity components (Jv)
#         Jv = np.array([
#             [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
#             [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
#             [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
#         ])

#         # Angular velocity components (Jw)
#         Jw = np.array([
#             [0, 0, 0, 0],
#             [0, 0, 0, 0],
#             [1, 0, 0, 1]  # Last joint affects orientation
#         ])

#         return np.vstack((Jv, Jw))

#     def getJointPos(self, joint):
#         return self.q[joint]

#     def getDOF(self):
#         return len(self.q)

#     def getLinkTransformation(self, link):
#         if link < len(self.transforms):
#             return self.transforms[link]
#         else:
#             raise IndexError("Link index out of bounds")
#     def update(self, dq, dt):
#         self.q += dq * dt
#         self.theta, self.theta2, self.theta3, self.theta4 = self.q.flatten()
#         self.T = self.kinematics_chain()
    
#     def getLinkJacobian(self, link):
#         return jacobianLink(self.T, self.revolute, link)
    
#     def getLinkTransformation(self, link):
#         return self.T[link]
    

# # Example usage
# if __name__ == "__main__":
#     arm = Manipulator()
#     arm.update_joints(np.array([[0.1], [-0.2], [0.3], [0.4]]))
#     print("End-effector Transform:\n", arm.getEETransform())
#     print("Jacobian:\n", arm.getEEJacobian())
















import math
import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseStamped
from common import *
# from ..task_1.geometric.swift_kinematics import *

class Manipulator:
    def __init__(self, theta=0.0, theta2=0.0, theta3=0.0, theta4=0.0):
        self.theta = theta
        self.theta2 = theta2
        self.theta3 = theta3
        self.theta4 = theta4
        self.q = np.array([[theta], [theta2], [theta3], [theta4]], dtype=np.float64)

        # Robot-specific constants
        self.a1 = 0.0132
        self.a2 = 0.1588
        self.a3 = 0.056
        self.a13 = self.a1 + self.a3
        self.d1 = 0.108
        self.d2 = 0.142
        self.d3 = 0.0722
        self.tool_drop = 0.0385

        # Revolute joints: All four joints are revolute
        self.revolute = [True, True, True, True]

    def kinematics(self):
        theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
        a2, d2, a13, tool_drop = self.a2, self.d2, self.a13, self.tool_drop

        val = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)
        x = val * np.cos(theta)
        y = val * np.sin(theta)
        z = -(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3))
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
        a2, d2, a13 = self.a2, self.d2, self.a13
        theta, theta2, theta3 = self.theta, self.theta2, self.theta3

        cos1, sin1 = np.cos(theta), np.sin(theta)
        cos2, sin2 = np.cos(theta2), np.sin(theta2)
        cos3, sin3 = np.cos(theta3), np.sin(theta3)
        common = a13 - d2 * sin2 + a2 * cos3

        Jv = np.array([
            [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
            [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
            [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
        ])
        Jw = np.array([
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [1, 0, 0, 1]
        ])
        return np.vstack((Jv, Jw))

    def update_joints(self, q):
        self.q = q
        self.theta, self.theta2, self.theta3, self.theta4 = q.flatten()
        self.transforms = self.kinematics_chain()

    def kinematics_chain(self):
        """Compute the transformation chain based on joint angles."""
        theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4

        
        base_to_link = np.array([
            [np.cos(0), -np.sin(0), 0, 0],
            [np.sin(0), np.cos(0), 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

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
        transforms = [base_to_link]
        current_tf = base_to_link
        for tf in [T1, T2, T3, T4]:
            current_tf = current_tf @ tf
            transforms.append(current_tf)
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
    
    def jacobianLink(T, revolute, link): # Needed in Exercise 2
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

        # Code almost identical to the one from lab2_robotics ...

        # initialize jacobian  
        J = np.zeros((6, len(T)-1))  # number of joints  

        # store target link transform  
        T_n = T[link]  # transformation of selected link  
        O_n = T_n[:3, 3]  # position of selected link  

        # iterate joints up to target link  
        for i in range(link):  
            # extract z-axis and position  
            z_i = T[i][:3, 2]  # joint z-axis  
            O_i = T[i][:3, 3]  # joint position  

            # check joint type  
            rol = 1 if revolute[i] else 0  # revolute flag  

            # compute jacobian  
            J[:3, i] = rol * np.cross(z_i, (O_n - O_i)) + (1 - rol) * z_i  # linear velocity  
            J[3:, i] = rol * z_i  # angular velocity  

        return J

    def getEETransform(self):
        """Get the end-effector transform from the chain."""
        return self.transforms[-1]

    def getEEJacobian(self):
        """Return the analytical Jacobian (using your closed-form computation)."""
        return self.Jacobian()

    def getJointPos(self, joint):
        return self.q[joint]

    def getDOF(self):
        return len(self.q)

    def getLinkTransformation(self, link):
        if link < len(self.transforms):
            return self.transforms[link]
        else:
            raise IndexError("Link index out of bounds")

    def update(self, dq, dt):
        self.q += dq * dt
        self.theta, self.theta2, self.theta3, self.theta4 = self.q.flatten()
        self.T = self.kinematics_chain()

    def getLinkJacobian(self, link):
        return self.jacobianLink(self.T, self.revolute, link)

    def getLinkTransformation2(self, link):
        return self.T[link]


# Example usage:
if __name__ == "__main__":
    arm = Manipulator()
    arm.update_joints(np.array([[0.1], [-0.2], [0.3], [0.4]]))
    print("End-effector Transform:\n", arm.getEETransform())
    print("Jacobian (Analytical):\n", arm.getEEJacobian())
    print("Jacobian (Chain-based):\n", arm.jacobian_chain())















# import math
# import numpy as np
# from scipy.spatial.transform import Rotation as R
# from geometry_msgs.msg import PoseStamped
# from common import *

# def transX(a):
#     return np.array([
#         [1, 0, 0, a],
#         [0, 1, 0, 0],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# def transY(a):
#     return np.array([
#         [1, 0, 0, 0],
#         [0, 1, 0, a],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# def transZ(d):
#     return np.array([
#         [1, 0, 0, 0],
#         [0, 1, 0, 0],
#         [0, 0, 1, d],
#         [0, 0, 0, 1]
#     ])

# def rotation_x(theta):
#     ct = np.cos(theta)
#     st = np.sin(theta)
#     return np.array([
#         [1, 0, 0, 0],
#         [0, ct, -st, 0],
#         [0, st, ct, 0],
#         [0, 0, 0, 1]
#     ])

# def rotation_z(theta):
#     ct = np.cos(theta)
#     st = np.sin(theta)
#     return np.array([
#         [ct, -st, 0, 0],
#         [st, ct, 0, 0],
#         [0, 0, 1, 0],
#         [0, 0, 0, 1]
#     ])

# class Manipulator:
#     def __init__(self, theta=0.0, theta2=0.0, theta3=0.0, theta4=0.0):
#         self.theta = theta
#         self.theta2 = theta2
#         self.theta3 = theta3
#         self.theta4 = theta4
#         self.q = np.array([[theta], [theta2], [theta3], [theta4]], dtype=np.float64)

#         # Robot-specific constants
#         self.a1 = 0.0132
#         self.a2 = 0.1588
#         self.a3 = 0.056
#         self.a13 = self.a1 + self.a3
#         self.d1 = 0.108
#         self.d2 = 0.142
#         self.d3 = 0.0722
#         self.tool_drop = 0.0385

#         # Assume all joints are revolute
#         self.revolute = [True, True, True, True]

#     def kinematics(self):
#         """
#         Closed-form forward kinematics that compute the final end-effector transform.
#         """
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
#         a2, d2, a13, tool_drop = self.a2, self.d2, self.a13, self.tool_drop

#         val = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)
#         x = val * np.cos(theta)
#         y = val * np.sin(theta)
#         z = -(tool_drop + d2 * np.cos(theta2) + a2 * np.sin(theta3))
#         yaw = theta + theta4
#         cy, sy = np.cos(yaw), np.sin(yaw)

#         T = np.array([
#             [cy, -sy, 0, x],
#             [sy,  cy, 0, y],
#             [ 0,   0, 1, z],
#             [ 0,   0, 0, 1]
#         ])
#         return T

#     def Jacobian(self):
#         """
#         Analytical (closed-form) Jacobian, as originally derived.
#         This returns a 6x4 matrix mapping joint velocities to a 6D twist.
#         """
#         a2, d2, a13 = self.a2, self.d2, self.a13
#         theta, theta2, theta3 = self.theta, self.theta2, self.theta3

#         cos1, sin1 = np.cos(theta), np.sin(theta)
#         cos2, sin2 = np.cos(theta2), np.sin(theta2)
#         cos3, sin3 = np.cos(theta3), np.sin(theta3)
#         common = a13 - d2 * sin2 + a2 * cos3

#         # Linear velocity part
#         Jv = np.array([
#             [-sin1 * common, -d2 * cos1 * cos2,  a2 * sin3 * cos1, 0],
#             [ cos1 * common, -d2 * sin1 * cos2, -a2 * sin3 * sin1, 0],
#             [           0.0,  d2 * sin2       , -a2 * cos3      , 0]
#         ])
#         # Angular velocity part
#         Jw = np.array([
#             [0, 0, 0, 0],
#             [0, 0, 0, 0],
#             [1, 0, 0, 1]
#         ])
#         return np.vstack((Jv, Jw))

#     def jacobian_chain(self):
#         """
#         An alternative closed-form Jacobian formulation.
#         This example shows a slightly modified derivation. (Adjust the formulas as needed!)
#         For instance, you may include extra terms to better capture effects due to parallel joints.
#         The final output should be 6x4.
#         """
#         # Here we reuse many of the same variables as in `Jacobian()`
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4
#         a2, d2, a13 = self.a2, self.d2, self.a13
        
#         # Compute intermediate terms
#         cos1 = np.cos(theta)
#         sin1 = np.sin(theta)
#         cos2 = np.cos(theta2)
#         sin2 = np.sin(theta2)
#         cos3 = np.cos(theta3)
#         sin3 = np.sin(theta3)
        
#         # For example, suppose our modified closed-form derivation is:
#         # (This is only an illustration; you may derive your own based on the robot's geometry.)
#         L = a13 - d2 * sin2 + a2 * cos3  # effective arm length
        
#         # Linear velocity components
#         Jv = np.zeros((3, 4))
#         # Column 1: effect of joint1 (rotation about z in base)
#         Jv[:, 0] = [-sin1 * L, cos1 * L, 0]
#         # Column 2: effect of joint2
#         Jv[:, 1] = [ -cos1 * d2 * sin2, -sin1 * d2 * sin2, d2 * cos2 ]
#         # Column 3: effect of joint3
#         Jv[:, 2] = [ -cos1 * a2 * sin3, -sin1 * a2 * sin3, -a2 * cos3 ]
#         # Column 4: effect of joint4 (assumed purely rotational about z and affecting orientation only)
#         Jv[:, 3] = [0, 0, 0]  # may be zero in position if joint4 only affects orientation
        
#         # Angular velocity components
#         Jw = np.zeros((3, 4))
#         # For revolute joints, the angular part is often the joint axis.
#         # Here we assume standard axes; adjust if your parallel joint set-up implies a different twist.
#         Jw[:, 0] = [0, 0, 1]    # joint1 rotates about base z
#         Jw[:, 1] = [0, 1, 0]    # joint2 rotates about y in its own frame
#         Jw[:, 2] = [0, 1, 0]    # joint3 rotates about y as well
#         Jw[:, 3] = [0, 0, 1]    # joint4 rotates about z (affecting orientation)
        
#         return np.vstack((Jv, Jw))

#     def update_joints(self, q):
#         self.q = q
#         self.theta, self.theta2, self.theta3, self.theta4 = q.flatten()
#         self.transforms = self.kinematics_chain()

#     def kinematics_chain(self):
#         """Compute the transformation chain based on joint angles."""
#         theta, theta2, theta3, theta4 = self.theta, self.theta2, self.theta3, self.theta4

#         # Fixed base-to-arm transform (example)
#         angle = math.pi / 2
#         base_to_link = np.array([
#             [np.cos(angle), -np.sin(angle), 0, 0.051],
#             [np.sin(angle),  np.cos(angle), 0, 0],
#             [0, 0, 1, -0.198],
#             [0, 0, 0, 1]
#         ])

#         # Joint transforms:
#         T1 = rotation_z(theta) @ transX(self.a1) @ rotation_x(-math.pi/2) @ transZ(-self.d1)
#         T2 = transX(-self.d2 * np.sin(theta2)) @ transY(self.d2 * np.cos(theta2))
#         T3 = transX(self.a2 * np.cos(theta3)) @ transY(self.a2 * np.sin(theta3)) @ rotation_x(math.pi/2) @ transX(self.a3)
#         T4 = rotation_z(theta4) @ transZ(self.d3)

#         # Build the transformation chain:
#         transforms = [base_to_link]
#         current_tf = base_to_link
#         for tf in [T1, T2, T3, T4]:
#             current_tf = current_tf @ tf
#             transforms.append(current_tf)
#         self.transforms = transforms
#         return self.transforms

#     def getEETransform(self):
#         """Get the end-effector transform from the chain."""
#         return self.transforms[-1]

#     def getEEJacobian(self):
#         """Return the analytical (closed-form) Jacobian (default version)."""
#         return self.Jacobian()

#     def getJointPos(self, joint):
#         return self.q[joint]

#     def getDOF(self):
#         return len(self.q)

#     def getLinkTransformation(self, link):
#         if link < len(self.transforms):
#             return self.transforms[link]
#         else:
#             raise IndexError("Link index out of bounds")

#     def update(self, dq, dt):
#         self.q += dq * dt
#         self.theta, self.theta2, self.theta3, self.theta4 = self.q.flatten()
#         self.T = self.kinematics_chain()

#     # Your getLinkJacobian and other methods remain unchanged
#     def getLinkJacobian(self, link):
#         return jacobianLink(self.T, self.revolute, link)


# # Example usage:
# if __name__ == "__main__":
#     arm = Manipulator()
#     arm.update_joints(np.array([[0.1], [-0.2], [0.3], [0.4]]))
#     print("End-effector Transform:\n", arm.getEETransform())
#     print("Jacobian (Analytical - Original):\n", arm.getEEJacobian())
#     print("Jacobian (Chain-based):\n", arm.jacobian_chain())
#     print("Jacobian (Closed Form, Modified):\n", arm.JacobianClosedForm())
