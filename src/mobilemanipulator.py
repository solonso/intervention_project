from manipulator import Manipulator
import numpy as np
import math

class MobileManipulator:
    def __init__(self, initial_joint_angles, initial_base_pose):
        """
        Initialize the mobile manipulator.

        Args:
        - initial_joint_angles: 4x1 numpy array
        - initial_base_pose: 3x1 numpy array [x, y, yaw]
        """
        # self.manipulator = Manipulator(initial_joint_angles)
        self.manipulator = Manipulator(*initial_joint_angles)
        self.base_pose = initial_base_pose.reshape(3, 1)
        self.dof = 6  # 2 base + 4 arm

        self.fixed_offset = self.base_to_manipulator_transform()  # constant offset

        # Initialize full transform list (updated in compute_kinematics)
        self.transforms = []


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


    def update(self, dq, dt):
        """
        Update base pose and joint angles.

        Args:
        - dq: 6x1 numpy array (angular base, linear base, 4 joint velocities)
        - dt: float (time step)
        """

        # --- update base pose ---
        theta = self.base_pose[2, 0]
        v = dq[1, 0]  # linear velocity
        w = dq[0, 0]  # angular velocity

        # integrate
        dx = v * math.cos(theta) * dt
        dy = v * math.sin(theta) * dt
        dtheta = w * dt

        self.base_pose[0, 0] += dx
        self.base_pose[1, 0] += dy
        self.base_pose[2, 0] += dtheta

        # --- update arm ---
        joint_dq = dq[2:, :].reshape(4, 1)
        self.manipulator.update(joint_dq, dt)

        # --- update full chain ---
        self.compute_kinematics_chain()


    def update_joints(self, q):
        """
        Directly set joint values (excluding base) and recompute transforms.
        """
        self.manipulator.update_joints(q)
        self.compute_kinematics_chain()

    def world_to_base_transform(self):
        """
        Compute transform from world to mobile base.

        Returns:
        4x4 numpy array
        """
        x, y, yaw = self.base_pose.flatten()
        transform = np.array([
            [np.cos(yaw), -np.sin(yaw), 0, x],
            [np.sin(yaw),  np.cos(yaw), 0, y],
            [0,            0,           1, 0],
            [0,            0,           0, 1]
        ])
        return transform


    def compute_kinematics_chain(self):
        """
        Compute full transform chain from world to EE.

        Combines:
        - mobile base pose
        - fixed base-to-manipulator offset
        - manipulator joint transforms

        Updates:
        - self.transforms: list of 4x4 numpy arrays (cumulative transforms)
        """
        T_world_to_base = self.world_to_base_transform()
        T_fixed = self.fixed_offset

        # manipulator link transforms relative to its own base
        link_transforms = self.manipulator.kinematics_chain()

        transforms = [T_world_to_base]
        wld_mani_base = T_world_to_base @ T_fixed  # start from world
        transforms.append(wld_mani_base)
        for T_link in link_transforms: 
            transforms.append(transforms[-1]@T_link)

        self.transforms = transforms



    # J_mobile = [ J_base_part | J_manipulator_part ]
    def Jacobian(self):
        """
        Return full Jacobian (6x6) including base and arm.
        """

        # --- compute base yaw ---
        psi_r = self.base_pose[2, 0]

        # --- manipulator Jacobian with yaw compensation ---
        J_arm = self.manipulator.Jacobian(psi_r)  # shape (6x4)

        # --- build base Jacobians J1 and J2 ---
        theta = self.manipulator.theta
        theta2 = self.manipulator.theta2
        theta3 = self.manipulator.theta3

        theta_total = theta + psi_r

        cos_sum = np.cos(theta_total)
        sin_sum = np.sin(theta_total)
        cos_psi = np.cos(psi_r)
        sin_psi = np.sin(psi_r)

        # robot constants
        a13 = self.manipulator.a13
        d2 = self.manipulator.d2
        a2 = self.manipulator.a2

        d = a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)

        # Base contribution (derivative wrt yaw motion)
        J1 = np.array([
            [ d * cos_sum - 0.0507 * sin_psi ],
            [ d * sin_sum + 0.0507 * cos_psi ],
            [ 0 ],
            [ 0 ],
            [ 0 ],
            [ 1 ]
        ])

        # Base contribution (derivative wrt forward motion)
        J2 = np.array([
            [ cos_psi ],
            [ sin_psi ],
            [ 0 ],
            [ 0 ],
            [ 0 ],
            [ 0 ]
        ])

        # --- assemble full 6x6 Jacobian ---
        J = np.hstack((J1, J2, J_arm))  # (6x6)

        return J

    def getDOF(self):
        """Return full DOF (2 base + 4 joints)."""
        return self.dof
    
    def getEETransform(self):
        """Return end-effector transform (last in the chain)."""
        return self.transforms[-1]

    def getEEJacobian(self):
        """Return full analytical Jacobian (6x6)."""
        return self.Jacobian()


    def getJointPos(self, joint):
        """Return joint value by index (0 = base angular, 1 = base linear, 2-5 = joints)."""
        if joint < 2:
            return self.base_pose[joint, 0]
        return self.manipulator.getJointPos(joint - 2)
    
    def getLinkJacobian(self, link):
        """
        Return Jacobian with zeroed columns beyond the link.
        Used by task classes that depend on link-specific Jacobians.
        """
        J_full = self.Jacobian()
        J_full[:, link:] = 0
        return J_full

    def getLinkTransformation(self, link):
        """
        Return transformation matrix of a specific link.
        Assumes chain was updated with compute_kinematics_chain().
        """
        return self.transforms[link - 1]

    @property
    def q(self):
        """Return current joint angles of the manipulator."""
        return self.manipulator.q

