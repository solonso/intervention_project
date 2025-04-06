
import numpy as np

def rot_z(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, -s, 0, 0],
        [s,  c, 0, 0],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ])

def rot_y(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [ c, 0,  s, 0],
        [ 0, 1,  0, 0],
        [-s, 0,  c, 0],
        [ 0, 0,  0, 1]
    ])

def trans_x(a):
    return np.array([
        [1, 0, 0, a],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1]
    ])

def trans_z(d):
    return np.array([
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, d],
        [0, 0, 0, 1]
    ])

def forward_kinematics(q, link_params):
    l1, l2, l3, l4 = link_params
    T0_1 = rot_z(q[0]) @ trans_z(l1)
    T1_2 = rot_y(q[1]) @ trans_x(l2)
    T2_3 = rot_y(q[2]) @ trans_x(l3)
    T3_4 = rot_z(q[3]) @ trans_z(-l4)  # l4 is vertical drop along world Z, not affected by q[3]
    T = T0_1 @ T1_2 @ T2_3 @ T3_4
    pos = T[:3, 3]
    return pos, T

def compute_geometric_jacobian(q, link_params):
    l1, l2, l3, l4 = link_params
    T0_1 = rot_z(q[0]) @ trans_z(l1)
    T1_2 = rot_y(q[1]) @ trans_x(l2)
    T2_3 = rot_y(q[2]) @ trans_x(l3)
    T3_4 = rot_z(q[3]) @ trans_z(-l4)

    T0_2 = T0_1 @ T1_2
    T0_3 = T0_2 @ T2_3
    T0_4 = T0_3 @ T3_4

    p0 = np.array([0, 0, 0])
    p1 = T0_1[:3, 3]
    p2 = T0_2[:3, 3]
    p3 = T0_3[:3, 3]
    pe = T0_4[:3, 3]

    z0 = np.array([0, 0, 1])
    z1 = T0_1[:3, 1]  # Y-axis
    z2 = T0_2[:3, 1]  # Y-axis
    z3 = np.array([0, 0, 1])  # J4 rotation is ignored, as it does not affect position

    J = np.zeros((3, 4))
    J[:, 0] = np.cross(z0, pe - p0)
    J[:, 1] = np.cross(z1, pe - p1)
    J[:, 2] = np.cross(z2, pe - p2)
    J[:, 3] = np.cross(z3, pe - p3)
    return J

def extract_joint_positions(q, link_params):
    l1, l2, l3, l4 = link_params
    positions = [np.array([0.0, 0.0, 0.0])]
    T = np.eye(4)
    transforms = [
        rot_z(q[0]) @ trans_z(l1),
        rot_y(q[1]) @ trans_x(l2),
        rot_y(q[2]) @ trans_x(l3),
        trans_z(-l4)
    ]
    for T_i in transforms:
        T = T @ T_i
        positions.append(T[:3, 3])
    return np.array(positions).T