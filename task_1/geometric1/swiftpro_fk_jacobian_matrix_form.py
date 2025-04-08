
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
    theta1, theta2, theta3, theta4 = q
    a1, a2, a3, d2, z_offset = link_params['a1'], link_params['a2'], link_params['a3'], link_params['d2'], link_params['z_offset']
    a13 = a1 + a3

    x = (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.cos(theta1)
    y = (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.sin(theta1)
    z = z_offset - d2 * np.cos(theta2) - a2 * np.sin(theta3)

    Rz = rot_z(theta1 + theta4)[:3, :3]
    T = np.eye(4)
    T[:3, :3] = Rz
    T[:3, 3] = [x, y, z]
    return T[:3, 3], T

def compute_geometric_jacobian(q, link_params):
    theta1, theta2, theta3, theta4 = q
    a1, a2, a3, d2, z_offset = link_params['a1'], link_params['a2'], link_params['a3'], link_params['d2'], link_params['z_offset']
    a13 = a1 + a3

    x = (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.cos(theta1)
    y = (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.sin(theta1)

    dx_dtheta1 = -np.sin(theta1) * (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3))
    dy_dtheta1 =  np.cos(theta1) * (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3))
    dz_dtheta1 = 0

    dx_dtheta2 = -d2 * np.cos(theta2) * np.cos(theta1)
    dy_dtheta2 = -d2 * np.cos(theta2) * np.sin(theta1)
    dz_dtheta2 = d2 * np.sin(theta2)

    dx_dtheta3 = -a2 * np.sin(theta3) * np.cos(theta1)
    dy_dtheta3 = -a2 * np.sin(theta3) * np.sin(theta1)
    dz_dtheta3 = -a2 * np.cos(theta3)

    dx_dtheta4 = 0
    dy_dtheta4 = 0
    dz_dtheta4 = 0

    J = np.array([
        [dx_dtheta1, dx_dtheta2, dx_dtheta3, dx_dtheta4],
        [dy_dtheta1, dy_dtheta2, dy_dtheta3, dy_dtheta4],
        [dz_dtheta1, dz_dtheta2, dz_dtheta3, dz_dtheta4]
    ])
    return J

# def extract_joint_positions(q):
#     _, _, a3, _, _ = link_params.values()
#     _, T = forward_kinematics(q)
#     origin = np.array([0, 0, 0])
#     ee_pos = T[:3, 3]
#     return np.array([origin, ee_pos]).T

# def extract_joint_positions(q, link_params):
#     theta1, theta2, theta3, theta4 = q
#     a1, a2, a3, d2, z_offset = link_params['a1'], link_params['a2'], link_params['a3'], link_params['d2'], link_params['z_offset']
#     a13 = a1 + a3

#     points = []
#     origin = np.array([0.0, 0.0, 0.0])
#     points.append(origin)

#     # Point after joint 1: base rotation
#     p1 = np.array([
#         a1 * np.cos(theta1),
#         a1 * np.sin(theta1),
#         0.0
#     ])
#     points.append(p1)

#     # Point after joint 2
#     p2 = np.array([
#         (a1 + d2 * np.cos(theta2)) * np.cos(theta1),
#         (a1 + d2 * np.cos(theta2)) * np.sin(theta1),
#         -d2 * np.sin(theta2)
#     ])
#     points.append(p2)

#     # Point after joint 3
#     p3 = np.array([
#         (a1 + d2 * np.cos(theta2) + a2 * np.cos(theta3)) * np.cos(theta1),
#         (a1 + d2 * np.cos(theta2) + a2 * np.cos(theta3)) * np.sin(theta1),
#         -d2 * np.sin(theta2) - a2 * np.sin(theta3)
#     ])
#     points.append(p3)

#     # End-effector (no positional effect from theta4)
#     pe = np.array([
#         (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.cos(theta1),
#         (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.sin(theta1),
#         z_offset - d2 * np.cos(theta2) - a2 * np.sin(theta3)
#     ])
#     points.append(pe)

#     return np.array(points).T

def extract_joint_positions(q, link_params):
    theta1, theta2, theta3, theta4 = q
    a1, a2, a3, d2, z_offset = link_params['a1'], link_params['a2'], link_params['a3'], link_params['d2'], link_params['z_offset']
    a13 = a1 + a3

    points = []
    origin = np.array([0.0, 0.0, 0.0])
    points.append(origin)

    # Point after joint 1: base rotation (add z_offset to z-coordinate)
    p1 = np.array([
        a1 * np.cos(theta1),
        a1 * np.sin(theta1),
        z_offset  # Add z_offset here
    ])
    points.append(p1)

    # Point after joint 2 (include z_offset)
    p2 = np.array([
        (a1 + d2 * np.cos(theta2)) * np.cos(theta1),
        (a1 + d2 * np.cos(theta2)) * np.sin(theta1),
        z_offset - d2 * np.sin(theta2)  # Include z_offset
    ])
    points.append(p2)

    # Point after joint 3 (include z_offset)
    p3 = np.array([
        (a1 + d2 * np.cos(theta2) + a2 * np.cos(theta3)) * np.cos(theta1),
        (a1 + d2 * np.cos(theta2) + a2 * np.cos(theta3)) * np.sin(theta1),
        z_offset - d2 * np.sin(theta2) - a2 * np.sin(theta3)  # Include z_offset
    ])
    points.append(p3)

    # End-effector position (already includes z_offset in forward_kinematics)
    pe = np.array([
        (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.cos(theta1),
        (a13 - d2 * np.sin(theta2) + a2 * np.cos(theta3)) * np.sin(theta1),
        z_offset - d2 * np.cos(theta2) - a2 * np.sin(theta3)
    ])
    points.append(pe)

    return np.array(points).T


