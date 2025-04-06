
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from mpl_toolkits.mplot3d import Axes3D
from swift_kinematics import *

# simulation parameters
dt = 1.0 / 60.0
T_total = 10.0
tt = np.arange(0, T_total, dt)

# control setup
q = np.array([0.0, 0.0, 0.0, 0.0])
K = np.eye(3)
lambda_ = 0.1
controller_solution = "DLS" #"peusdoinverse"

# link lengths
link_params=(0.0, 0.147, 0.143, 0.04)
_, _, _, l4 = link_params

# fixed horizontal target (X, Y), Z will be computed dynamically
target_xy = np.array([0.25, 0.3])
z_offset = 0.005

# storage
PPx, PPy, PPz = [], [], []
error_norms = []
time_vector = []
last_log = 0

# figure setup
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_title(f'{controller_solution} control with dynamic Z')
ax.set_xlabel('x [m]')
ax.set_ylabel('y [m]')
ax.set_zlabel('z [m]')
ax.set_xlim([-0.1, 0.4])
ax.set_ylim([-0.1, 0.4])
ax.set_zlim([0.0, 0.6])
line, = ax.plot([], [], [], 'o-', lw=2)
path, = ax.plot([], [], [], 'c-', lw=1)
point, = ax.plot([], [], [], 'rx')

def control(type_, J):
    if type_ == "transpose":
        return J.T
    elif type_ == "peusdoinverse":
        return np.linalg.pinv(J)
    elif type_ == "DLS":
        JT = J.T
        return JT @ np.linalg.inv(J @ JT + (lambda_**2) * np.eye(J.shape[0]))
    else:
        raise ValueError(f"Invalid controller type '{type_}'")

def init():
    global sigma_d, last_log, time_vector
    line.set_data([], [])
    line.set_3d_properties([])
    path.set_data([], [])
    path.set_3d_properties([])
    point.set_data([], [])
    point.set_3d_properties([])

    points = extract_joint_positions(q, link_params)
    joint3_z = points[2, -2]
    z = joint3_z - l4 + z_offset
    x = np.random.uniform(0.1, 0.3)
    y = np.random.uniform(0.0, 0.3)
    sigma_d = np.array([x, y, z])  # fixed Z value

    last_log = time_vector[-1] if time_vector else 0
    return line, path, point

def simulate(t):
    global q
    points = extract_joint_positions(q, link_params)
    # joint3_z = points[2, -2]
    # sigma_d = np.array([target_xy[0], target_xy[1], joint3_z - l4 + z_offset])

    sigma, _ = forward_kinematics(q, link_params)
    err = sigma_d - sigma
    v = K @ err
    J = compute_geometric_jacobian(q, link_params)
    dq = control(controller_solution, J[:3, :]) @ v
    q[:] = q + dt * dq

    line.set_data(points[0], points[1])
    line.set_3d_properties(points[2])
    PPx.append(sigma[0])
    PPy.append(sigma[1])
    PPz.append(sigma[2])
    path.set_data(PPx, PPy)
    path.set_3d_properties(PPz)
    point.set_data([sigma_d[0]], [sigma_d[1]])
    point.set_3d_properties([sigma_d[2]])
    error_norms.append(np.linalg.norm(err))
    time_vector.append(t + last_log)

    return line, path, point

animation = anim.FuncAnimation(fig, simulate, frames=len(tt),
                                interval=10, blit=True, init_func=init, repeat=True)
plt.show()

plt.figure()
plt.plot(time_vector, error_norms, label='control error norm')
plt.xlabel('Time [s]')
plt.ylabel('||error||')
plt.grid(True)
plt.legend()
plt.show()