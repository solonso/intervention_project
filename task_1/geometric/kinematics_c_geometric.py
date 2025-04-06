
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from swift_kinematics import * #forward_kinematics, rot_z, trans_x, trans_z

# simulation params
dt = 0.01
Tt = 10
tt = np.arange(0, Tt, dt)

# initial configuration
q = np.array([0.2, 0.3, 0.1, 0.1])

# drawing setup
fig = plt.figure()
ax = fig.add_subplot(111, autoscale_on=False, xlim=(-0.5, 0.5), ylim=(-0.5, 0.5))
ax.set_title('Geometric Kinematics - SwiftPro')
ax.set_xlabel('x [m]')
ax.set_ylabel('y [m]')
ax.set_aspect('equal')
ax.grid()
line, = ax.plot([], [], 'o-', lw=2)
path, = ax.plot([], [], 'r-', lw=1)

PPx, PPy = [], []
q_hist = [[] for _ in range(4)]
time_vector = []

# corrected version using full transform chaining
# def extract_joint_positions(q):
#     positions = [np.array([0.0, 0.0, 0.0])]  # base origin
#     T = np.eye(4)
#     link_transforms = [
#         rot_z(q[0]) @ trans_z(0.135),
#         rot_z(q[1]) @ trans_x(0.147),
#         rot_z(q[2]) @ trans_x(0.123),
#         rot_z(q[3]) @ trans_x(0.110)
#     ]
#     for T_i in link_transforms:
#         T = T @ T_i
#         positions.append(T[:3, 3])
#     return np.array(positions).T

def init():
    line.set_data([], [])
    path.set_data([], [])
    return line, path

def simulate(t):
    global q

    dq = np.array([0.3, 0.4, 0.2, -0.1])  # example joint velocity
    q += dt * dq

    points = extract_joint_positions(q, link_params=(0.135, 0.147, 0.123, 0.110))
    line.set_data(points[0], points[1])
    PPx.append(points[0, -1])
    PPy.append(points[1, -1])
    path.set_data(PPx, PPy)

    for i in range(4):
        q_hist[i].append(q[i])
    time_vector.append(t)

    return line, path

# run simulation
animation = anim.FuncAnimation(fig, simulate, tt, interval=1, blit=True, init_func=init, repeat=False)
plt.show()

# plot joint angles
plt.title('Joint Positions')
plt.xlabel('Time [s]')
plt.ylabel('Angle [rad]')
plt.grid(True)
for i in range(4):
    plt.plot(time_vector, q_hist[i], label=f'q{i+1}')
plt.legend()
plt.show()