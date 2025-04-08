
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from mpl_toolkits.mplot3d import Axes3D
from swift_kinematics import *

# simulation parameters
dt = 0.01
Tt = 10
tt = np.arange(0, Tt, dt)

# initial joint configuration
q = np.array([0.2, 0.3, 0.1, 0.1])

link_params=(0.02, 0.147, 0.143, 0.04)

# plot setup
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_title('Geometric Kinematics - SwiftPro 3D')
ax.set_xlabel('x [m]')
ax.set_ylabel('y [m]')
ax.set_zlabel('z [m]')
ax.set_xlim([-0.7, 0.7])
ax.set_ylim([-0.9, 0.7])
ax.set_zlim([0.0, 0.6])
line, = ax.plot([], [], [], 'o-', lw=2)
path, = ax.plot([], [], [], 'r-', lw=1)

PPx, PPy, PPz = [], [], []
q_hist = [[] for _ in range(4)]
time_vector = []

def init():
    line.set_data([], [])
    line.set_3d_properties([])
    path.set_data([], [])
    path.set_3d_properties([])
    return line, path

def simulate(t):
    global q

    dq = np.array([0.3, 0.4, 0.2, -0.1])

    # cycle = int(t) % 4
    # dq = np.zeros(4)
    # dq[cycle] = 0.3

    # dq = 0.2 * np.array([
    #     np.cos(0.3 * t),
    #     np.sin(0.4 * t),
    #     np.cos(0.5 * t),
    #     np.sin(0.2 * t)
    # ])

    # dq = np.array([0.2, 0.25, 0.15, 0.1]) + 0.02 * np.sin(2 * np.pi * 0.1 * t + np.array([0, 1, 2, 3]))

    # dq = np.array([0.2, -0.2, 0.2, -0.2])

    # dq = np.array([0.05, 0.1, 0.15, 0.2])

    # dq = 0.3 * np.sin(0.5 * t + np.array([0, np.pi/2, np.pi, 3*np.pi/2]))

    q += dt * dq

    points = extract_joint_positions(q, link_params)
    line.set_data(points[0], points[1])
    line.set_3d_properties(points[2])
    PPx.append(points[0, -1])
    PPy.append(points[1, -1])
    PPz.append(points[2, -1])
    path.set_data(PPx, PPy)
    path.set_3d_properties(PPz)

    for i in range(4):
        q_hist[i].append(q[i])
    time_vector.append(t)

    return line, path

animation = anim.FuncAnimation(fig, simulate, tt, interval=1, blit=True, init_func=init, repeat=False)
plt.show()

# plot joint angles
plt.figure()
plt.title('Joint Positions')
plt.xlabel('Time [s]')
plt.ylabel('Angle [rad]')
plt.grid(True)
for i in range(4):
    plt.plot(time_vector, q_hist[i], label=f'q{i+1}')
plt.legend()
plt.show()