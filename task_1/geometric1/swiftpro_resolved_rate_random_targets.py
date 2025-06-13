
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from mpl_toolkits.mplot3d import Axes3D

from swiftpro_fk_jacobian_matrix_form import forward_kinematics, compute_geometric_jacobian, extract_joint_positions

# control setup
dt = 1.0 / 60.0
T_total = 10.0
tt = np.arange(0, T_total, dt)
q = np.array([0.0, 0.0, 0.0, 0.0])
K = np.eye(3)
lambda_ = 0.1

# link dimensions
link_params = {
    'a1': 0.0132,
    'a2': 0.1588,
    'a3': 0.056,
    'd2': 0.142,
    'z_offset': 0 #-0.0358
}

# random target generator
def new_goal():
    x = np.random.uniform(0.05, 0.25)
    y = np.random.uniform(0.05, 0.25)
    z = np.random.uniform(-0.15, -0.03)
    return np.array([x, y, z])

# initialize target
goal = new_goal()

# storage
PPx, PPy, PPz = [], [], []
error_norms = []
time_vector = []
last_log = 0

# plot setup
fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.set_xlim([-0.2, 0.4])
ax.set_ylim([-0.2, 0.4])
ax.set_zlim([-0.3, 0.1])
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')
line, = ax.plot([], [], [], 'o-', lw=3)
path, = ax.plot([], [], [], 'g-', lw=1)
target, = ax.plot([goal[0]], [goal[1]], [goal[2]], 'rx', markersize=8)

def control(J, err):
    JT = J.T
    return JT @ np.linalg.inv(J @ JT + lambda_**2 * np.eye(J.shape[0])) @ err

def init():
    global goal, last_log
    goal = new_goal()
    time_vector.clear()
    error_norms.clear()
    PPx.clear()
    PPy.clear()
    PPz.clear()
    line.set_data([], [])
    line.set_3d_properties([])
    path.set_data([], [])
    path.set_3d_properties([])
    target.set_data([goal[0]], [goal[1]])
    target.set_3d_properties([goal[2]])
    last_log = 0
    return line, path, target

goal_timer = [0]  # store time since current goal was set

def simulate(i):
    global q, goal, goal_timer

    sigma, _ = forward_kinematics(q,link_params)
    err = goal - sigma
    v = K @ err
    J = compute_geometric_jacobian(q, link_params)
    dq = control(J[:3, :], v)
    q += dt * dq

    goal_timer[0] += dt
    if np.linalg.norm(err) < 0.02 and goal_timer[0] > 2.0:
        goal = new_goal()
        goal_timer[0] = 0.0
        target.set_data([goal[0]], [goal[1]])
        target.set_3d_properties([goal[2]])

    joints = extract_joint_positions(q, link_params)
    line.set_data(joints[0], joints[1])
    line.set_3d_properties(joints[2])
    PPx.append(sigma[0])
    PPy.append(sigma[1])
    PPz.append(sigma[2])
    path.set_data(PPx, PPy)
    path.set_3d_properties(PPz)
    error_norms.append(np.linalg.norm(err))
    time_vector.append(i * dt)
    return line, path, target

ani = animation.FuncAnimation(fig, simulate, frames=len(tt), init_func=init,
                              interval=10, blit=True, repeat=True)
plt.show()

plt.figure()
plt.plot(time_vector, error_norms)
plt.xlabel("Time [s]")
plt.ylabel("||error||")
plt.grid(True)
plt.title("Resolved-rate control error (random targets)")
plt.show()
