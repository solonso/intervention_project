
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as anim
from swift_kinematics import * #forward_kinematics, compute_geometric_jacobian, rot_z, trans_x, trans_z

# simulation parameters
dt = 1.0 / 60.0
T_total = 10.0
tt = np.arange(0, T_total, dt)

link_params=(0.0, 0.147, 0.143, 0.04)

# control setup
q = np.array([0.0, 0.0, 0.0, 0.0])
K = np.eye(3)
controller_solution = "DLS"   # "transpose", "peusdoinverse", "DLS"
lambda_ = 0.1

# fixed target point
sigma_d = np.array([0.25, 0.1, 0.3])

# storage
PPx, PPy = [], []
error_norms = []

fig = plt.figure()
ax = fig.add_subplot(111, autoscale_on=False, xlim=(-0.5, 0.5), ylim=(-0.5, 0.5))
ax.set_title(f'{controller_solution} control')
ax.set_xlabel('x [m]')
ax.set_ylabel('y [m]')
ax.set_aspect('equal')
ax.grid()
line, = ax.plot([], [], 'o-', lw=2)
path, = ax.plot([], [], 'c-', lw=1)
point, = ax.plot([], [], 'rx')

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
    line.set_data([], [])
    path.set_data([], [])
    point.set_data([], [])
    return line, path, point

def simulate(i):
    global q
    sigma, _ = forward_kinematics(q, link_params)
    err = sigma_d - sigma
    v = K @ err
    J = compute_geometric_jacobian(q, link_params)
    dq = control(controller_solution, J[:3, :]) @ v
    q[:] = q + dt * dq

    points = extract_joint_positions(q, link_params)
    line.set_data(points[0], points[1])
    PPx.append(sigma[0])
    PPy.append(sigma[1])
    path.set_data(PPx, PPy)
    point.set_data(sigma_d[0], sigma_d[1])
    error_norms.append(np.linalg.norm(err))

    return line, path, point

animation = anim.FuncAnimation(fig, simulate, frames=len(tt),
                                interval=20, blit=True, init_func=init, repeat=False)
plt.show()

plt.figure()
plt.plot(tt, error_norms, label='control error norm')
plt.xlabel('Time [s]')
plt.ylabel('||error||')
plt.grid(True)
plt.legend()
plt.show()