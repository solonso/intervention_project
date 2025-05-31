import numpy as np
import matplotlib.pyplot as plt

# load the error log
error = np.loadtxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", delimiter=",")

time_vector = np.arange(error.shape[0]) * 0.05  # 20Hz control loop

# plot each task error norm
# for i in range(error.shape[1]):
#     plt.plot(time_vector, error[:, i], label=f"Task {i+1}")

for i in range(error.shape[1]):
    data = error[:, i]
    if np.all(data == 0):
        data = data + (i + 1) * 1e-4  # small offset based on task index
    plt.plot(time_vector, data, label=f"Task {i+1}")


# plot joint limit bounds if needed (for JointLimits task)
plt.axhline(y=-0.45, color='r', linestyle='--', label='-0.45 rad bound')
plt.axhline(y=0.45, color='r', linestyle='--', label='0.45 rad bound')

plt.xlabel('Time [s]')
plt.ylabel('Error Norm')
plt.title('Task-Priority Control Error Norms')
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
