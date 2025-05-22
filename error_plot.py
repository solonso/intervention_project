import numpy as np
import matplotlib.pyplot as plt

# Load task names from header
with open("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", 'r') as f:
    header_line = f.readline().strip()[1:]  # remove '#'
    task_names = header_line.split(",")

# Load error data (skip header)
error = np.loadtxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", delimiter=",", skiprows=1)
time_vector = np.arange(error.shape[0]) * 0.05  # assuming 20Hz

# Load task limits (if they exist)
try:
    task_limits = np.loadtxt("/home/chibuzo/catkin_ws/src/intervention_project/task_limits.csv", delimiter=",", skiprows=1)
except:
    task_limits = None

# Plot each task
for i, task_name in enumerate(task_names):
    data = error[:, i]

    if np.all(data == 0):
        data = data + (i + 1) * 1e-4  # avoid flat lines

    plt.plot(time_vector, data, label=task_name)

    # If limits available and task is a JointLimit
    if task_limits is not None and "Joint" in task_name and "limit" in task_name:
        upper, upper_act, lower, lower_act = task_limits[i]
        if not np.isnan(upper):
            upper_bound = upper - upper_act
            lower_bound = lower + lower_act

            plt.axhline(y=upper_bound, color='red', linestyle='--', linewidth=1.5)
            plt.axhline(y=lower_bound, color='red', linestyle='--', linewidth=1.5)

plt.xlabel('Time [s]')
plt.ylabel('Error Norm')
plt.title('Task-Priority Control Error Norms')
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
