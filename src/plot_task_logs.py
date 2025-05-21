# import matplotlib.pyplot as plt
# import pickle

# # Load from file
# with open('/tmp/task_logs.pkl', 'rb') as f:
#     data = pickle.load(f)

# time = data['time']
# ee_errors = data['EE Position']
# joint2_pos = data['Joint limits']

# # Plot
# fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))

# # Subplot 1: EE Position Error Norm
# ax1.plot(time, ee_errors, label='||e_position||', color='blue', linewidth=2)
# ax1.set_ylabel("Error Norm")
# ax1.set_title("3D End-Effector Position Error Norm")
# ax1.grid()
# ax1.legend()

# # Subplot 2: Joint 2 Limits Monitoring
# ax2.plot(time, joint2_pos, label="Joint 2 Position", color='green', linewidth=2)
# ax2.axhline(y=0.2, color='r', linestyle='--', label='Upper Limit')
# ax2.axhline(y=-0.5, color='r', linestyle='--', label='Lower Limit')
# ax2.set_ylabel("Joint Angle [rad]")
# ax2.set_xlabel("Time [s]")
# ax2.set_title("Joint 2 Position Monitoring")
# ax2.grid()
# ax2.legend()

# plt.tight_layout()
# plt.show()

import numpy as np
import matplotlib.pyplot as plt

error = np.loadtxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", delimiter=",")
time_vector = np.arange(error.shape[0]) * 0.05  # or match your actual control rate

for i in range(error.shape[1]):
    data = error[:, i]
    if np.all(data == 0):
        data = data + (i + 1) * 1e-4  # offset if zero
    plt.plot(time_vector, data, label=f"Task {i+1}")

# Joint limit boundaries
plt.axhline(y=-0.5, color='r', linestyle='--', label='Lower Limit (-0.5 rad)')
plt.axhline(y=0.2, color='r', linestyle='--', label='Upper Limit (0.2 rad)')

plt.xlabel('Time [s]')
plt.ylabel('Error Norm')
plt.title('Task-Priority Control Error Norms')
plt.legend()
plt.grid(True)
plt.tight_layout()
plt.show()
