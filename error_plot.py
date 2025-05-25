#### # Retry loading dq data while skipping the header row


# import rosbag
# import numpy as np
# import matplotlib.pyplot as plt
# from std_msgs.msg import Float64MultiArray

# bag_path = "/home/chibuzo/rosbags/tp_logs.bag"
# bag = rosbag.Bag(bag_path)

# task_errors = []
# dq_values = []
# timestamps = []

# # Read task errors
# for topic, msg, t in bag.read_messages(topics=["/tp/task_errors"]):
#     task_errors.append(msg.data)
#     timestamps.append(t.to_sec())

# # Read dq values
# for topic, msg, t in bag.read_messages(topics=["/tp/joint_velocities"]):
#     dq_values.append(msg.data)

# bag.close()

# # time_vector = np.array(timestamps) - timestamps[0]  # relative time

# # task_errors = np.array(task_errors)
# # dq_values = np.array(dq_values)

# time_vector = np.array(timestamps) - timestamps[0]  # relative time

# # Pad task_errors
# max_len = max(len(e) for e in task_errors)
# task_errors = np.array([list(e) + [0.0] * (max_len - len(e)) for e in task_errors])

# # Pad dq_values
# max_len_dq = max(len(e) for e in dq_values)
# dq_values = np.array([list(e) + [0.0] * (max_len_dq - len(e)) for e in dq_values])


# # ========== Task Errors Plot ==========
# plt.figure()
# for i in range(task_errors.shape[1]):
#     data = task_errors[:, i]
#     if np.all(data == 0):
#         data = data + (i + 1) * 1e-4
#     plt.plot(time_vector, data, label=f"Task {i}")

# plt.xlabel("Time [s]")
# plt.ylabel("Error Norm")
# plt.title("Task-Priority Control Error Norms")
# plt.legend()
# plt.grid(True)
# plt.tight_layout()

# # ========== Joint Velocities Plot ==========
# plt.figure()
# for i in range(dq_values.shape[1]):
#     plt.plot(time_vector, dq_values[:, i], label=f'dq_{i}')

# plt.xlabel("Time [s]")
# plt.ylabel("Joint Velocities [rad/s]")
# plt.title("Joint Velocity Commands Over Time")
# plt.legend()
# plt.grid(True)
# plt.tight_layout()

# plt.show()
#!/usr/bin/env python
import rosbag
import numpy as np
import matplotlib.pyplot as plt
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

# === Paths ===
bag_path = "/home/chibuzo/rosbags/tp_logs.bag"
log_csv_path = "/home/chibuzo/catkin_ws/src/intervention_project/error_logs/tp_error_log.csv"
limit_csv_path = "/home/chibuzo/catkin_ws/src/intervention_project/error_logs/tp_task_limits.csv"

# === Load bag ===
bag = rosbag.Bag(bag_path)

task_errors = []
dq_values = []
timestamps = []
ee_x, ee_y = [], []
odom_x, odom_y = [], []

# === Extract data ===
for topic, msg, t in bag.read_messages(topics=["/tp/task_errors"]):
    task_errors.append(list(msg.data))
    timestamps.append(t.to_sec())

for topic, msg, t in bag.read_messages(topics=["/tp/joint_velocities"]):
    dq_values.append(list(msg.data))

for topic, msg, t in bag.read_messages(topics=["/pose_EE"]):
    ee_x.append(msg.pose.position.x)
    ee_y.append(msg.pose.position.y)

for topic, msg, t in bag.read_messages(topics=["/turtlebot/kobuki/odom"]):
    odom_x.append(msg.pose.pose.position.x)
    odom_y.append(msg.pose.pose.position.y)

bag.close()

# === Time vector ===
time_vector = np.array(timestamps) - timestamps[0]

# === Pad arrays ===
max_len_err = max(len(e) for e in task_errors) if task_errors else 0
task_errors = np.array([e + [0.0] * (max_len_err - len(e)) for e in task_errors]) if task_errors else np.array([])

max_len_dq = max(len(e) for e in dq_values) if dq_values else 0
dq_values = np.array([e + [0.0] * (max_len_dq - len(e)) for e in dq_values]) if dq_values else np.array([])

# === Load task names ===
try:
    with open(log_csv_path, 'r') as f:
        header_line = f.readline().strip()
        if header_line.startswith('#'):
            header_line = header_line[1:]
        task_names = header_line.split(",")
except Exception as e:
    print(f"[WARN] Could not load task names: {e}")
    task_names = [f"Task {i}" for i in range(task_errors.shape[1])]

# === Load task limits ===
try:
    task_limits = np.loadtxt(limit_csv_path, delimiter=",", skiprows=1)
except Exception as e:
    print(f"[WARN] Could not load task limits: {e}")
    task_limits = None

# === Plot Task Errors ===
plt.figure()
for i in range(task_errors.shape[1]):
    data = task_errors[:, i]
    name = task_names[i] if i < len(task_names) else f"Task {i}"

    if np.all(data == 0):
        data = data + (i + 1) * 1e-4

    plt.plot(time_vector, data, label=name)

    if task_limits is not None and "Joint" in name and "limit" in name:
        try:
            upper, upper_act, lower, lower_act = task_limits[i]
            plt.axhline(y=upper - upper_act, color='red', linestyle='--', linewidth=1.2)
            plt.axhline(y=lower + lower_act, color='red', linestyle='--', linewidth=1.2)
        except Exception as e:
            print(f"[WARN] Could not plot limits for {name}: {e}")

plt.xlabel("Time [s]")
plt.ylabel("Error Norm")
plt.title("Task-Priority Control Error Norms")
plt.legend()
plt.grid(True)
plt.tight_layout()

# === Plot dq values ===
if dq_values.size > 0:
    plt.figure()
    for i in range(dq_values.shape[1]):
        plt.plot(time_vector, dq_values[:, i], label=f'dq_{i}')
    plt.xlabel("Time [s]")
    plt.ylabel("Joint Velocities [rad/s]")
    plt.title("Joint Velocity Commands Over Time")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

# === Plot EE Trajectory ===
if ee_x and ee_y:
    plt.figure()
    plt.plot(ee_x, ee_y, label="End Effector", color="blue")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("End Effector Trajectory (x-y)")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

# === Plot Mobile Base Trajectory ===
if odom_x and odom_y:
    plt.figure()
    plt.plot(odom_x, odom_y, label="Mobile Base", color="orange")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Mobile Base Trajectory (x-y)")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

# === Overlay Plot ===
if ee_x and ee_y and odom_x and odom_y:
    plt.figure()
    plt.plot(ee_x, ee_y, label="End Effector", color="blue")
    plt.plot(odom_x, odom_y, label="Mobile Base", color="orange")
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.title("Overlay: EE vs Mobile Base Trajectories")
    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

plt.show()


