import os
import numpy as np
import matplotlib.pyplot as plt

log_dir = "error_logs"
sampling_period = 0.05  # adjust if your control loop rate is different

# List all *_error_log.csv files
log_files = [f for f in os.listdir(log_dir) if f.endswith("tp_error_log.csv")]

# Load task limits if available
limits_path = os.path.join(log_dir, "tp_task_limits.csv")
task_limits = None
if os.path.exists(limits_path):
    task_limits = np.loadtxt(limits_path, delimiter=",", skiprows=1)

for log_file in log_files:
    log_path = os.path.join(log_dir, log_file)

    # Read task names from the header
    with open(log_path, 'r') as f:
        header_line = f.readline().strip()[1:]  # remove '#'
        task_names = header_line.split(",")

    # Load log data
    data = np.loadtxt(log_path, delimiter=",", skiprows=1)

    # Skip empty or invalid files
    if data.size == 0:
        print(f"Skipping empty file: {log_file}")
        continue

    # Ensure data is 2D (N, tasks)
    if data.ndim == 1:
        data = data.reshape(-1, 1)

    time_vector = np.arange(data.shape[0]) * sampling_period

    # --- Plot Error Norms ---
    plt.figure(figsize=(12, 6))
    for i, task_name in enumerate(task_names):
        if i >= data.shape[1]:
            print(f"Skipping missing column for task: {task_name}")
            continue

        signal = data[:, i]
        if np.all(signal == 0):
            signal = signal + (i + 1) * 1e-4  # avoid flat lines

        plt.plot(time_vector, signal, label=task_name)

        if (
            task_limits is not None
            and i < task_limits.shape[0]
            and "Joint" in task_name
            and "limit" in task_name
        ):
            upper, upper_act, lower, lower_act = task_limits[i]
            if not np.isnan(upper):
                upper_bound = upper - upper_act
                lower_bound = lower + lower_act
                plt.axhline(y=upper_bound, color='red', linestyle='--', linewidth=1.0)
                plt.axhline(y=lower_bound, color='red', linestyle='--', linewidth=1.0)

    plt.xlabel("Time [s]")
    plt.ylabel("Error Norm")
    plt.title(f"Error Norms: {log_file}")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.show()

    # --- Plot dq Velocities ---
    plt.figure(figsize=(10, 6))
    for i in range(data.shape[1]):
        plt.plot(time_vector, data[:, i], label=f'dq_{i}')
    plt.xlabel("Time [s]")
    plt.ylabel("Velocity Command")
    plt.title(f"Velocity Commands: {log_file}")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()
    plt.show()
