import numpy as np
import matplotlib.pyplot as plt
# import seaborn as sns # TODO: update plot using seaborn

error = np.loadtxt("/home/chibuzo/catkin_ws/src/intervention_project/error_log.csv", delimiter=",")
t = np.arange(len(error)) * 0.05  # control rate = 20 Hz

plt.plot(t, error, label="||e||", linewidth=2)
plt.xlabel("Time [s]")
plt.ylabel("Error Norm")
plt.title("End-Effector Task Error Over Time")
plt.grid(True)
plt.legend()
plt.tight_layout()
plt.show()
