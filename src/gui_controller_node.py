#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float64MultiArray
import tkinter as tk
from threading import Thread

class VelocitySliderGUI:
    def __init__(self, master):
        self.master = master
        self.master.title("SwiftPro Joint Velocity Control")

        self.pub = rospy.Publisher(
            'arm_cmd_vel',
            Float64MultiArray,
            queue_size=10
        )

        self.sliders = []
        self.values = [0.0] * 4

        for i in range(4):
            frame = tk.Frame(master)
            frame.pack(pady=5)

            label = tk.Label(frame, text=f"Joint {i+1}")
            label.pack(side=tk.LEFT)

            slider = tk.Scale(
                frame, from_=-1.0, to=1.0,
                resolution=0.01, orient=tk.HORIZONTAL,
                length=200,
                command=lambda val, idx=i: self.update_value(idx, float(val))
            )
            slider.pack(side=tk.LEFT)
            self.sliders.append(slider)

            zero_button = tk.Button(frame, text="Zero", command=lambda idx=i: self.zero_joint(idx))
            zero_button.pack(side=tk.LEFT, padx=5)

        zero_all_btn = tk.Button(master, text="STOP", fg="white", bg="red", command=self.zero_all)
        zero_all_btn.pack(pady=10)

    def update_value(self, index, value):
        self.values[index] = value
        msg = Float64MultiArray(data=self.values)
        self.pub.publish(msg)

    def zero_joint(self, index):
        self.sliders[index].set(0.0)

    def zero_all(self):
        for i in range(4):
            self.sliders[i].set(0.0)

def ros_spin():
    """Keep ROS spinning in a separate thread."""
    rospy.spin()

def main():
    rospy.init_node('swiftpro_gui_controller', anonymous=True)

    # Start ROS spinning in a separate thread
    ros_thread = Thread(target=ros_spin)
    ros_thread.start()

    # Start the Tkinter GUI
    root = tk.Tk()
    gui = VelocitySliderGUI(root)

    # Handle ROS shutdown gracefully
    def on_close():
        rospy.signal_shutdown("GUI closed")
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()

    # Wait for the ROS thread to finish
    ros_thread.join()

if __name__ == '__main__':
    main()
