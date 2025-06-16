#!/usr/bin/env python
import rospy
import numpy as np

from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import JointPosition

class ArmHomeControl:
    def __init__(self, home_joints=None, keep_arm_home=True):
        """Initialize arm home position controller"""
        self.keep_arm_home = keep_arm_home
        self.home_joints = home_joints
        if home_joints is None:
            self.home_joints = [1.57, -0.5, -0.5, -1.57]  # Safe home position
        
        self.robot = None
        self.arm_tp = None
        self.arm_initialized = False
        self.last_control_time = rospy.Time.now()
        self.control_interval = 0.2  # Run control step every 0.2 seconds to further reduce interference

    def setup_arm_home_control(self):
        """Setup TaskPriority controller for maintaining arm at home position"""
        if self.robot is None:
            self.robot = MobileManipulator()
        
        # Dummy goal for TaskPriority (not used for position control)
        goals = [np.array([0, 0, 0])]
        
        # Create tasks for joint position control
        tasks = [
            JointPosition("Joint 1 Position", np.array([self.home_joints[0]]), self.robot, joint=0),
            JointPosition("Joint 2 Position", np.array([self.home_joints[1]]), self.robot, joint=1),
            JointPosition("Joint 3 Position", np.array([self.home_joints[2]]), self.robot, joint=2),
            JointPosition("Joint 4 Position", np.array([self.home_joints[3]]), self.robot, joint=3),
        ]

        self.arm_tp = TaskPriority(
            robot=self.robot,
            goals=goals,
            tasks=tasks,
            tolerance=0.02,
            use_timer=False,  # We'll control manually
            weight=[1e8, 1e8, 1e8, 1e8, 1.0, 1.0],  # High priority on joint positions
            caller="ArmHomeControl",
            damping=0.05
        )
        
        rospy.loginfo(f"Arm home controller initialized with joints: {self.home_joints}")
        self.arm_initialized = True

    def maintain_arm_home(self):
        """Maintain arm at home position - call this during operations"""
        if not self.keep_arm_home:
            return True
            
        if self.arm_tp is None:
            self.setup_arm_home_control()
            if self.arm_tp is None:
                rospy.logwarn("Failed to initialize arm home controller")
                return False

        # Check if enough time has passed since last control step
        current_time = rospy.Time.now()
        if (current_time - self.last_control_time).to_sec() < self.control_interval:
            return True  # Skip this control step to avoid overloading

        try:
            # Run control step
            dq, err_norm = self.arm_tp.run_control_step()
            self.arm_tp.send_velocity(dq)
            
            # Update last control time
            self.last_control_time = current_time
            
            # Log status periodically
            rospy.loginfo_throttle(10.0, f"Arm home maintenance - Error: {err_norm:.6f}")
            
            return True
        except Exception as e:
            rospy.logwarn(f"Arm home maintenance error: {e}")
            return False

    def stop_arm_motion(self):
        """Stop all arm motion"""
        if self.arm_tp is not None:
            try:
                zero_dq = np.zeros((self.robot.getDOF(), 1))
                self.arm_tp.send_velocity(zero_dq)
                rospy.loginfo("Stopped arm motion")
            except Exception as e:
                rospy.logwarn(f"Error stopping arm motion: {e}") 