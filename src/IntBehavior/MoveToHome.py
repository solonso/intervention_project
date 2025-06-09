import rospy
import numpy as np
import os
import py_trees
import tf
import tf.transformations as tft

from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *

class MoveToHome(py_trees.behaviour.Behaviour):
    def __init__(self, name, home_joints=None):
        super().__init__(name)
        self.home_joints = home_joints
        if home_joints is None:
            self.home_joints = [1.57, -0.5, -0.5, 1.57]

        self.goals = [np.array([0, 0, 0])]
        self.tolerance = 0.02
        self.current_idx = 0

        self.robot = MobileManipulator()
        self.tp = None
        self.error_log = []

        self.tf_listener = tf.TransformListener()
        rospy.sleep(1.0)

    def setup(self):
        # Define tasks for moving joints to home
        self.tasks = [
            JointPosition("Joint 1 Position", np.array([self.home_joints[0]]), self.robot, joint=0),
            # JointPosition("Joint 2 Position", np.array([self.home_joints[1]]), self.robot, joint=1),
            JointPosition("Joint 3 Position", np.array([self.home_joints[2]]), self.robot, joint=2),
        ]

        self.tp = TaskPriority(
            robot=self.robot,
            goals=self.goals,
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[1e8, 1e8, 1.0, 1.0, 1.0, 1.0],
            caller="MoveToHome"
        )
        return True

    def update(self):
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        T = self.tp.robot.getEETransform()
        rospy.loginfo(f"[MoveToHome] EE Position: x={T[0, 3]:.3f}, y={T[1, 3]:.3f}, z={T[2, 3]:.3f}")
        rospy.loginfo(f"[MoveToHome] Error norm: {err_norm:.6f}")

        task_errors = [np.linalg.norm(task.getError()) for task in self.tp.tasks]
        timestamp = rospy.get_time()
        self.error_log.append([timestamp] + task_errors)

        if err_norm < self.tolerance:
            self.current_idx = (self.current_idx + 1) % len(self.goals)

            # Get current robot position (EE transform)
            current_pos = np.array([T[0, 3], T[1, 3], T[2, 3]])
            
            # Apply offset (same as before)
            adjusted_goal = current_pos.copy()
            adjusted_goal[0] -= 2 * 0.3272562135696976

            # Store as list on blackboard (append instead of overwrite)
            self.blackboard = py_trees.blackboard.Client(name="MoveToHome", namespace=None)
            self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
            
            # Get existing start_pos list or create new one
            try:
                current_start_pos = getattr(self.blackboard, "start_pos", [])
                if not isinstance(current_start_pos, list):
                    current_start_pos = []
            except:
                current_start_pos = []
            
            # Append new position to the list
            current_start_pos.append(adjusted_goal.tolist())
            self.blackboard.start_pos = current_start_pos

            rospy.loginfo(f"[MoveToHome] Added start_pos[{len(current_start_pos)-1}]: {adjusted_goal.tolist()}")
            rospy.loginfo(f"[MoveToHome] Total start positions: {len(current_start_pos)}")
            
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.SUCCESS:
            self.tp.save_error_log("MoveToHome")
