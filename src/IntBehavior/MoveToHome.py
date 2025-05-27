import rospy
import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *

class MoveToHome(py_trees.behaviour.Behaviour):
    def __init__(self, name, goals = [np.array([0.3272562135696976, -0.002613269784558674, -0.282578729362354])]):
        super().__init__(name)
        # self.goals = [np.array([0.30, 0, -0.20])]  # ensure it's a list of arrays
        self.goals = goals # [np.array([0.3272562135696976, -0.002613269784558674, -0.282578729362354])]
        self.tolerance = 0.01
        self.current_idx = 0
        self.robot = MobileManipulator()
        self.tp = None

    def setup(self):
        goal = self.goals[self.current_idx].reshape(3, 1)
        # self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
        self.tasks = [
            # JointPosition("Back1", np.array([-0.5]), self.robot, joint=1),
            # JointPosition("Back1", np.array([-0.5]), self.robot, joint=2),

            # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 0),
            # JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.5, 0.001, -0.70, 0.001]), 1),
            # JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.001, -0.60, 0.001]), 2),
            # JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 3),
            # JointLimits(
            #     "Joint 1 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     1
            # ),

            # JointLimits(
            #     "Joint 2 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     2
            # ),
            # JointLimits(
            #     "Joint 3 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     3
            # ),

            # JointLimits(
            #     "Joint 4 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     4
            # ),
            # JointLimits(
            #     "Joint 5 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     5
            # ),

            # JointLimits(
            #     "Joint 6 limit",
            #     np.array([[0.0]]),
            #     np.array([0.5, 0.05, -0.5, 0.05]),
            #     6
            # ),
            Position3D("EE Position", goal, self.robot, link=6)] 
        self.tp = TaskPriority(robot=self.robot, goals=self.goals, tasks=self.tasks,\
                               tolerance=self.tolerance, use_timer=False, \
                               weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]

                              )
        return True
    
    def update(self):
        dq, err_norm = self.tp.run_control_step()
        # _, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        T = self.tp.robot.getEETransform()
        print(f"Current EE Home position: {T[0, 3]}, {T[1, 3]}, {T[2, 3]}")

        if err_norm < self.tolerance:
            self.current_idx = (self.current_idx + 1) % len(self.goals)

            # Save start_pos directly (no TF needed)
            # self.blackboard = py_trees.blackboard.Client(name="MoveToHome")
            self.blackboard = py_trees.blackboard.Client(name="MoveToHome", namespace=None)

            self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
            # self.blackboard.start_pos = self.goals[0].tolist()
            adjusted_goal = self.goals[0].copy()
            adjusted_goal[0] -= (0.3272562135696976)*2  # Add num to x-axis (change index if needed)
            self.blackboard.start_pos = adjusted_goal.tolist()

            rospy.loginfo(f"[MoveToHome] start_pos saved: {self.blackboard.start_pos}")

            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING

