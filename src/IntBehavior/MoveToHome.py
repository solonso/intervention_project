import rospy
import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *

class MoveToHome(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name)
        self.goals = [np.array([-0.30, 0, -0.20])]  # ensure it's a list of arrays
        self.tolerance = 0.01
        self.current_idx = 0
        self.robot = MobileManipulator()
        self.tp = None

    def setup(self):
        goal = self.goals[self.current_idx].reshape(3, 1)
        # self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
        self.tasks = [
            # JointPosition("J1", np.array([-0.5]), self.robot, joint=1),
            # JointPosition("Back1", np.array([-0.5]), self.robot, joint=2),
            JointLimits(
                "Joint 1 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                1
            ),

            JointLimits(
                "Joint 2 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                2
            ),
            JointLimits(
                "Joint 3 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                3
            ),

            JointLimits(
                "Joint 4 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                4
            ),
            JointLimits(
                "Joint 5 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                5
            ),

            JointLimits(
                "Joint 6 limit",
                np.array([[0.0]]),
                np.array([0.5, 0.05, -0.5, 0.05]),
                6
            ),
            Position3D("EE Position", goal, self.robot, link=6)] 
        self.tp = TaskPriority(robot=self.robot, goals=self.goals, tasks=self.tasks,\
                               tolerance=self.tolerance, use_timer=False, \
                               weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]

                              )
        return True
    
    def update(self):
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        if err_norm < self.tolerance:
            self.current_idx = (self.current_idx + 1) % len(self.goals)

            # Save start_pos directly (no TF needed)
            self.blackboard = py_trees.blackboard.Client(name="MoveToHome")
            self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
            self.blackboard.start_pos = self.goals[0].tolist()
            rospy.loginfo(f"[MoveToHome] start_pos saved: {self.blackboard.start_pos}")

            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING

# JointPosition("J1", np.array([-0.5]), self.robot, joint=1),
            # JointPosition("Back1", np.array([-0.5]), self.robot, joint=2),