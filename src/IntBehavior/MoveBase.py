import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *

class MoveBase(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveBase", goal = np.array([0.2267636983169091*5, -0.003391963579206585, -0.2791825008726011])):
        super().__init__(name)
        self.tolerance = 0.20
        self.robot = MobileManipulator()
        self.tp = None
        self.goal = goal

        self.blackboard = py_trees.blackboard.Client(name="MoveBaseBB")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)
        self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)

    def initialise(self):
        self.tp = None
        if self.goal is None:
            self.logger.warning("[MoveBase] No valid goal found in blackboard.")
            return

        self.tasks = [
            Position3D("EE Position", self.goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[self.goal], tasks=self.tasks,
                               tolerance=self.tolerance, use_timer=False,
                               weight=[100, 100, 1000, 1000, 1000, 1000])
        self.logger.info("[MoveBase] TaskPriority initialized.")

    def update(self):
        if self.tp is None:
            self.initialise()
            if self.tp is None:
                return py_trees.common.Status.FAILURE

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        T = self.tp.robot.getEETransform()
        print(f"Current EE Base position: {T[0, 3]}, {T[1, 3]}, {T[2, 3]}")
        EE_pos = [T[0, 3], T[1, 3], T[2, 3]]
        if err_norm < self.tolerance:
            self.blackboard.set("goal", EE_pos)
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING
