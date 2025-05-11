import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import Position3D

class MoveArm(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name) 
        self.tolerance = 0.01
        self.robot = MobileManipulator()
        self.tp = None
        self.blackboard = py_trees.blackboard.Client(name="blackboard")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

    def initialise(self):
        if self.tp is not None:
            return  # Already initialized

        try:
            goal = np.array(self.blackboard.goal)
            if goal.size != 3:
                self.logger.warning(f"MoveArm: Invalid goal shape or empty goal: {goal}")
                return
            goal = goal.reshape(3, 1)
        except (AttributeError, ValueError, TypeError) as e:
            self.logger.warning(f"MoveArm: Goal not properly set on blackboard: {e}")
            return

        self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[goal], tasks=self.tasks,
                               tolerance=self.tolerance, use_timer=False,
                               weight=[100000, 100000, 1, 1, 1, 1])
        self.logger.info("MoveArm: TaskPriority initialized.")

    def update(self):
        if self.tp is None:
            self.logger.warning("MoveArm: TaskPriority not initialized due to missing goal.")
            return py_trees.common.Status.FAILURE

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        if err_norm < self.tolerance: 
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING
