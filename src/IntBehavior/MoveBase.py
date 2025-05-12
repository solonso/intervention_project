import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import Position3D

class MoveBase(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name) 
        self.tolerance = 0.01
        self.current_idx = 0
        self.robot = MobileManipulator()
        self.tp = None
        self.blackboard = py_trees.blackboard.Client(name="blackboard")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

    def setup(self):
        try:
            goal = np.array(self.blackboard.goal)
            if goal.size != 3:
                self.logger.warning(f"MoveBase: Invalid goal shape or empty goal: {goal}")
                return True
            goal = goal.reshape(3, 1)
        except (AttributeError, ValueError, TypeError) as e:
            self.logger.warning(f"MoveBase: Goal not properly set on blackboard: {e}")
            return True

        self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[goal], tasks=self.tasks,
                            tolerance=self.tolerance, use_timer=False,
                            weight=[100, 100, 1000, 1000, 1000, 1000])
        return True
    def initialise(self):
        if self.tp is not None:
            return  # already initialized

        try:
            goal = np.array(self.blackboard.goal)
            if goal.size != 3:
                self.logger.warning(f"MoveBase: Invalid goal shape or empty goal: {goal}")
                return
            goal = goal.reshape(3, 1)
        except (AttributeError, ValueError, TypeError) as e:
            self.logger.warning(f"MoveBase: Goal not properly set on blackboard: {e}")
            return

        self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[goal], tasks=self.tasks,
                            tolerance=self.tolerance, use_timer=False,
                            weight=[100, 100, 1000, 1000, 1000, 1000])
        self.logger.info("MoveBase: TaskPriority initialized.")

    def update(self):
        print("[MoveBase] q shape:", self.tp.q.shape)
        if self.tp is None:
            self.logger.warning("MoveBase: TaskPriority not initialized due to missing goal")
            return py_trees.common.Status.FAILURE  # Or RUNNING if you expect goal to be set later

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        if err_norm < self.tolerance:
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING
