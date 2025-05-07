import rospy
import py_trees
import sys
import os
import numpy as np

# Append the src directory to the Python path
sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', 'src'))

from tp_manipulator import TaskPriority

class PickBehavior(py_trees.behaviour.Behaviour):
    def __init__(self, name="PickBehavior"):
        super(PickBehavior, self).__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key="goals", access=py_trees.common.Access.READ)
        self.pick_complete = False

    def setup(self):
        rospy.loginfo(f"[{self.name}] Setup")
        self.pick_complete = False

    def initialise(self):
        rospy.loginfo(f"[{self.name}] Initialise")
        self.pick_complete = False

    def update(self):
        """
        Trigger the robot's pick action:
        - Retrieve the goal from blackboard
        - Pass it to the TaskPriority object
        - Execute pick logic (simulated here)
        """
        rospy.loginfo(f"[{self.name}] Executing pick routine...")

        if not hasattr(self.blackboard, 'goals') or len(self.blackboard.goals) == 0:
            rospy.logwarn(f"[{self.name}] No goals available in blackboard.")
            return py_trees.common.Status.FAILURE

        goal = self.blackboard.goals[0]
        goal = np.array([goal[0], goal[1], 0.4])

        tp_controller = TaskPriority(goal=goal)

        rospy.sleep(60)
        # need to integrate position reaced

        if not self.pick_complete:
            self.pick_complete = True
            rospy.loginfo(f"[{self.name}] Pick action completed for goal: {goal}")
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.SUCCESS

