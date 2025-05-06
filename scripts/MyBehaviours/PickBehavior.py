import rospy
import py_trees

class PickBehavior(py_trees.behaviour.Behaviour):
    def __init__(self, name="PickBehavior"):
        super(PickBehavior, self).__init__(name)
        self.blackboard = py_trees.blackboard.Blackboard()
        self.pick_complete = False

    def setup(self):
        rospy.loginfo(f"[{self.name}] Setup")
        self.pick_complete = False

    def initialise(self):
        rospy.loginfo(f"[{self.name}] Initialise")
        self.pick_complete = False

    def update(self):
        """
        Simulate or trigger the robot's pick action:
        - Move to pre-pick pose
        - Activate vacuum/gripper
        - Verify if object is grasped
        """
        # TODO: Implement real pick logic or ROS actions here

        rospy.loginfo(f"[{self.name}] Executing pick routine...")

        # For now, simulate successful pick after first tick
        if not self.pick_complete:
            self.pick_complete = True
            rospy.loginfo(f"[{self.name}] Pick action completed.")
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.SUCCESS
