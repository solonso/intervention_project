import py_trees
import rospy
import py_trees.blackboard as bb
import rospkg
import time

from MyBehaviours import FollowPath, PlanPath, DetectArucoPose, PickBehavior, PlaceBehavior

class RetryUntilSuccess(py_trees.decorators.Decorator):
    def __init__(self, child, name="RetryUntilSuccess"):
        super(RetryUntilSuccess, self).__init__(child=child, name=name)

    def update(self):
        child_status = self.decorated.status

        if child_status == py_trees.common.Status.SUCCESS:
            return py_trees.common.Status.SUCCESS
        elif child_status == py_trees.common.Status.FAILURE:
            # If failure, reset the child and retry
            self.decorated.stop(py_trees.common.Status.INVALID)
            return py_trees.common.Status.RUNNING
        else:
            # If running, continue running without stopping/resetting
            return py_trees.common.Status.RUNNING
        

if __name__ == "__main__":
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")

    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.set("goals",  [[2, 0.7],[3,1]])
    

    ##########################
    # Behaviour Tree
    ##########################
    # DetectObj: behaviour to detect object pose with aruco
    # PlanPath: behaviour to plan path to the goal
    # FollowPath: behaviour to follow the planned path
    # Pick: behaviour to pick an object
    #       - prepositioning mobile base + arm to approach position
    #       - activate vacuum 
    #       - move arm to pick position
    #       - move arm and detect movement of the aruco to check if the object is picked
    #       - move arm to safe position
    # PlanPath: behaviour to plan path to the goal
    # FollowPath: behaviour to follow the planned path
    # Place: behaviour to place the object
    #       - prepositioning mobile base + arm to approach position
    #       - move arm to place position
    #       - deactivate vacuum
    #       - move arm and detect movement of the aruco to check if the object is placed
    #       - move arm to safe position
    detect_pose = DetectArucoPose("DetectArucoPose",blackboard) 
    plan_to_pick = PlanPath("PlanToPick", blackboard)
    follow_to_pick = FollowPath("FollowToPick")
    pick = PickBehavior("PickBehavior")
    plan_to_place = PlanPath("PlanToPlace", blackboard)
    follow_to_place = FollowPath("FollowToPlace")
    place = PlaceBehavior("PlaceBehavior")

    root = py_trees.composites.Sequence(name="Root", memory=True)
    root.add_children([
        detect_pose,
        # plan_to_pick,
        # follow_to_pick,
        pick,         
        # plan_to_place,
        # follow_to_place,
        place         
    ])

    rospack = rospkg.RosPack()
    filepath = rospack.get_path("intervention_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)

    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)

    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass