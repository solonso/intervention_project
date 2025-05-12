#!/usr/bin/env python

import numpy as np
import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb
# from PlanBehavior.Explore import Explore
# from PlanBehavior.FindNBV import FindNBV
# from PlanBehavior.PlanPath import PlanPath
# from PlanBehavior.FollowPath import FollowPath

from IntBehavior.MoveToHome import MoveToHome
from IntBehavior.MoveArm import MoveArm
from IntBehavior.MoveBase import MoveBase
from IntBehavior.Explore import Explore 
from IntBehavior.Aruco import ArucoDetector 
# from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# from mybehaviors.svc_service_node import CheckPathService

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


class GoalIsSet(py_trees.decorators.Decorator):
    def __init__(self, child, name="GoalIsSet"):
        super().__init__(name=name, child=child)
        self.blackboard = py_trees.blackboard.Client(name="GoalCheck")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

    def update(self):
        goal = self.blackboard.goal
        if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
            return self.decorated.status  # Return child’s status safely
        else:
            self.logger.warning(f"[GoalIsSet] No valid goal found on blackboard: {goal}")
            return py_trees.common.Status.FAILURE

if __name__ == "__main__":

    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")
    # root = py_trees.composites.Sequence("RootSequence", memory=True)

    # Set up the blackboard
    blackboard = bb.Client(name="blackboard")
    #blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
    # blackboard.set("goals",  [[2, 0.7],[3,1]])
    blackboard.set("goal",[])# [3, -0.1, -0.1])

    # Create pick behaviors.
    # init_map = Explore("Scan")
    # scan = Explore("Scan")
    home = MoveToHome("Home")
    moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.02, z_lift=-0.03)

    moveBase = MoveBase("MoveBase")
    explore = Explore("Explore")
    aruco = ArucoDetector("ArucoDetector")
    # find_nbv = FindNBV("FindNBV") #  ← new node
    # plan = PlanPath("PlanPath", blackboard) # name changed to PlanPath from PlanPick
    # follow = FollowPath("FollowPath")

    # create a decorator to retry until success.
    # explore = py_trees.composites.Sequence("Explore", memory=True)
    # explore.add_children([])

    # repeat_explore = py_trees.decorators.Repeat(
    #         name="Loop",
    #         num_success=20,
    #         child=explore)

    # done_when_empty = py_trees.decorators.FailureIsSuccess(
    #         name="LoopDone",
    #         child=keep_running)

    root = py_trees.composites.Sequence("Root", memory=True)
    retry_home= RetryUntilSuccess(child=home)
    retry_moveArm= RetryUntilSuccess(child=moveArm)
    retry_moveBase= RetryUntilSuccess(child=moveBase)
    parallel_detect = py_trees.composites.Parallel(
                    name="Parallel Detect",
                    policy=py_trees.common.ParallelPolicy.SuccessOnOne(),  # or SuccessOnAll()
                    children=[explore]
                    )
    MoveBaseSeq = py_trees.composites.Sequence("MoveBaseSeq", memory=True)
   
    goal_check = GoalIsSet(child=moveBase, name="Goal Check")
    retry_moveBase = RetryUntilSuccess(child=goal_check)
    MoveBaseSeq.add_children
    root.add_children([retry_home, aruco, retry_moveBase, retry_moveArm])#[retry_home,parallel_detect]) #
    # root.add_children([explore,plan,follow])

    # Create and setup the behavior tree.
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)
    
    # Optionally, save the tree as an image.
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("intervention_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)   
    # Tick the tree until completion.
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
