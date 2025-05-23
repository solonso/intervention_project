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
from IntBehavior.MoveToBack import MoveToBack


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

class SaveStartPosition(py_trees.behaviour.Behaviour):
    def __init__(self, name="SaveStartPos"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name="StartPosSaver")
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)

        # FIX: Use persistent listener
        import tf
        self.tf_listener = tf.TransformListener()

    def update(self):
        try:
            self.tf_listener.waitForTransform("world_ned", "ee_link", rospy.Time(0), rospy.Duration(2))
            (trans, _) = self.tf_listener.lookupTransform("world_ned", "ee_link", rospy.Time(0))
            self.blackboard.start_pos = list(trans)
            rospy.loginfo(f"[SaveStartPos] start_pos set to: {trans}")
            return py_trees.common.Status.SUCCESS
        except Exception as e:
            rospy.logwarn(f"[SaveStartPos] TF error: {e}")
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
    ##############
    blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
    blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
    blackboard.set("aruco_goal", [])
    blackboard.set("start_pos", [])


    # Create pick behaviors.
    home1 = MoveToHome("Home_1", goals=[np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011])])
    home2 = MoveToHome("Home_2", goals=[np.array([0.32753366909241804, -0.01998083018706276, -0.278862933533994])]) # moving to back
    # home2 = MoveToHome("Home_2", goals=[np.array([-0.13014906560736397, -0.2102965139980466, -0.2789705234523727])]) #moving to a pos
    home3 = MoveToHome("Home_3", goals=[np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011])])


    moveBase = MoveBase("MoveBase")
    explore = Explore("Explore")
    aruco = ArucoDetector("ArucoDetector")

    root = py_trees.composites.Sequence("Root", memory=True)
    # retry_home= RetryUntilSuccess(child=home)
    retry_home1= RetryUntilSuccess(child=home1)
    retry_home2= RetryUntilSuccess(child=home2)
    retry_home3= RetryUntilSuccess(child=home3)

    # moveToBack1 = MoveToBack("MoveToBack1", pos=-(0.2267636983169091*5))
    moveToBack1 = MoveToBack("MoveToBack1")
    moveToBack2 = MoveToBack("MoveToBack2")
    retry_moveBack1 = RetryUntilSuccess(child=moveToBack1)
    retry_moveBack2 = RetryUntilSuccess(child=moveToBack2)

    # moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.14, z_lift=-0.14, goal=np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011]))
    moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.14, z_lift=-0.14, goal=np.array([1.1260368411177777, -0.0010414116584160828, -0.2739742743035308]))
    dropArm = MoveArm("DropArm", suction_on=False, z_offset=0.14, z_lift=-0.14, goal=np.array([0.32753366909241804, -0.01998083018706276, -0.278862933533994])) # drop at back
    # dropArm = MoveArm("DropArm", suction_on=False, z_offset=0.14, z_lift=-0.14, goal=np.array([-0.13014906560736397, -0.2102965139980466, -0.2789705234523727])) # drop at pos
    

    retry_moveArm= RetryUntilSuccess(child=moveArm)
    retry_dropArm= RetryUntilSuccess(child=dropArm)

    
    #################=============================== Movement behavior =========================
    moveBase1 = MoveBase("MoveBase1", goal = np.array([1.1260368411177777, -0.0010414116584160828, -0.2739742743035308]))
    # moveBase2 = MoveBase("MoveBase2", goal = np.array([0.2267636983169091*5, -0.003391963579206585, -0.2791825008726011]))

    retry_moveBase_1 = RetryUntilSuccess(child=moveBase1, name="RetryMoveBase1")
    # retry_moveBase_2 = RetryUntilSuccess(child=moveBase2, name="RetryMoveBase2")
    ###############=============================== Movement behavior =========================



    parallel_detect = py_trees.composites.Parallel(
                    name="Parallel Detect",
                    policy=py_trees.common.ParallelPolicy.SuccessOnOne(),  # or SuccessOnAll()
                    children=[explore]
                    )
    MoveBaseSeq = py_trees.composites.Sequence("MoveBaseSeq", memory=True)
   
    goal_check = GoalIsSet(child=moveBase, name="Goal Check")
    retry_moveBase = RetryUntilSuccess(child=goal_check)
    MoveBaseSeq.add_children

    root.add_children([
        retry_home1,
        retry_moveBase_1,
        retry_moveArm,
        # retry_home2,
        # retry_dropArm,
        # retry_home3,
    ])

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
