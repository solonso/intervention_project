#!/usr/bin/env python

import numpy as np
import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb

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
            self.decorated.stop(py_trees.common.Status.INVALID)
            return py_trees.common.Status.RUNNING
        else:
            return py_trees.common.Status.RUNNING

class WaitForDropGoal(py_trees.decorators.Decorator):
    def __init__(self, child, name="WaitForDropGoal"):
        super().__init__(name=name, child=child)
        self.blackboard = py_trees.blackboard.Client(name="DropGoalChecker")
        self.blackboard.register_key(key="drop_goal", access=py_trees.common.Access.READ)

    def update(self):
        goal = self.blackboard.drop_goal
        if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
            return self.decorated.status
        else:
            self.logger.warning(f"[WaitForDropGoal] drop_goal not ready: {goal}")
            return py_trees.common.Status.FAILURE

class GoalIsSet(py_trees.decorators.Decorator):
    def __init__(self, child, name="GoalIsSet"):
        super().__init__(name=name, child=child)
        self.blackboard = py_trees.blackboard.Client(name="GoalCheck")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

    def update(self):
        goal = self.blackboard.goal
        if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
            return self.decorated.status
        else:
            self.logger.warning(f"[GoalIsSet] No valid goal found on blackboard: {goal}")
            return py_trees.common.Status.FAILURE

class SaveStartPosition(py_trees.behaviour.Behaviour):
    def __init__(self, name="SaveStartPos"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name="StartPosSaver")
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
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

    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
    blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
    blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
    blackboard.register_key("drop_goal", access=py_trees.common.Access.WRITE)
    blackboard.set("goal", [])
    blackboard.set("aruco_goal", [])
    blackboard.set("start_pos", [])
    blackboard.set("drop_goal", [])

    home = MoveToHome("MoveArmToHomeStart", goals=[np.array([0.3272562135696976, -0.002613269784558674, -0.282578729362354])])
    home_arm = MoveToHome("MoveArmToHomeEnd", [np.array([0.2267455111029498, 0.015836483246103858, -0.2822840067648479])])

    aruco = ArucoDetector("DetectObjectWithAruco")
    moveBase1 = MoveBase("MoveToFirstDesired", val=np.array([1.02372173040176, 0.00015424467564491978, -0.282578729362354]))
    moveBase3 = MoveBase("MoveToSecondDesired", val=np.array([0.52372173040176, 0.25424467564491978, -0.282578729362354]))
    moveBase2 = MoveBase("MoveToDropLocation")

    moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.1374864875238509, z_lift=-0.20, goal_key="aruco_goal")
    dropArm = MoveArm("DropObject", suction_on=False, z_offset=0.13, z_lift=-0.20, goal_key="drop_goal")

    moveToBack1 = MoveToBack("RetreatWithObject", pos=-0.3272562135696976)

    retry_home = RetryUntilSuccess(child=home)
    retry_home_arm = RetryUntilSuccess(child=home_arm)
    retry_moveBase_1 = RetryUntilSuccess(child=moveBase1)
    retry_moveBase_3 = RetryUntilSuccess(child=moveBase3)
    retry_moveBase_2 = RetryUntilSuccess(child=moveBase2)
    retry_moveArm = RetryUntilSuccess(child=moveArm)
    retry_dropArm = RetryUntilSuccess(WaitForDropGoal(dropArm))
    retry_moveBack1 = RetryUntilSuccess(child=moveToBack1)

    root = py_trees.composites.Sequence("Root", memory=True)
    root.add_children([
        retry_home,
        # aruco,
        retry_moveBase_1,
        # retry_moveBase_3,
        # retry_moveArm,
        # retry_moveBack1,
        # retry_moveBase_2,
        # retry_dropArm,
        # retry_home_arm
    ])

    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)

    rospack = rospkg.RosPack()
    filepath = rospack.get_path("intervention_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)

    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            rospy.loginfo(f"[BB] goal: {blackboard.get('goal')}")
            rospy.loginfo(f"[BB] aruco_goal: {blackboard.get('aruco_goal')}")
            rospy.loginfo(f"[BB] start_pos: {blackboard.get('start_pos')}")
            rospy.loginfo(f"[BB] drop_goal: {blackboard.get('drop_goal')}")

            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass



# #!/usr/bin/env python

# import numpy as np
# import rospy
# import rospkg
# import py_trees
# import time
# import py_trees.blackboard as bb
# # from PlanBehavior.Explore import Explore
# # from PlanBehavior.FindNBV import FindNBV
# # from PlanBehavior.PlanPath import PlanPath
# # from PlanBehavior.FollowPath import FollowPath

# from IntBehavior.MoveToHome import MoveToHome
# from IntBehavior.MoveArm import MoveArm
# from IntBehavior.MoveBase import MoveBase
# from IntBehavior.Explore import Explore 
# from IntBehavior.Aruco import ArucoDetector 
# from IntBehavior.MoveToBack import MoveToBack

# # from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# # from mybehaviors.svc_service_node import CheckPathService

# class RetryUntilSuccess(py_trees.decorators.Decorator):
#     def __init__(self, child, name="RetryUntilSuccess"):
#         super(RetryUntilSuccess, self).__init__(child=child, name=name)

#     def update(self):
#         child_status = self.decorated.status

#         if child_status == py_trees.common.Status.SUCCESS:
#             return py_trees.common.Status.SUCCESS
#         elif child_status == py_trees.common.Status.FAILURE:
#             # If failure, reset the child and retry
#             self.decorated.stop(py_trees.common.Status.INVALID)
#             return py_trees.common.Status.RUNNING
#         else:
#             # If running, continue running without stopping/resetting
#             return py_trees.common.Status.RUNNING

# # dropArm gate keeper
# class WaitForDropGoal(py_trees.decorators.Decorator):
#     def __init__(self, child, name="WaitForDropGoal"):
#         super().__init__(name=name, child=child)
#         self.blackboard = py_trees.blackboard.Client(name="DropGoalChecker")
#         self.blackboard.register_key(key="drop_goal", access=py_trees.common.Access.READ)

#     def update(self):
#         goal = self.blackboard.drop_goal
#         if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
#             return self.decorated.status
#         else:
#             self.logger.warning(f"[WaitForDropGoal] drop_goal not ready: {goal}")
#             return py_trees.common.Status.FAILURE

# class GoalIsSet(py_trees.decorators.Decorator):
#     def __init__(self, child, name="GoalIsSet"):
#         super().__init__(name=name, child=child)
#         self.blackboard = py_trees.blackboard.Client(name="GoalCheck")
#         self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

#     def update(self):
#         goal = self.blackboard.goal
#         if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
#             return self.decorated.status  # Return child’s status safely
#         else:
#             self.logger.warning(f"[GoalIsSet] No valid goal found on blackboard: {goal}")
#             return py_trees.common.Status.FAILURE

# # class SaveStartPosition(py_trees.behaviour.Behaviour):
# #     def __init__(self, name="SaveStartPosition"):
# #         super().__init__(name)
# #         self.blackboard = py_trees.blackboard.Client(name="Saver")
# #         self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)

# #     def update(self):
# #         from tf import TransformListener
# #         listener = TransformListener()
# #         try:
# #             listener.waitForTransform("world_ned", "ee_link", rospy.Time(0), rospy.Duration(2))
# #             (trans, _) = listener.lookupTransform("world_ned", "ee_link", rospy.Time(0))
# #             self.blackboard.start_pos = list(trans)
# #             rospy.loginfo(f"[SaveStartPosition] Saved: {trans}")
# #             return py_trees.common.Status.SUCCESS
# #         except Exception as e:
# #             rospy.logwarn(f"[SaveStartPosition] TF error: {e}")
# #             return py_trees.common.Status.FAILURE

# class SaveStartPosition(py_trees.behaviour.Behaviour):
#     def __init__(self, name="SaveStartPos"):
#         super().__init__(name)
#         self.blackboard = py_trees.blackboard.Client(name="StartPosSaver")
#         self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
        


#         # FIX: Use persistent listener
#         import tf
#         self.tf_listener = tf.TransformListener()

#     def update(self):
#         try:
#             self.tf_listener.waitForTransform("world_ned", "ee_link", rospy.Time(0), rospy.Duration(2))
#             (trans, _) = self.tf_listener.lookupTransform("world_ned", "ee_link", rospy.Time(0))
#             self.blackboard.start_pos = list(trans)
#             rospy.loginfo(f"[SaveStartPos] start_pos set to: {trans}")
#             return py_trees.common.Status.SUCCESS
#         except Exception as e:
#             rospy.logwarn(f"[SaveStartPos] TF error: {e}")
#             return py_trees.common.Status.FAILURE


# if __name__ == "__main__":

#     py_trees.logging.level = py_trees.logging.Level.DEBUG
#     rospy.init_node("behavior_trees")
#     # root = py_trees.composites.Sequence("RootSequence", memory=True)

#     # Set up the blackboard
#     blackboard = bb.Client(name="blackboard")
#     #blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
#     # blackboard.set("goals",  [[2, 0.7],[3,1]])
#     blackboard.set("goal",[]) # [0.3, 0.5, -0.2])# [3, -0.1, -0.1])
#     ##############
#     blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("drop_goal", access=py_trees.common.Access.WRITE)
#     blackboard.set("aruco_goal", [])
#     blackboard.set("start_pos", [])
#     blackboard.set("drop_goal", [])

#     print("[Debug] goal:", blackboard.get("goal"))
#     print("[Debug] aruco_goal:", blackboard.get("aruco_goal"))
#     print("[Debug] start_pos:", blackboard.get("start_pos"))
#     print("[Debug] drop_goal:", blackboard.get("drop_goal"))



#     # Create pick behaviors.
#     # init_map = Explore("Scan")
#     # scan = Explore("Scan")
#     home = MoveToHome("Home", goals = [np.array([0.3272562135696976, -0.002613269784558674, -0.282578729362354])])
#     home_arm = MoveToHome("HomeArm", [np.array([0.2267455111029498, 0.015836483246103858, -0.2822840067648479])])
#     # moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.02, z_lift=-0.05)

#     moveBase = MoveBase("MoveBase")
#     explore = Explore("Explore")
#     aruco = ArucoDetector("ArucoDetector")
#     # find_nbv = FindNBV("FindNBV") #  ← new node
#     # plan = PlanPath("PlanPath", blackboard) # name changed to PlanPath from PlanPick
#     # follow = FollowPath("FollowPath")

#     # create a decorator to retry until success.
#     # explore = py_trees.composites.Sequence("Explore", memory=True)
#     # explore.add_children([])

#     # repeat_explore = py_trees.decorators.Repeat(
#     #         name="Loop",
#     #         num_success=20,
#     #         child=explore)

#     # done_when_empty = py_trees.decorators.FailureIsSuccess(
#     #         name="LoopDone",
#     #         child=keep_running)

#     root = py_trees.composites.Sequence("Root", memory=True)
#     retry_home= RetryUntilSuccess(child=home)
#     retry_home_arm= RetryUntilSuccess(child=home_arm)

#     moveToBack1 = MoveToBack("MoveToBack1", pos=-0.3272562135696976)
#     moveToBack2 = MoveToBack("MoveToBack2", pos=[0.3272562135696976+0.3272562135696976, -0.002613269784558674, -0.282578729362354])
#     # moveToBack2 = MoveToBack("MoveToBack2", pos=0.3272562135696976+0.3272562135696976+0.3272562135696976)
#     retry_moveBack1 = RetryUntilSuccess(child=moveToBack1)
#     retry_moveBack2 = RetryUntilSuccess(child=moveToBack2)

    


#     # save_start = SaveStartPosition("SaveStartPos")
#     # retry_save_start = RetryUntilSuccess(child=save_start)

#     # moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.02, z_lift=-0.20) # -0.1674864875238509
#     moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.1374864875238509, z_lift=-0.20, goal_key="aruco_goal")
#     # dropArm = MoveArm("DropArm", suction_on=False, z_offset=0.02, z_lift=-0.05)
#     dropArm = MoveArm("DropArm", suction_on=False, z_offset=0.13, z_lift=-0.20, goal_key="drop_goal")

    

#     retry_moveArm= RetryUntilSuccess(child=moveArm)
#     retry_dropArm = RetryUntilSuccess(WaitForDropGoal(dropArm))
#     # retry_moveBase= RetryUntilSuccess(child=moveBase)

#     # retry_moveBase_1 = RetryUntilSuccess(child=moveBase, name="RetryMoveBase1")
#     # retry_moveBase_2 = RetryUntilSuccess(child=moveBase, name="RetryMoveBase2")

#     moveBase1 = MoveBase("MoveBase1")
#     moveBase2 = MoveBase("MoveBase2")


#     retry_moveBase_1 = RetryUntilSuccess(child=moveBase1, name="RetryMoveBase1")
#     retry_moveBase_2 = RetryUntilSuccess(child=moveBase2, name="RetryMoveBase2")



#     parallel_detect = py_trees.composites.Parallel(
#                     name="Parallel Detect",
#                     policy=py_trees.common.ParallelPolicy.SuccessOnOne(),  # or SuccessOnAll()
#                     children=[explore]
#                     )
#     MoveBaseSeq = py_trees.composites.Sequence("MoveBaseSeq", memory=True)
   
#     goal_check = GoalIsSet(child=moveBase, name="Goal Check")
#     retry_moveBase = RetryUntilSuccess(child=goal_check)
#     MoveBaseSeq.add_children
#     # root.add_children([retry_home, aruco, retry_moveBase, retry_moveArm])#[retry_home,parallel_detect]) #

#     # root.add_children([
#     #     retry_home,
#     #     # retry_save_start,
#     #     aruco,
#     #     retry_moveBase_1,
#     #     retry_moveArm,
#     #     retry_moveBase_2  # safe now
#     # ])

#     root.add_children([
#         retry_home,
#         # retry_save_start,
        
#         aruco,
#         retry_moveBase_1,
#         retry_moveArm,

#         # # retry_moveBack,

#         retry_moveBack1,
#         retry_moveBase_2,
#         # retry_moveBack2,
#         retry_dropArm,
#         retry_home_arm
#     ])


#     # root.add_children([explore,plan,follow])

#     # Create and setup the behavior tree.
#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)
    
#     # Optionally, save the tree as an image.
#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("intervention_project")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)   
#     # Tick the tree until completion.
#     try:
#         while not rospy.is_shutdown():
#             behavior_tree.tick()

#             goal = getattr(blackboard, "goal", None)
#             aruco_goal = getattr(blackboard, "aruco_goal", None)
#             start_pos = getattr(blackboard, "start_pos", None)
#             drop_goal = getattr(blackboard, "drop_goal", None)

#             rospy.loginfo(f"[BB] goal: {goal}")
#             rospy.loginfo(f"[BB] aruco_goal: {aruco_goal}")
#             rospy.loginfo(f"[BB] start_pos: {start_pos}")
#             rospy.loginfo(f"[BB] drop_goal: {drop_goal}")

#             if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
#                 break
#             time.sleep(0.5)
#     except KeyboardInterrupt:
#         pass



# #!/usr/bin/env python

# import numpy as np
# import rospy
# import rospkg
# import py_trees
# import time
# import py_trees.blackboard as bb
# # from PlanBehav
# ior.Explore import Explore
# # from PlanBehavior.FindNBV import FindNBV
# # from PlanBehavior.PlanPath import PlanPath
# # from PlanBehavior.FollowPath import FollowPath

# from IntBehavior.MoveToHome import MoveToHome
# from IntBehavior.MoveArm import MoveArm
# from IntBehavior.MoveBase import MoveBase
# from IntBehavior.Explore import Explore 
# from IntBehavior.Aruco import ArucoDetector 
# # from pick_up_objects_task.srv import CheckPath, CheckPathResponse
# # from mybehaviors.svc_service_node import CheckPathService

# class RetryUntilSuccess(py_trees.decorators.Decorator):
#     def __init__(self, child, name="RetryUntilSuccess"):
#         super(RetryUntilSuccess, self).__init__(child=child, name=name)

#     def update(self):
#         child_status = self.decorated.status

#         if child_status == py_trees.common.Status.SUCCESS:
#             return py_trees.common.Status.SUCCESS
#         elif child_status == py_trees.common.Status.FAILURE:
#             # If failure, reset the child and retry
#             self.decorated.stop(py_trees.common.Status.INVALID)
#             return py_trees.common.Status.RUNNING
#         else:
#             # If running, continue running without stopping/resetting
#             return py_trees.common.Status.RUNNING


# class GoalIsSet(py_trees.decorators.Decorator):
#     def __init__(self, child, name="GoalIsSet"):
#         super().__init__(name=name, child=child)
#         self.blackboard = py_trees.blackboard.Client(name="GoalCheck")
#         self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

#     def update(self):
#         goal = self.blackboard.goal
#         if isinstance(goal, (list, np.ndarray)) and len(goal) == 3:
#             return self.decorated.status  # Return child’s status safely
#         else:
#             self.logger.warning(f"[GoalIsSet] No valid goal found on blackboard: {goal}")
#             return py_trees.common.Status.FAILURE

# if __name__ == "__main__":

#     py_trees.logging.level = py_trees.logging.Level.DEBUG
#     rospy.init_node("behavior_trees")
#     # root = py_trees.composites.Sequence("RootSequence", memory=True)

#     # Set up the blackboard
#     blackboard = bb.Client(name="blackboard")
#     #blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
#     # blackboard.set("goals",  [[2, 0.7],[3,1]])
#     blackboard.set("goal",[])# [3, -0.1, -0.1])

#     # Create pick behaviors.
#     # init_map = Explore("Scan")
#     # scan = Explore("Scan")
#     home = MoveToHome("Home")
#     moveArm = MoveArm("MoveArm", suction_on=True, z_offset=0.02, z_lift=-0.03)

#     moveBase = MoveBase("MoveBase")
#     explore = Explore("Explore")
#     aruco = ArucoDetector("ArucoDetector")
#     # find_nbv = FindNBV("FindNBV") #  ← new node
#     # plan = PlanPath("PlanPath", blackboard) # name changed to PlanPath from PlanPick
#     # follow = FollowPath("FollowPath")

#     # create a decorator to retry until success.
#     # explore = py_trees.composites.Sequence("Explore", memory=True)
#     # explore.add_children([])

#     # repeat_explore = py_trees.decorators.Repeat(
#     #         name="Loop",
#     #         num_success=20,
#     #         child=explore)

#     # done_when_empty = py_trees.decorators.FailureIsSuccess(
#     #         name="LoopDone",
#     #         child=keep_running)

#     root = py_trees.composites.Sequence("Root", memory=True)
#     retry_home= RetryUntilSuccess(child=home)
#     retry_moveArm= RetryUntilSuccess(child=moveArm)
#     retry_moveBase= RetryUntilSuccess(child=moveBase)
#     parallel_detect = py_trees.composites.Parallel(
#                     name="Parallel Detect",
#                     policy=py_trees.common.ParallelPolicy.SuccessOnOne(),  # or SuccessOnAll()
#                     children=[explore]
#                     )
#     MoveBaseSeq = py_trees.composites.Sequence("MoveBaseSeq", memory=True)
   
#     goal_check = GoalIsSet(child=moveBase, name="Goal Check")
#     retry_moveBase = RetryUntilSuccess(child=goal_check)
#     MoveBaseSeq.add_children
#     root.add_children([retry_home, aruco, retry_moveBase, retry_moveArm])#[retry_home,parallel_detect]) #
#     # root.add_children([explore,plan,follow])

#     # Create and setup the behavior tree.
#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)
    
#     # Optionally, save the tree as an image.
#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("intervention_project")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)   
#     # Tick the tree until completion.
#     try:
#         while not rospy.is_shutdown():
#             behavior_tree.tick()
#             if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
#                 break
#             time.sleep(0.5)
#     except KeyboardInterrupt:
#         pass
