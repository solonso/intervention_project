# #!/usr/bin/env python3

import rospy
import rospkg
import py_trees
import time
import numpy as np
import operator
import py_trees.blackboard as bb
from py_trees.behaviours import CheckBlackboardVariableValue
import numpy as np
import rospy
import rospkg
import py_trees
import time
import py_trees.blackboard as bb

from IntBehavior.MoveToHome import MoveToHome
from IntBehavior.MoveArm import MoveArm
from IntBehavior.MoveBase import MoveBase
from IntBehavior.Aruco import ArucoDetector 
from IntBehavior.MoveToBack import MoveToBack
from IntBehavior.Orient import Orient
from IntBehavior.DropArm import DropArm
from IntBehavior.MoveBack import MoveBack

from PathBehavior.path_Explore import Explore 
from PathBehavior.path_FindNBV import FindNBV 
from PathBehavior.path_FollowPath import FollowPath
from PathBehavior.path_PlanPath import PlanPath 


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


# Condition to check if ArUco marker was detected
class CheckArucoDetected(py_trees.behaviour.Behaviour):
    def __init__(self, name="CheckArucoDetected"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name="ArucoCheck")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)

    def update(self):
        try:
            aruco_goal = getattr(self.blackboard, "aruco_goal")
            if isinstance(aruco_goal, (list, tuple, np.ndarray)) and len(aruco_goal) == 3:
                # Valid ArUco detected
                rospy.loginfo(f"[CheckArucoDetected] ArUco found at: {aruco_goal}")
                return py_trees.common.Status.SUCCESS
            else:
                # No valid ArUco detected
                rospy.loginfo("[CheckArucoDetected] No ArUco detected, continuing exploration")
                return py_trees.common.Status.FAILURE
        except Exception as e:
            rospy.logwarn(f"[CheckArucoDetected] Error checking ArUco: {e}")
            return py_trees.common.Status.FAILURE


# Simple behavior to set ArUco goal as planning goal
class SetArucoAsGoal(py_trees.behaviour.Behaviour):
    def __init__(self, name="SetArucoAsGoal"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name="ArucoGoalBB")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)
        self.blackboard.register_key("goals", access=py_trees.common.Access.WRITE)

    def update(self):
        try:
            aruco_goal = getattr(self.blackboard, "aruco_goal")
            if aruco_goal and len(aruco_goal) >= 3:
                x, y, z = aruco_goal[0], aruco_goal[1], aruco_goal[2]
                # Set goal with offset for path planning (approach from slightly back)
                self.blackboard.goals = [[x, y-0.2, 0]]  # 0.2m back from ArUco
                rospy.loginfo(f"[SetArucoAsGoal] Set goals to: [{x}, {y-0.2}] for ArUco at [{x}, {y}, {z}]")
                return py_trees.common.Status.SUCCESS
            else:
                rospy.logwarn("[SetArucoAsGoal] No valid aruco_goal")
                return py_trees.common.Status.FAILURE
        except Exception as e:
            rospy.logwarn(f"[SetArucoAsGoal] Error: {e}")
            return py_trees.common.Status.FAILURE


# Behavior to set start_pos[0] as planning goal for returning home
class SetReturnHomeGoal(py_trees.behaviour.Behaviour):
    def __init__(self, name="SetReturnHomeGoal"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name="ReturnHomeBB")
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)
        self.blackboard.register_key("goals", access=py_trees.common.Access.WRITE)

    def update(self):
        rospy.loginfo(f" [SetReturnHomeGoal] Called - checking start_pos")
        try:
            start_pos_list = getattr(self.blackboard, "start_pos", [])
            rospy.loginfo(f" [SetReturnHomeGoal] Found start_pos_list: {start_pos_list}")
            rospy.loginfo(f" [SetReturnHomeGoal] start_pos_list type: {type(start_pos_list)}, length: {len(start_pos_list) if isinstance(start_pos_list, list) else 'N/A'}")
            
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                x, y, z = start_pos_list[0]  # Use initial start position
                # Set goal for path planning (z=0 for grid planning)
                self.blackboard.goals = [[x, y+0.3, 0]]
                rospy.loginfo(f" [SetReturnHomeGoal]  SUCCESS: Set return home goal to: [{x}, {y}, 0]")
                rospy.logwarn(f" [SetReturnHomeGoal]  DEBUG: Goal coordinates: x={x:.3f}, y={y:.3f}")
                return py_trees.common.Status.SUCCESS
            else:
                rospy.logwarn(f" [SetReturnHomeGoal]  FAILURE: No valid start_pos list or empty list: {start_pos_list}")
                return py_trees.common.Status.FAILURE
        except Exception as e:
            rospy.logwarn(f" [SetReturnHomeGoal]  ERROR: {e}")
            return py_trees.common.Status.FAILURE


if __name__ == "__main__":

    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node("behavior_trees")

    # Blackboard setup
    blackboard = bb.Client(name="blackboard")
    blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
    blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
    blackboard.register_key("goals", access=py_trees.common.Access.WRITE)
    blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
    blackboard.set("goal", [])
    blackboard.set("aruco_goal", [])
    blackboard.set("goals", [])
    blackboard.set("start_pos", [])  # Initialize as empty list

    ###################### SEPARATE INSTANCES FOR EACH BRANCH ######################
    # Exploration behaviors
    scan = Explore("Scan")
    find_nbv_explore = FindNBV("FindNBV_Explore")
    plan_explore = PlanPath("PlanPath_Explore", blackboard,goal_proximity=0.3,p=0.55)
    follow_explore = FollowPath("FollowPath_Explore")
    aruco_explore = ArucoDetector("ArucoDetector_Explore")
    
    # Intervention behaviors (separate instances)
    # plan_intervention = PlanPath("PlanPath_Intervention", blackboard,goal_proximity=0.6)
    plan_intervention_pick = PlanPath("PlanPath_Pick", blackboard,goal_proximity=0.7,p=0.8)
    plan_intervention_drop = PlanPath("PlanPath_Drop", blackboard,goal_proximity=0.7,p=0.7)
    move_back = MoveBack("MoveBack")
    follow_intervention_pick = FollowPath("FollowPath_Pick")
    follow_intervention_drop = FollowPath("FollowPath_Drop")
    aruco_intervention = ArucoDetector("ArucoDetector_Intervention")
    set_aruco_goal = SetArucoAsGoal("SetArucoAsGoal")
    set_return_home_goal = SetReturnHomeGoal("SetReturnHomeGoal")
    orient_init = Orient("Orient", tolerance=0.1, damping=0.07, goal_source="aruco_goal")  # -17° offset to position ArUco in workspace
    orient_aruco = Orient("OrientAruco", tolerance=0.05, damping=0.1, goal_source="aruco_goal", angle_offset=0.4)  # Fine orientation before picking
    orient_home = Orient("OrientHome", tolerance=0.1, damping=0.07, goal_source="start_pos", start_pos_index=0)
    # orient_aruco = Orient("Orient", tolerance=0.01, damping=0.07, goal_source="aruco_goal")
    # Example: Orient to initial start position: Orient("OrientHome", goal_source="start_pos", start_pos_index=0)
    # Example: Orient to latest start position: Orient("OrientLatest", goal_source="start_pos", start_pos_index=-1)
    # MoveBase behaviors
    # moveBase = MoveBase(name="MoveToArucoObject",damping=0.01,tolerance=0.28,weights=[10000,10,10000,10000,10000,10000],use_baseOr=False)
    moveBase = MoveBase(name="MoveToArucoObject",damping=0.1,tolerance=0.03,weights=[10,10,10000,10000,10000,10000],use_baseOr=True)
    
    
    moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.15, z_lift=-0.20, goal_key="aruco_goal")
    # dropArm = MoveArm("DropObject", suction_on=False, z_offset=-0.14, z_lift=0.20, goal_key="start_pos", start_pos_index=-1)
    dropArm = DropArm("DropObject", suction_on=False, drop_joints=[1.57, -0.75, -0.5, 1.57], home_joints=[1.57, -0.5, -0.5, 1.57])
    # moveToBack1 = MoveToBack("RetreatWithObject", pos=-0.3272562135696976)
    moveToBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])

    # Create retry decorators like in pick_place_tree.py
    retry_moveBase = RetryUntilSuccess(child=moveBase)
    retry_moveArm = RetryUntilSuccess(child=moveArm)
    retry_dropArm = RetryUntilSuccess(child=dropArm)

    ###################### EXPLORE SEQUENCE ######################
    home_explore = MoveToHome("MoveHomeExplore", home_joints=[1.57, 0.0, -1.57, 1.57])
    retry_home_explore = RetryUntilSuccess(home_explore, name="RetryHomeExplore")

    # Exploration: Scan in parallel with ArUco detection
    scan_n_detect = py_trees.composites.Parallel(
        name="Scan+Detect",
        policy=py_trees.common.ParallelPolicy.SuccessOnSelected(children=[scan])
    )
    scan_n_detect.add_children([scan, aruco_explore])

    # Check if ArUco was detected after scanning
    check_aruco = CheckArucoDetected("CheckArucoDetected")

    # NBV and planning for continued exploration
    nbv_and_plan = py_trees.composites.Sequence("NBV+Plan", memory=True)
    nbv_and_plan.add_children([find_nbv_explore, plan_explore])
    retry_nbv_and_plan = RetryUntilSuccess(nbv_and_plan, name="RetryUntilPlanSuccess")

    # Continue exploration sequence (when no ArUco detected)
    continue_explore = py_trees.composites.Sequence("ContinueExplore", memory=True)
    continue_explore.add_children([
        retry_nbv_and_plan,
        follow_explore
    ])

    ###################### INTERVENTION SEQUENCE ######################
    home_intervention = MoveToHome("MoveHomeIntervention", home_joints=[1.57, -0.5, -0.5, 1.57])
    retry_home_intervention = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention")
    retry_home_intervention_2 = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention_2")

    # retry_moveBack1 = RetryUntilSuccess(moveToBack1)
    retry_moveBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])

    # INTERVENTION: Fresh detection + goal setting + planning + following + manipulation
    intervention_sequence = py_trees.composites.Sequence("Intervention", memory=True)
    intervention_sequence.add_children([
        retry_home_intervention,
        # aruco_intervention,       # Fresh ArUco detection for intervention
        set_aruco_goal,          # Convert aruco_goal to goals format for planning
        plan_intervention_pick,       # Plan path to ArUco area using converted goals
        follow_intervention_pick,     # Follow path to ArUco area
        orient_init,                  # Orient to face ArUco with workspace offset  
        aruco_intervention,      # Fresh ArUco detection for precise picking
        retry_moveBase,          # Fine positioning to ArUco with retry
        orient_aruco,            # Fine orientation to face ArUco directly  
        retry_moveArm,           # Pick up object with retry
        move_back,                # Move back with object
        retry_moveBack1,         # Move back with object
        set_return_home_goal,    # Set start_pos[0] as goal for return home
        plan_intervention_drop,       # Plan path back to start position
        follow_intervention_drop,     # Follow path back to start position  
        orient_home,            # Orient to home
        retry_home_intervention_2, # Retry home intervention
        retry_dropArm           # Drop object at start position
        
    ])

    # Decision point: intervention if ArUco detected, otherwise continue exploration
    decision_selector = py_trees.composites.Selector("Decision", memory=False)
    
    # Option 1: ArUco detected -> do intervention (terminates the loop)
    aruco_detected_branch = py_trees.composites.Sequence("ArucoDetectedBranch", memory=True)
    aruco_detected_branch.add_children([
        check_aruco,           # SUCCESS if ArUco detected
        intervention_sequence  # Do intervention if ArUco detected
    ])
    
    # Option 2: No ArUco -> continue exploration
    decision_selector.add_children([
        aruco_detected_branch,  # Try this first
        continue_explore        # Fallback to continue exploration
    ])

    # Main exploration cycle: home -> scan -> decision
    explore_cycle = py_trees.composites.Sequence("ExploreCycle", memory=True)
    explore_cycle.add_children([
        retry_home_explore,
        scan_n_detect,
        decision_selector
    ])

    # Repeat exploration cycles until ArUco is found and intervention completes
    repeat_explore = py_trees.decorators.Repeat(
        name="RepeatExploreUntilIntervention",
        num_success=20,  # Max 20 exploration cycles
        child=explore_cycle
    )

    ###################### ROOT SELECTOR ######################
    # Root: run exploration cycles with conditional intervention
    root = py_trees.composites.Sequence("Root", memory=True)
    root.add_child(repeat_explore)

    ###################### BEHAVIOR TREE INIT ######################
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)

    # Save tree diagram
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("integration_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)

    ###################### TICK LOOP ######################
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            rospy.loginfo(f"[BB] goal: {blackboard.get('goal')}")
            rospy.loginfo(f"[BB] aruco_goal: {blackboard.get('aruco_goal')}")
            start_pos_list = blackboard.get('start_pos')
            rospy.loginfo(f"[BB] start_pos list: {len(start_pos_list) if isinstance(start_pos_list, list) else 'invalid'} positions")
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                rospy.loginfo(f"[BB] start_pos[0] (initial): {start_pos_list[0]}")
                if len(start_pos_list) > 1:
                    rospy.loginfo(f"[BB] start_pos[-1] (latest): {start_pos_list[-1]}")
            # rospy.loginfo(f"[BB] drop_goal: {blackboard.get('drop_goal')}")
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                rospy.loginfo("Behavior tree succeeded. Exiting.")
                break
            elif behavior_tree.root.status == py_trees.common.Status.FAILURE:
                rospy.logwarn("Behavior tree failed. Exiting.")
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass















#!/usr/bin/env python

# import numpy as np
# import rospy
# import rospkg
# import py_trees
# import time
# import py_trees.blackboard as bb

# from IntBehavior.MoveToHome import MoveToHome
# from IntBehavior.MoveArm import MoveArm
# from IntBehavior.MoveBase import MoveBase
# from PathBehavior.path_Explore import Explore 
# from IntBehavior.Aruco import ArucoDetector 
# from IntBehavior.MoveToBack import MoveToBack

# class RetryUntilSuccess(py_trees.decorators.Decorator):
#     def __init__(self, child, name="RetryUntilSuccess"):
#         super(RetryUntilSuccess, self).__init__(child=child, name=name)

#     def update(self):
#         child_status = self.decorated.status
#         if child_status == py_trees.common.Status.SUCCESS:
#             return py_trees.common.Status.SUCCESS
#         elif child_status == py_trees.common.Status.FAILURE:
#             self.decorated.stop(py_trees.common.Status.INVALID)
#             return py_trees.common.Status.RUNNING
#         else:
#             return py_trees.common.Status.RUNNING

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
#             return self.decorated.status
#         else:
#             self.logger.warning(f"[GoalIsSet] No valid goal found on blackboard: {goal}")
#             return py_trees.common.Status.FAILURE

# class SaveStartPosition(py_trees.behaviour.Behaviour):
#     def __init__(self, name="SaveStartPos"):
#         super().__init__(name)
#         self.blackboard = py_trees.blackboard.Client(name="StartPosSaver")
#         self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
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

#     blackboard = bb.Client(name="blackboard")
#     blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
#     blackboard.register_key("drop_goal", access=py_trees.common.Access.WRITE)
#     blackboard.set("goal", [])
#     blackboard.set("aruco_goal", [])
#     blackboard.set("start_pos", [])
#     blackboard.set("drop_goal", [])

#     home = MoveToHome("MoveArmToHomeStart", goals=[np.array([0.22, 0.0, -0.282578729362354])])
#     home_arm = MoveToHome("MoveArmToHomeEnd", [np.array([0.2267455111029498, 0.015836483246103858, -0.2822840067648479])])

#     aruco = ArucoDetector("DetectObjectWithAruco")
#     moveBase1 = MoveBase(name="MoveToArucoObject",damping=0.04,tolerance=0.05,weights=[100,100,10000,10000,10000,10000],use_baseOr=True)
#     moveBase2 = MoveBase(name="MoveToDropLocation",damping=0.07,tolerance=0.2,weights=[100, 100, 1000, 1000, 1000, 1000],use_baseOr=False)

#     moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.1374864875238509, z_lift=-0.20, goal_key="aruco_goal")
#     dropArm = MoveArm("DropObject", suction_on=False, z_offset=0.13, z_lift=-0.20, goal_key="drop_goal")

#     moveToBack1 = MoveToBack("RetreatWithObject", pos=-0.3272562135696976)

#     retry_home = RetryUntilSuccess(child=home)
#     retry_home_arm = RetryUntilSuccess(child=home_arm)
#     retry_moveBase_1 = RetryUntilSuccess(child=moveBase1)
#     retry_moveBase_2 = RetryUntilSuccess(child=moveBase2)
#     retry_moveArm = RetryUntilSuccess(child=moveArm)
#     retry_dropArm = RetryUntilSuccess(WaitForDropGoal(dropArm))
#     retry_moveBack1 = RetryUntilSuccess(child=moveToBack1)

#     root = py_trees.composites.Sequence("Root", memory=True)
#     root.add_children([
#         retry_home,
#         aruco,
#         retry_moveBase_1,
#         retry_moveArm,
#         retry_moveBack1,
#         retry_moveBase_2,
#         retry_dropArm,
#         retry_home_arm
#     ])

#     behavior_tree = py_trees.trees.BehaviourTree(root=root)
#     behavior_tree.setup(timeout=15)

#     rospack = rospkg.RosPack()
#     filepath = rospack.get_path("intervention_project")
#     py_trees.display.render_dot_tree(root=root, target_directory=filepath)

#     try:
#         while not rospy.is_shutdown():
#             behavior_tree.tick()
#             rospy.loginfo(f"[BB] goal: {blackboard.get('goal')}")
#             rospy.loginfo(f"[BB] aruco_goal: {blackboard.get('aruco_goal')}")
#             rospy.loginfo(f"[BB] start_pos: {blackboard.get('start_pos')}")
#             rospy.loginfo(f"[BB] drop_goal: {blackboard.get('drop_goal')}")

#             if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
#                 break
#             time.sleep(0.5)
#     except KeyboardInterrupt:
#         pass

