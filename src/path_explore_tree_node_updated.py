#!/usr/bin/env python3
"""
Updated Behavior Tree with Hybrid FSM Approach

This version integrates:
- BT for high-level coordination (exploration/intervention decisions, parallel behaviors, retries)
- FSM for individual behavior internals (MoveBaseFSM, MoveArmFSM, OrientDirect)

Key improvements:
- MoveBaseFSM: Base positioning with proper offset (stops before goal for arm reach)
- MoveArmFSM: Arm manipulation with internal state machine (approach->descend->grasp->lift)  
- OrientDirect: Direct base rotation without TaskPriority
- Clean separation: Base uses direct control, Arm uses TaskPriority
"""

import rospy
import rospkg
import py_trees
import time
import numpy as np
import operator
import py_trees.blackboard as bb
from py_trees.behaviours import CheckBlackboardVariableValue

# NEW FSM BEHAVIORS - Modern approach with internal state machines
from src.IntBehavior.MoveBaseFSM import MoveBaseFSM
from src.IntBehavior.MoveArmFSM import MoveArmFSM  
from src.IntBehavior.OrientDirect import OrientDirect
from src.IntBehavior.MoveBaseBackFSM import MoveBaseBackFSM
from src.IntBehavior.MoveBack import MoveBack

# LEGACY BEHAVIORS - Still used where appropriate
from src.IntBehavior.MoveToHome import MoveToHome
from src.IntBehavior.MoveArm import MoveArm  
from src.IntBehavior.Aruco import ArucoDetector 
from src.IntBehavior.MoveToBack import MoveToBack
from src.IntBehavior.DropArm import DropArm

# PATH BEHAVIORS - These work well as-is
from src.PathBehavior.path_Explore import Explore 
from src.PathBehavior.path_FindNBV import FindNBV 
from src.PathBehavior.path_FollowPath import FollowPath
from src.PathBehavior.path_PlanPath import PlanPath 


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
                self.blackboard.goals = [[x, y - 0.2, 0]]  # 0.2m back from ArUco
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
            
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                x, y, z = start_pos_list[0]  # Use initial start position
                # Set goal for path planning (z=0 for grid planning)
                self.blackboard.goals = [[x, y, 0]]
                rospy.loginfo(f" [SetReturnHomeGoal]  SUCCESS: Set return home goal to: [{x}, {y}, 0]")
                return py_trees.common.Status.SUCCESS
            else:
                rospy.logwarn(f" [SetReturnHomeGoal]  FAILURE: No valid start_pos list: {start_pos_list}")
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

    ###################### EXPLORATION BEHAVIORS (SEPARATE INSTANCES) ######################
    scan = Explore("Scan")
    find_nbv_explore = FindNBV("FindNBV_Explore")
    plan_explore = PlanPath("PlanPath_Explore", blackboard, goal_proximity=0.3, p=0.55)
    follow_explore = FollowPath("FollowPath_Explore")
    aruco_explore = ArucoDetector("ArucoDetector_Explore")
    
    ###################### INTERVENTION BEHAVIORS (FSM VERSIONS) ######################
    # Path planning behaviors  
    plan_intervention_pick = PlanPath("PlanPath_Pick", blackboard, goal_proximity=0.6, p=0.8)
    plan_intervention_drop = PlanPath("PlanPath_Drop", blackboard, goal_proximity=0.7, p=0.7)
    follow_intervention_pick = FollowPath("FollowPath_Pick")
    follow_intervention_drop = FollowPath("FollowPath_Drop")
    
    # ArUco detection for intervention
    aruco_intervention = ArucoDetector("ArucoDetector_Intervention")
    set_aruco_goal = SetArucoAsGoal("SetArucoAsGoal")
    set_return_home_goal = SetReturnHomeGoal("SetReturnHomeGoal")
    
    # ORIENTATION BEHAVIORS - Direct control (no TaskPriority)
    orient_init = OrientDirect("OrientInit", 
                              tolerance=0.1, 
                              angular_speed=0.8, 
                              goal_source="aruco_goal")  # Initial orientation to ArUco
    
    orient_aruco = OrientDirect("OrientAruco", 
                               tolerance=0.05, 
                               angular_speed=0.8, 
                               goal_source="aruco_goal")  # 
    
    orient_home = OrientDirect("OrientHome", 
                              tolerance=0.1, 
                              angular_speed=0.8, 
                              goal_source="start_pos", 
                              start_pos_index=0)  # Orient to home position
    
    # BASE MOVEMENT - FSM with offset positioning (no TaskPriority for base)
    moveBase = MoveBaseFSM(name="MoveToArucoObject", 
                          tolerance=0.1,           # Final positioning accuracy
                          base_offset=0.2,          # Stop 0.4m before goal for arm reach
                          coarse_tolerance=0.3,     # Switch to fine mode at 0.3m
                          max_linear_speed=0.4,     # Conservative speed
                          max_angular_speed=0.7)
    
    # NEW BEHAVIOR - Move base back by 0.3 meters after picking
    moveBaseBack = MoveBaseBackFSM(name="MoveBaseBack", 
                                  tolerance=0.1, 
                                  retreat_distance=0.3, 
                                  max_linear_speed=0.4, 
                                  max_angular_speed=0.7)
    
    moveBack = MoveBack(name="MoveBack")
    
    # ARM MOVEMENT - FSM with TaskPriority for complex manipulation
    # moveArm = MoveArmFSM("PickObject", 
    #                     suction_on=True, 
    #                     z_offset=0.15,           # Approach 15cm above
    #                     z_lift=-0.20,            # Lift 20cm up  
    #                     goal_key="aruco_goal")   # Use ArUco position

    moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.16, z_lift=-0.20, goal_key="aruco_goal")
    
    # LEGACY BEHAVIORS - Keep these for now (could be converted to FSM later)
    home_explore = MoveToHome("MoveHomeExplore", home_joints=[1.4, 0.0, -0.5, 1.57])
    home_intervention = MoveToHome("MoveHomeIntervention", home_joints=[1.4, 0.0, -0.5, 1.57])
    
    dropArm = DropArm("DropObject", 
                     suction_on=False, 
                     drop_joints=[1.57, -0.75, -0.5, 1.57], 
                     home_joints=[1.57, -0.5, -0.5, 1.57])
    
    moveToBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])

    ###################### RETRY DECORATORS ######################
    retry_moveBase = RetryUntilSuccess(child=moveBase, name="RetryMoveBase")
    retry_moveArm = RetryUntilSuccess(child=moveArm, name="RetryMoveArm")
    retry_moveBaseBack = RetryUntilSuccess(child=moveBaseBack, name="RetryMoveBaseBack")
    retry_dropArm = RetryUntilSuccess(child=dropArm, name="RetryDropArm")
    retry_home_explore = RetryUntilSuccess(home_explore, name="RetryHomeExplore")
    retry_home_intervention = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention")
    retry_home_intervention_2 = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention_2")
    retry_moveBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])
    retry_moveBack = RetryUntilSuccess(child=moveBack, name="RetryMoveBack")

    ###################### EXPLORATION SEQUENCE ######################
    # Scan in parallel with ArUco detection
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
    # INTERVENTION: Complete pick and place sequence using FSM behaviors
    intervention_sequence = py_trees.composites.Sequence("Intervention", memory=True)
    intervention_sequence.add_children([
        # 1. SETUP PHASE
        retry_home_intervention,        # Move arm to home position
        set_aruco_goal,                # Convert aruco_goal to goals format for planning
        
        # 2. APPROACH PHASE  
        plan_intervention_pick,         # Plan path to ArUco area
        follow_intervention_pick,       # Follow path to ArUco area
        orient_init,                   # Orient robot toward ArUco (coarse)
        aruco_intervention,            # Fresh ArUco detection for precise manipulation
        
        # 3. MANIPULATION PHASE (FSM behaviors shine here)
        retry_moveBase,                # MoveBaseFSM: Position base with offset (0.4m from goal)
        # orient_aruco,                  # OrientDirect: Fine orientation with workspace offset
        retry_moveArm,                 # MoveArmFSM: Precise manipulation (approach->descend->grasp->lift)
        retry_moveBack1,               # Move back with object
        retry_moveBack,                # MoveBack: Move base back after picking
        
        # 4. RETURN PHASE
        set_return_home_goal,          # Set start_pos[0] as goal for return home
        plan_intervention_drop,        # Plan path back to start position
        follow_intervention_drop,      # Follow path back to start position  
        orient_home,                   # Orient to home position
        retry_home_intervention_2,     # Move to final home position
        retry_dropArm                  # Drop object at start position
    ])

    ###################### DECISION LOGIC ######################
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

    ###################### ROOT BEHAVIOR TREE ######################
    root = py_trees.composites.Sequence("Root", memory=True)
    root.add_child(repeat_explore)

    ###################### BEHAVIOR TREE INITIALIZATION ######################
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)

    # Save tree diagram for visualization
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("intervention_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)

    ###################### MAIN EXECUTION LOOP ######################
    rospy.loginfo("🚀 Starting Hybrid BT+FSM Mobile Manipulation System")
    rospy.loginfo("📊 Behavior Overview:")
    rospy.loginfo("   🌳 BT Level: Exploration/Intervention decisions, parallel behaviors, retries")
    rospy.loginfo("   🔧 FSM Level: MoveBaseFSM (offset positioning), MoveArmFSM (manipulation), OrientDirect")
    rospy.loginfo("   🎯 Goal: Base stops 0.4m from object, arm reaches from base to goal")
    
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            
            # Enhanced logging
            rospy.loginfo(f"[BB] aruco_goal: {blackboard.get('aruco_goal')}")
            start_pos_list = blackboard.get('start_pos')
            rospy.loginfo(f"[BB] start_pos list: {len(start_pos_list) if isinstance(start_pos_list, list) else 'invalid'} positions")
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                rospy.loginfo(f"[BB] start_pos[0] (initial): {start_pos_list[0]}")
                if len(start_pos_list) > 1:
                    rospy.loginfo(f"[BB] start_pos[-1] (latest): {start_pos_list[-1]}")
            
            # Check for completion
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                rospy.loginfo("🎉 Behavior tree completed successfully!")
                break
            elif behavior_tree.root.status == py_trees.common.Status.FAILURE:
                rospy.logwarn("❌ Behavior tree failed!")
                break
                
            time.sleep(0.5)
            
    except KeyboardInterrupt:
        rospy.loginfo("🛑 Interrupted by user")
        pass
    
    rospy.loginfo("🏁 Behavior tree execution finished") #!/usr/bin/env python3
"""
Updated Behavior Tree with Hybrid FSM Approach

This version integrates:
- BT for high-level coordination (exploration/intervention decisions, parallel behaviors, retries)
- FSM for individual behavior internals (MoveBaseFSM, MoveArmFSM, OrientDirect)

Key improvements:
- MoveBaseFSM: Base positioning with proper offset (stops before goal for arm reach)
- MoveArmFSM: Arm manipulation with internal state machine (approach->descend->grasp->lift)  
- OrientDirect: Direct base rotation without TaskPriority
- Clean separation: Base uses direct control, Arm uses TaskPriority
"""

import rospy
import rospkg
import py_trees
import time
import numpy as np
import operator
import py_trees.blackboard as bb
from py_trees.behaviours import CheckBlackboardVariableValue

# NEW FSM BEHAVIORS - Modern approach with internal state machines
from src.IntBehavior.MoveBaseFSM import MoveBaseFSM
from src.IntBehavior.MoveArmFSM import MoveArmFSM  
from src.IntBehavior.OrientDirect import OrientDirect
from src.IntBehavior.MoveBaseBackFSM import MoveBaseBackFSM
from src.IntBehavior.MoveBack import MoveBack

# LEGACY BEHAVIORS - Still used where appropriate
from src.IntBehavior.MoveToHome import MoveToHome
from src.IntBehavior.MoveArm import MoveArm  
from src.IntBehavior.Aruco import ArucoDetector 
from src.IntBehavior.MoveToBack import MoveToBack
from src.IntBehavior.DropArm import DropArm

# PATH BEHAVIORS - These work well as-is
from src.PathBehavior.path_Explore import Explore 
from src.PathBehavior.path_FindNBV import FindNBV 
from src.PathBehavior.path_FollowPath import FollowPath
from src.PathBehavior.path_PlanPath import PlanPath 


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
                self.blackboard.goals = [[x, y - 0.2, 0]]  # 0.2m back from ArUco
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
            
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                x, y, z = start_pos_list[0]  # Use initial start position
                # Set goal for path planning (z=0 for grid planning)
                self.blackboard.goals = [[x, y, 0]]
                rospy.loginfo(f" [SetReturnHomeGoal]  SUCCESS: Set return home goal to: [{x}, {y}, 0]")
                return py_trees.common.Status.SUCCESS
            else:
                rospy.logwarn(f" [SetReturnHomeGoal]  FAILURE: No valid start_pos list: {start_pos_list}")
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

    ###################### EXPLORATION BEHAVIORS (SEPARATE INSTANCES) ######################
    scan = Explore("Scan")
    find_nbv_explore = FindNBV("FindNBV_Explore")
    plan_explore = PlanPath("PlanPath_Explore", blackboard, goal_proximity=0.3, p=0.55)
    follow_explore = FollowPath("FollowPath_Explore")
    aruco_explore = ArucoDetector("ArucoDetector_Explore")
    
    ###################### INTERVENTION BEHAVIORS (FSM VERSIONS) ######################
    # Path planning behaviors  
    plan_intervention_pick = PlanPath("PlanPath_Pick", blackboard, goal_proximity=0.6, p=0.8)
    plan_intervention_drop = PlanPath("PlanPath_Drop", blackboard, goal_proximity=0.7, p=0.7)
    follow_intervention_pick = FollowPath("FollowPath_Pick")
    follow_intervention_drop = FollowPath("FollowPath_Drop")
    
    # ArUco detection for intervention
    aruco_intervention = ArucoDetector("ArucoDetector_Intervention")
    set_aruco_goal = SetArucoAsGoal("SetArucoAsGoal")
    set_return_home_goal = SetReturnHomeGoal("SetReturnHomeGoal")
    
    # ORIENTATION BEHAVIORS - Direct control (no TaskPriority)
    orient_init = OrientDirect("OrientInit", 
                              tolerance=0.1, 
                              angular_speed=0.8, 
                              goal_source="aruco_goal")  # Initial orientation to ArUco
    
    orient_aruco = OrientDirect("OrientAruco", 
                               tolerance=0.05, 
                               angular_speed=0.8, 
                               goal_source="aruco_goal")  # 
    
    orient_home = OrientDirect("OrientHome", 
                              tolerance=0.1, 
                              angular_speed=0.8, 
                              goal_source="start_pos", 
                              start_pos_index=0)  # Orient to home position
    
    # BASE MOVEMENT - FSM with offset positioning (no TaskPriority for base)
    moveBase = MoveBaseFSM(name="MoveToArucoObject", 
                          tolerance=0.1,           # Final positioning accuracy
                          base_offset=0.2,          # Stop 0.4m before goal for arm reach
                          coarse_tolerance=0.2,     # Switch to fine mode at 0.3m
                          max_linear_speed=0.4,     # Conservative speed
                          max_angular_speed=0.7)
    
    # NEW BEHAVIOR - Move base back by 0.3 meters after picking
    moveBaseBack = MoveBaseBackFSM(name="MoveBaseBack", 
                                  tolerance=0.1, 
                                  retreat_distance=0.3, 
                                  max_linear_speed=0.4, 
                                  max_angular_speed=0.7)
    
    moveBack = MoveBack(name="MoveBack")
    
    # ARM MOVEMENT - FSM with TaskPriority for complex manipulation
    # moveArm = MoveArmFSM("PickObject", 
    #                     suction_on=True, 
    #                     z_offset=0.15,           # Approach 15cm above
    #                     z_lift=-0.20,            # Lift 20cm up  
    #                     goal_key="aruco_goal")   # Use ArUco position

    moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.16, z_lift=-0.20, goal_key="aruco_goal")
    
    # LEGACY BEHAVIORS - Keep these for now (could be converted to FSM later)
    home_explore = MoveToHome("MoveHomeExplore", home_joints=[1.4, 0.0, -0.5, 1.57])
    home_intervention = MoveToHome("MoveHomeIntervention", home_joints=[1.4, 0.0, -0.5, 1.57])
    
    dropArm = DropArm("DropObject", 
                     suction_on=False, 
                     drop_joints=[1.57, -0.75, -0.5, 1.57], 
                     home_joints=[1.57, -0.5, -0.5, 1.57])
    
    moveToBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])

    ###################### RETRY DECORATORS ######################
    retry_moveBase = RetryUntilSuccess(child=moveBase, name="RetryMoveBase")
    retry_moveArm = RetryUntilSuccess(child=moveArm, name="RetryMoveArm")
    retry_moveBaseBack = RetryUntilSuccess(child=moveBaseBack, name="RetryMoveBaseBack")
    retry_dropArm = RetryUntilSuccess(child=dropArm, name="RetryDropArm")
    retry_home_explore = RetryUntilSuccess(home_explore, name="RetryHomeExplore")
    retry_home_intervention = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention")
    retry_home_intervention_2 = RetryUntilSuccess(home_intervention, name="RetryHomeIntervention_2")
    retry_moveBack1 = MoveToBack("RetreatWithObject", back_joints=[-1.57, -0.5, -0.5, -1.57])
    retry_moveBack = RetryUntilSuccess(child=moveBack, name="RetryMoveBack")

    ###################### EXPLORATION SEQUENCE ######################
    # Scan in parallel with ArUco detection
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
    # INTERVENTION: Complete pick and place sequence using FSM behaviors
    intervention_sequence = py_trees.composites.Sequence("Intervention", memory=True)
    intervention_sequence.add_children([
        # 1. SETUP PHASE
        retry_home_intervention,        # Move arm to home position
        set_aruco_goal,                # Convert aruco_goal to goals format for planning
        
        # 2. APPROACH PHASE  
        plan_intervention_pick,         # Plan path to ArUco area
        follow_intervention_pick,       # Follow path to ArUco area
        orient_init,                   # Orient robot toward ArUco (coarse)
        aruco_intervention,            # Fresh ArUco detection for precise manipulation
        
        # 3. MANIPULATION PHASE (FSM behaviors shine here)
        retry_moveBase,                # MoveBaseFSM: Position base with offset (0.4m from goal)
        # orient_aruco,                  # OrientDirect: Fine orientation with workspace offset
        retry_moveArm,                 # MoveArmFSM: Precise manipulation (approach->descend->grasp->lift)
        retry_moveBack1,               # Move back with object
        retry_moveBack,                # MoveBack: Move base back after picking
        
        # 4. RETURN PHASE
        set_return_home_goal,          # Set start_pos[0] as goal for return home
        plan_intervention_drop,        # Plan path back to start position
        follow_intervention_drop,      # Follow path back to start position  
        orient_home,                   # Orient to home position
        retry_home_intervention_2,     # Move to final home position
        retry_dropArm                  # Drop object at start position
    ])

    ###################### DECISION LOGIC ######################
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

    ###################### ROOT BEHAVIOR TREE ######################
    root = py_trees.composites.Sequence("Root", memory=True)
    root.add_child(repeat_explore)

    ###################### BEHAVIOR TREE INITIALIZATION ######################
    behavior_tree = py_trees.trees.BehaviourTree(root=root)
    behavior_tree.setup(timeout=15)

    # Save tree diagram for visualization
    rospack = rospkg.RosPack()
    filepath = rospack.get_path("intervention_project")
    py_trees.display.render_dot_tree(root=root, target_directory=filepath)

    ###################### MAIN EXECUTION LOOP ######################
    rospy.loginfo("🚀 Starting Hybrid BT+FSM Mobile Manipulation System")
    rospy.loginfo("📊 Behavior Overview:")
    rospy.loginfo("   🌳 BT Level: Exploration/Intervention decisions, parallel behaviors, retries")
    rospy.loginfo("   🔧 FSM Level: MoveBaseFSM (offset positioning), MoveArmFSM (manipulation), OrientDirect")
    rospy.loginfo("   🎯 Goal: Base stops 0.4m from object, arm reaches from base to goal")
    
    try:
        while not rospy.is_shutdown():
            behavior_tree.tick()
            
            # Enhanced logging
            rospy.loginfo(f"[BB] aruco_goal: {blackboard.get('aruco_goal')}")
            start_pos_list = blackboard.get('start_pos')
            rospy.loginfo(f"[BB] start_pos list: {len(start_pos_list) if isinstance(start_pos_list, list) else 'invalid'} positions")
            if isinstance(start_pos_list, list) and len(start_pos_list) > 0:
                rospy.loginfo(f"[BB] start_pos[0] (initial): {start_pos_list[0]}")
                if len(start_pos_list) > 1:
                    rospy.loginfo(f"[BB] start_pos[-1] (latest): {start_pos_list[-1]}")
            
            # Check for completion
            if behavior_tree.root.status == py_trees.common.Status.SUCCESS:
                rospy.loginfo("🎉 Behavior tree completed successfully!")
                break
            elif behavior_tree.root.status == py_trees.common.Status.FAILURE:
                rospy.logwarn("❌ Behavior tree failed!")
                break
                
            time.sleep(0.5)
            
    except KeyboardInterrupt:
        rospy.loginfo("🛑 Interrupted by user")
        pass
    
    rospy.loginfo("🏁 Behavior tree execution finished") 