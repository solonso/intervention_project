"""
Template for implementing behaviors with internal state machines
while maintaining py_trees interface for behavior tree coordination.

This shows the pattern for MoveHome and MoveBack behaviors.
"""

import numpy as np
import py_trees
import rospy
from enum import Enum

# ==============================================================================
# TEMPLATE FOR MOVE HOME FSM
# ==============================================================================

class MoveHomeState(Enum):
    INITIALIZING = "initializing"
    RETRACTING_ARM = "retracting_arm"
    MOVING_TO_HOME = "moving_to_home"
    COMPLETED = "completed"
    FAILED = "failed"

class MoveHomeFSM(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveHomeFSM", home_joints=[1.4, 0.0, -0.5, 1.57]):
        super().__init__(name)
        self.home_joints = home_joints
        self.current_state = MoveHomeState.INITIALIZING
        # ... rest of implementation similar to MoveArmFSM
        
    def _state_retracting_arm(self):
        """Retract arm to safe position before moving base"""
        # Move arm to intermediate position
        pass
        
    def _state_moving_to_home(self):
        """Move to final home position"""
        # Move to home joints
        pass

# ==============================================================================
# TEMPLATE FOR MOVE BACK FSM  
# ==============================================================================

class MoveBackState(Enum):
    INITIALIZING = "initializing"
    BACKING_UP = "backing_up"
    ROTATING = "rotating"
    POSITIONING_ARM = "positioning_arm"
    COMPLETED = "completed"
    FAILED = "failed"

class MoveBackFSM(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveBackFSM", back_joints=[-1.57, -0.5, -0.5, -1.57], back_distance=0.3):
        super().__init__(name)
        self.back_joints = back_joints
        self.back_distance = back_distance
        self.current_state = MoveBackState.INITIALIZING
        # ... rest of implementation
        
    def _state_backing_up(self):
        """Move base backwards"""
        # Use Twist commands to move backwards
        pass
        
    def _state_rotating(self):
        """Rotate base if needed"""
        # Rotate base to desired orientation
        pass
        
    def _state_positioning_arm(self):
        """Position arm to back joints"""
        # Use TaskPriority to move arm
        pass


# ==============================================================================
# INTEGRATION PATTERN
# ==============================================================================

"""
To integrate these FSM behaviors into your behavior tree:

1. Import the FSM versions:
   from src.IntBehavior.MoveArmFSM import MoveArmFSM
   from src.IntBehavior.MoveBaseFSM import MoveBaseFSM
   from src.IntBehavior.MoveHomeFSM import MoveHomeFSM
   from src.IntBehavior.MoveBackFSM import MoveBackFSM

2. Replace in your behavior tree:
   # Old
   moveArm = MoveArm("PickObject", suction_on=True, z_offset=0.15, z_lift=-0.20, goal_key="aruco_goal")
   moveBase = MoveBase(name="MoveToArucoObject", damping=0.1, tolerance=0.03, weights=[10,10,10000,10000,10000,10000], use_baseOr=True)
   
   # New FSM versions
   moveArm = MoveArmFSM("PickObject", suction_on=True, z_offset=0.15, z_lift=-0.20, goal_key="aruco_goal")
   moveBase = MoveBaseFSM("MoveToArucoObject", tolerance=0.03, coarse_tolerance=0.3)

3. The behavior tree interface remains exactly the same!
   The state machines handle internal complexity while BT handles coordination.
"""


# ==============================================================================
# KEY BENEFITS OF THIS HYBRID APPROACH
# ==============================================================================

"""
✅ BEHAVIOR TREE LEVEL (High-level coordination):
  - Exploration vs Intervention decisions
  - Parallel scan + detect
  - Retry logic with decorators
  - Sequential behavior coordination
  - Clear visual representation

✅ STATE MACHINE LEVEL (Individual behavior internals):
  - MoveArm: APPROACH → DESCEND → GRASP → LIFT
  - MoveBase: COARSE_APPROACH → FINE_POSITIONING  
  - MoveHome: RETRACT_ARM → MOVE_TO_HOME
  - MoveBack: BACK_UP → ROTATE → POSITION_ARM

✅ BEST OF BOTH WORLDS:
  - BT handles complex decision logic
  - FSM handles sequential sub-tasks within behaviors
  - Clean interfaces between levels
  - Easy debugging (BT status + FSM state)
  - Modular and reusable components
""" 