import numpy as np
import py_trees
import rospy
from enum import Enum
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *

class MoveArmState(Enum):
    INITIALIZING = "initializing"
    APPROACHING = "approaching" 
    DESCENDING = "descending"
    GRASPING = "grasping"
    LIFTING = "lifting"
    COMPLETED = "completed"
    FAILED = "failed"

class MoveArmFSM(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveArmFSM", suction_on=True, z_offset=0.1, z_lift=-0.20, goal_key="aruco_goal", start_pos_index=None):
        super().__init__(name)
        
        # Parameters
        self.suction_on = suction_on
        self.z_offset = z_offset
        self.z_lift = z_lift
        self.goal_key = goal_key
        self.start_pos_index = start_pos_index
        
        # State machine
        self.current_state = MoveArmState.INITIALIZING
        self.previous_state = None
        
        # Robot and control
        self.robot = MobileManipulator()
        self.tp = None
        self.goal = None
        
        # State-specific variables
        self.approach_goal = None
        self.grasp_goal = None
        self.lift_goal = None
        self.state_start_time = None
        
        # Blackboard
        self.blackboard = py_trees.blackboard.Client(name="MoveArmFSMBB")
        self.blackboard.register_key(self.goal_key, access=py_trees.common.Access.READ)
        if self.goal_key == "start_pos":
            self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)

    def _transition_to_state(self, new_state):
        """Handle state transitions with logging"""
        if self.current_state != new_state:
            rospy.loginfo(f"[{self.name}] State: {self.current_state.value} → {new_state.value}")
            self.previous_state = self.current_state
            self.current_state = new_state
            self.state_start_time = rospy.Time.now()

    def _get_goal_from_blackboard(self):
        """Get goal from blackboard based on goal_key"""
        try:
            if self.goal_key == "start_pos":
                start_pos_list = getattr(self.blackboard, "start_pos", [])
                if not isinstance(start_pos_list, list) or len(start_pos_list) == 0:
                    return None
                index = self.start_pos_index if self.start_pos_index is not None else -1
                if abs(index) > len(start_pos_list):
                    return None
                goal = np.array(start_pos_list[index])
            else:
                goal = np.array(getattr(self.blackboard, self.goal_key))
            
            if goal.size == 3:
                return goal.reshape(3, 1)
            return None
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Error reading goal: {e}")
            return None

    def _create_task_priority(self, goal_position):
        """Create TaskPriority controller for current goal"""
        tasks = [
            JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 0),
            JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.5, 0.001, -0.70, 0.001]), 1),
            JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.001, -0.60, 0.001]), 2),
            JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 3),
            Position3D("EE Position", goal_position, self.robot, link=6)
        ]
        
        return TaskPriority(
            robot=self.robot,
            goals=[goal_position.flatten()],
            tasks=tasks,
            tolerance=0.02,
            use_timer=False,
            weight=[1, 10000, 10000, 10000, 10000, 10000],
            caller=self.name,
            damping=0.05
        )

    def _state_initializing(self):
        """Initialize the manipulation sequence"""
        self.goal = self._get_goal_from_blackboard()
        if self.goal is None:
            self._transition_to_state(MoveArmState.FAILED)
            return
        
        # Setup manipulation waypoints
        self.approach_goal = self.goal.copy()
        self.approach_goal[2] += self.z_offset  # Approach from above
        
        self.grasp_goal = self.goal.copy()  # At object level
        
        self.lift_goal = self.goal.copy()
        self.lift_goal[2] += abs(self.z_lift)  # Lift up
        
        rospy.loginfo(f"[{self.name}] Initialized manipulation sequence")
        rospy.loginfo(f"[{self.name}] Approach: {self.approach_goal.flatten()}")
        rospy.loginfo(f"[{self.name}] Grasp: {self.grasp_goal.flatten()}")
        rospy.loginfo(f"[{self.name}] Lift: {self.lift_goal.flatten()}")
        
        self._transition_to_state(MoveArmState.APPROACHING)

    def _state_approaching(self):
        """Move to approach position above object"""
        if self.tp is None:
            self.tp = self._create_task_priority(self.approach_goal)
        
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        
        if err_norm < 0.02:
            rospy.loginfo(f"[{self.name}] Approach position reached")
            self.tp = None  # Reset for next state
            self._transition_to_state(MoveArmState.DESCENDING)

    def _state_descending(self):
        """Descend to grasp position"""
        if self.tp is None:
            self.tp = self._create_task_priority(self.grasp_goal)
        
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        
        if err_norm < 0.02:
            rospy.loginfo(f"[{self.name}] Grasp position reached")
            self.tp = None
            self._transition_to_state(MoveArmState.GRASPING)

    def _state_grasping(self):
        """Activate/deactivate suction"""
        # TODO: Add actual suction control here
        if self.suction_on:
            rospy.loginfo(f"[{self.name}] Suction ON - grasping object")
        else:
            rospy.loginfo(f"[{self.name}] Suction OFF - releasing object")
        
        # Wait a moment for suction to activate
        if (rospy.Time.now() - self.state_start_time).to_sec() > 1.0:
            self._transition_to_state(MoveArmState.LIFTING)

    def _state_lifting(self):
        """Lift object up"""
        if self.tp is None:
            self.tp = self._create_task_priority(self.lift_goal)
        
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        
        if err_norm < 0.02:
            rospy.loginfo(f"[{self.name}] Lift completed successfully")
            self._transition_to_state(MoveArmState.COMPLETED)

    def _state_completed(self):
        """Manipulation completed successfully"""
        return py_trees.common.Status.SUCCESS

    def _state_failed(self):
        """Manipulation failed"""
        return py_trees.common.Status.FAILURE

    def initialise(self):
        """Called when behavior starts"""
        self._transition_to_state(MoveArmState.INITIALIZING)
        self.tp = None

    def update(self):
        """Main behavior tree update - runs the state machine"""
        # State machine dispatch
        if self.current_state == MoveArmState.INITIALIZING:
            self._state_initializing()
        elif self.current_state == MoveArmState.APPROACHING:
            self._state_approaching()
        elif self.current_state == MoveArmState.DESCENDING:
            self._state_descending()
        elif self.current_state == MoveArmState.GRASPING:
            self._state_grasping()
        elif self.current_state == MoveArmState.LIFTING:
            self._state_lifting()
        elif self.current_state == MoveArmState.COMPLETED:
            return self._state_completed()
        elif self.current_state == MoveArmState.FAILED:
            return self._state_failed()
        
        # Check for timeout
        if self.state_start_time and (rospy.Time.now() - self.state_start_time).to_sec() > 30.0:
            rospy.logwarn(f"[{self.name}] State {self.current_state.value} timeout")
            self._transition_to_state(MoveArmState.FAILED)
        
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """Called when behavior stops"""
        if self.tp:
            # Stop robot motion
            zero_dq = np.zeros((self.robot.getDOF(), 1))
            self.tp.send_velocity(zero_dq)
        rospy.loginfo(f"[{self.name}] Terminated in state {self.current_state.value} with status {new_status}") 