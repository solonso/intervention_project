"""
MoveBaseFSM: Base positioning behavior using pure direct control (no TaskPriority)

This behavior moves the base to an OFFSET position near the ArUco goal, not to the goal itself.
The base stops at a configurable distance (base_offset) from the ArUco marker, allowing 
the arm to reach from the base position to the actual goal.

Key concept:
- ArUco goal: [x, y, z] - where the object is
- Base target: [x', y'] - offset position where base should stop (base_offset meters away)
- Arm handles final approach from base position to ArUco position

States:
- COARSE_APPROACH: Fast approach to offset position using standard proportional control
- FINE_POSITIONING: Precise positioning to offset position with reduced gains and speeds
"""

import numpy as np
import py_trees
import rospy
from enum import Enum
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import tf

class MoveBaseState(Enum):
    INITIALIZING = "initializing"
    COARSE_APPROACH = "coarse_approach"
    FINE_POSITIONING = "fine_positioning" 
    COMPLETED = "completed"
    FAILED = "failed"

class MoveBaseFSM(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveBaseFSM", tolerance=0.05, coarse_tolerance=0.3, base_offset=0.3, max_linear_speed=0.5, max_angular_speed=0.8):
        super().__init__(name)
        
        # Parameters
        self.tolerance = tolerance  # Final positioning tolerance
        self.coarse_tolerance = coarse_tolerance  # Coarse approach tolerance
        self.base_offset = base_offset  # Distance to stop BEFORE the goal (for arm reach)
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        
        # State machine
        self.current_state = MoveBaseState.INITIALIZING
        self.previous_state = None
        self.state_start_time = None
        
        # Robot control - PURE DIRECT CONTROL, NO TaskPriority
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.odom_sub = rospy.Subscriber('/turtlebot/kobuki/odom', Odometry, self._odom_callback, queue_size=1)
        
        # State variables
        self.current_pose = None
        self.aruco_goal = None  # Actual ArUco position [x, y, z]
        self.base_goal = None   # Where base should stop [x, y] (offset from ArUco)
        self.distance_to_goal = float('inf')
        
        # Blackboard
        self.blackboard = py_trees.blackboard.Client(name="MoveBaseFSMBB")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)

    def _odom_callback(self, odom):
        """Update current pose from odometry"""
        _, _, yaw = tf.transformations.euler_from_quaternion([
            odom.pose.pose.orientation.x, 
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w
        ])
        
        self.current_pose = np.array([
            odom.pose.pose.position.x,
            odom.pose.pose.position.y, 
            yaw
        ])

    def _transition_to_state(self, new_state):
        """Handle state transitions with logging"""
        if self.current_state != new_state:
            rospy.loginfo(f"[{self.name}] State: {self.current_state.value} → {new_state.value}")
            self.previous_state = self.current_state
            self.current_state = new_state
            self.state_start_time = rospy.Time.now()

    def _get_goals_from_blackboard(self):
        """Get ArUco goal and calculate base offset goal"""
        try:
            aruco_goal = np.array(getattr(self.blackboard, "aruco_goal"))
            if aruco_goal.size != 3:
                return None, None
            
            self.aruco_goal = aruco_goal.reshape(3, 1)
            
            # Calculate base goal: offset position where base should stop
            aruco_pos = self.aruco_goal[:2].flatten()  # [x, y] of ArUco
            
            if self.current_pose is not None:
                robot_pos = self.current_pose[:2]
                
                # Vector from robot to ArUco
                direction = aruco_pos - robot_pos
                distance = np.linalg.norm(direction)
                
                if distance > 0:
                    # Unit vector pointing toward ArUco
                    unit_direction = direction / distance
                    
                    # Base goal: offset back from ArUco along the approach direction
                    base_goal_pos = aruco_pos - (unit_direction * self.base_offset)
                    self.base_goal = base_goal_pos
                    
                    rospy.loginfo(f"[{self.name}] ArUco at: {aruco_pos}")
                    rospy.loginfo(f"[{self.name}] Base target: {self.base_goal} (offset: {self.base_offset}m)")
                    
                    return self.aruco_goal, self.base_goal
            
            return None, None
            
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Error reading aruco_goal: {e}")
            return None, None

    def _calculate_distance_to_goal(self):
        """Calculate Euclidean distance to BASE goal (not ArUco goal)"""
        if self.current_pose is None or self.base_goal is None:
            return float('inf')
        
        robot_pos = self.current_pose[:2]
        return np.linalg.norm(self.base_goal - robot_pos)

    def _navigation_control(self, max_speed_factor=1.0, precise_mode=False):
        """Direct proportional control for base navigation (to offset position, not ArUco)"""
        if self.current_pose is None or self.base_goal is None:
            return
        
        robot_pos = self.current_pose[:2]
        robot_yaw = self.current_pose[2]
        goal_pos = self.base_goal  # Use base_goal, not ArUco position!
        
        # Calculate distance and bearing
        dx = goal_pos[0] - robot_pos[0]
        dy = goal_pos[1] - robot_pos[1]
        distance = np.sqrt(dx**2 + dy**2)
        bearing = np.arctan2(dy, dx)
        
        # Calculate angular error
        angle_error = np.arctan2(np.sin(bearing - robot_yaw), np.cos(bearing - robot_yaw))
        
        # Proportional control with different gains for precise vs coarse mode
        cmd = Twist()
        
        if precise_mode:
            # Fine positioning: smaller gains, tighter thresholds
            angular_gain = 1.5
            linear_gain = 0.8
            angle_threshold = np.pi/6  # 30 degrees
            max_angular = self.max_angular_speed * 0.5  # Slower for precision
            max_linear = self.max_linear_speed * 0.3
        else:
            # Coarse approach: normal gains
            angular_gain = 2.0
            linear_gain = 1.0
            angle_threshold = np.pi/4  # 45 degrees
            max_angular = self.max_angular_speed
            max_linear = self.max_linear_speed
        
        # Angular velocity (always try to face the goal)
        cmd.angular.z = np.clip(angular_gain * angle_error, 
                               -max_angular * max_speed_factor, 
                               max_angular * max_speed_factor)
        
        # Linear velocity (only move forward if roughly facing the goal)
        if abs(angle_error) < angle_threshold:
            cmd.linear.x = np.clip(linear_gain * distance, 0, max_linear * max_speed_factor)
        
        self.cmd_pub.publish(cmd)
        self.distance_to_goal = distance

    def _state_initializing(self):
        """Initialize the movement"""
        self.aruco_goal, self.base_goal = self._get_goals_from_blackboard()
        if self.aruco_goal is None or self.base_goal is None:
            self._transition_to_state(MoveBaseState.FAILED)
            return
        
        rospy.loginfo(f"[{self.name}] ArUco goal: {self.aruco_goal.flatten()}")
        rospy.loginfo(f"[{self.name}] Base target: {self.base_goal} (offset: {self.base_offset}m)")
        self._transition_to_state(MoveBaseState.COARSE_APPROACH)

    def _state_coarse_approach(self):
        """Coarse approach using direct navigation control"""
        if self.current_pose is None:
            return
        
        self._navigation_control(max_speed_factor=1.0, precise_mode=False)
        
        if self.distance_to_goal < self.coarse_tolerance:
            rospy.loginfo(f"[{self.name}] Coarse approach completed, switching to fine positioning")
            # Brief pause before switching
            cmd = Twist()
            self.cmd_pub.publish(cmd)
            rospy.sleep(0.1)
            self._transition_to_state(MoveBaseState.FINE_POSITIONING)

    def _state_fine_positioning(self):
        """Fine positioning using direct control with smaller gains"""
        if self.current_pose is None:
            return
            
        self._navigation_control(max_speed_factor=0.5, precise_mode=True)
        
        if self.distance_to_goal < self.tolerance:
            rospy.loginfo(f"[{self.name}] Fine positioning completed successfully")
            # Stop movement
            cmd = Twist()
            self.cmd_pub.publish(cmd)
            self._transition_to_state(MoveBaseState.COMPLETED)

    def _state_completed(self):
        """Movement completed successfully"""
        return py_trees.common.Status.SUCCESS

    def _state_failed(self):
        """Movement failed"""
        return py_trees.common.Status.FAILURE

    def initialise(self):
        """Called when behavior starts"""
        self._transition_to_state(MoveBaseState.INITIALIZING)

    def update(self):
        """Main behavior tree update - runs the state machine"""
        # State machine dispatch
        if self.current_state == MoveBaseState.INITIALIZING:
            self._state_initializing()
        elif self.current_state == MoveBaseState.COARSE_APPROACH:
            self._state_coarse_approach()
        elif self.current_state == MoveBaseState.FINE_POSITIONING:
            self._state_fine_positioning()
        elif self.current_state == MoveBaseState.COMPLETED:
            return self._state_completed()
        elif self.current_state == MoveBaseState.FAILED:
            return self._state_failed()
        
        # Check for timeout
        if self.state_start_time and (rospy.Time.now() - self.state_start_time).to_sec() > 60.0:
            rospy.logwarn(f"[{self.name}] State {self.current_state.value} timeout")
            self._transition_to_state(MoveBaseState.FAILED)
        
        # Log progress
        if self.current_state in [MoveBaseState.COARSE_APPROACH, MoveBaseState.FINE_POSITIONING]:
            rospy.loginfo_throttle(2.0, f"[{self.name}] State: {self.current_state.value}, "
                                  f"Distance to base target: {self.distance_to_goal:.3f}m")
        
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """Called when behavior stops"""
        # Stop all motion - base only (no arm control needed)
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)
        
        rospy.loginfo(f"[{self.name}] Terminated in state {self.current_state.value} with status {new_status}") 