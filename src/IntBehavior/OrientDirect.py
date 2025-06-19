import numpy as np
import py_trees
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import tf

class OrientDirect(py_trees.behaviour.Behaviour):
    def __init__(self, name="OrientDirect", tolerance=0.1, angular_speed=0.5, goal_source="aruco_goal", start_pos_index=None, angle_offset=0.0):
        super().__init__(name)
        self.tolerance = tolerance  # Tolerance in radians (default ~5.7 degrees)
        self.angular_speed = angular_speed  # Angular velocity in rad/s
        self.angle_offset = angle_offset  # Angle offset in radians to position ArUco in workspace
        self.goal_source = goal_source  # "aruco_goal" or "start_pos"
        self.start_pos_index = start_pos_index  # which index to use from start_pos list
        
        # Publishers and subscribers
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.odom_sub = rospy.Subscriber('/turtlebot/kobuki/odom', Odometry, self._odom_callback, queue_size=1)
        
        # State variables
        self.current_pose = None
        self.goal = None
        self.desired_yaw = None
        self.orientation_started = False
        
        # Blackboard setup
        self.blackboard = py_trees.blackboard.Client(name="OrientDirectBB")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)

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

    def shortest_angular_distance(self, from_angle, to_angle):
        """Calculate shortest angular distance between two angles"""
        return np.arctan2(np.sin(to_angle - from_angle), np.cos(to_angle - from_angle))

    def initialise(self):
        """Called each time the behavior is entered"""
        self.goal = None
        self.desired_yaw = None
        self.orientation_started = False

        # Read goal from blackboard based on goal_source
        try:
            if self.goal_source == "aruco_goal":
                # Use ArUco goal
                aruco_goal = np.array(getattr(self.blackboard, "aruco_goal"))
                if aruco_goal.size != 3:
                    self.logger.warning(f"[{self.name}] Invalid aruco_goal: {aruco_goal}")
                    return
                self.goal = aruco_goal.reshape(3, 1)
                rospy.loginfo(f"[{self.name}] Using aruco_goal: {aruco_goal}")
                
            elif self.goal_source == "start_pos":
                # Use start_pos list
                start_pos_list = getattr(self.blackboard, "start_pos", [])
                if not isinstance(start_pos_list, list) or len(start_pos_list) == 0:
                    self.logger.warning(f"[{self.name}] Invalid or empty start_pos list: {start_pos_list}")
                    return
                
                # Use specified index or default to 0 (initial start position)
                index = self.start_pos_index if self.start_pos_index is not None else 0
                if index >= len(start_pos_list):
                    self.logger.warning(f"[{self.name}] start_pos index {index} out of range (list size: {len(start_pos_list)})")
                    return
                
                start_goal = np.array(start_pos_list[index])
                if start_goal.size != 3:
                    self.logger.warning(f"[{self.name}] Invalid start_pos[{index}]: {start_goal}")
                    return
                self.goal = start_goal.reshape(3, 1)
                rospy.loginfo(f"[{self.name}] Using start_pos[{index}]: {start_goal}")
                
            else:
                self.logger.warning(f"[{self.name}] Unknown goal_source: {self.goal_source}")
                return
                
        except Exception as e:
            self.logger.warning(f"[{self.name}] Error reading {self.goal_source}: {e}")
            return

        if self.current_pose is None:
            self.logger.warning(f"[{self.name}] No pose information available yet")
            return

        # Compute desired yaw to face the goal
        robot_pos = self.current_pose[:2]  # [x_r, y_r]
        goal_pos = self.goal[:2].flatten()  # [x_g, y_g]
        dx = goal_pos[0] - robot_pos[0]
        dy = goal_pos[1] - robot_pos[1]
        self.desired_yaw = np.arctan2(dy, dx)
        
        # Apply angle offset to position ArUco within arm workspace
        if self.angle_offset != 0.0:
            self.desired_yaw += self.angle_offset
            rospy.loginfo(f"[{self.name}] Applied angle offset of {np.degrees(self.angle_offset):.1f}° for workspace positioning")

        base_angle = np.degrees(self.desired_yaw - self.angle_offset)
        final_angle = np.degrees(self.desired_yaw)
        rospy.loginfo(f"[{self.name}] Base angle to {self.goal_source}: {base_angle:.1f}°, Final angle with offset: {final_angle:.1f}°")

    def update(self):
        """Execute orientation behavior"""
        if self.current_pose is None:
            rospy.logwarn(f"[{self.name}] No pose information available yet")
            return py_trees.common.Status.RUNNING

        if self.goal is None or self.desired_yaw is None:
            self.initialise()
            if self.goal is None or self.desired_yaw is None:
                return py_trees.common.Status.FAILURE

        # Get current yaw
        current_yaw = self.current_pose[2]
        
        # Calculate angular error with proper wrapping
        yaw_error = self.shortest_angular_distance(current_yaw, self.desired_yaw)
        
        # Check if orientation is achieved
        if abs(yaw_error) < self.tolerance:
            # Stop rotation
            cmd = Twist()
            cmd.angular.z = 0
            self.cmd_pub.publish(cmd)
            rospy.loginfo(f"[{self.name}] Orientation achieved! Error: {np.degrees(yaw_error):.1f}°")
            return py_trees.common.Status.SUCCESS
        
        # Continue rotation with detailed debugging
        cmd = Twist()
        
        # DEBUG: Log the calculation details
        robot_pos = self.current_pose[:2]
        goal_pos = self.goal[:2].flatten()
        dx = goal_pos[0] - robot_pos[0]
        dy = goal_pos[1] - robot_pos[1]
        
        rospy.loginfo_throttle(1.0, f"[{self.name}] DEBUG: Robot pos: [{robot_pos[0]:.3f}, {robot_pos[1]:.3f}]")
        rospy.loginfo_throttle(1.0, f"[{self.name}] DEBUG: Goal pos: [{goal_pos[0]:.3f}, {goal_pos[1]:.3f}]")
        rospy.loginfo_throttle(1.0, f"[{self.name}] DEBUG: dx={dx:.3f}, dy={dy:.3f}")
        rospy.loginfo_throttle(1.0, f"[{self.name}] DEBUG: desired_yaw from arctan2: {np.degrees(self.desired_yaw):.1f}°")
        
        # ROBOT-SPECIFIC: This robot has INVERTED angular velocity convention!
        # +angular.z = CW, -angular.z = CCW (opposite of standard ROS)
        if yaw_error > 0:
            cmd.angular.z = -self.angular_speed  # Need CCW rotation -> NEGATIVE cmd (inverted robot)
            rotation_direction = "CCW"
            expected_rotation = "counter-clockwise (angles should increase)"
        else:
            cmd.angular.z = self.angular_speed   # Need CW rotation -> POSITIVE cmd (inverted robot)
            rotation_direction = "CW" 
            expected_rotation = "clockwise (angles should decrease)"
            
        self.cmd_pub.publish(cmd)
        
        # Enhanced logging with all debug info
        rospy.loginfo_throttle(1.0, f"[{self.name}] ORIENT: Current: {np.degrees(current_yaw):.1f}° → Target: {np.degrees(self.desired_yaw):.1f}°")
        rospy.loginfo_throttle(1.0, f"[{self.name}] ORIENT: Error: {np.degrees(yaw_error):.1f}°, Need: {rotation_direction}, Cmd: {cmd.angular.z:.2f}")
        rospy.loginfo_throttle(1.0, f"[{self.name}] ORIENT: Expected: {expected_rotation} [INVERTED ROBOT]")
        
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """Called when the behavior is stopped"""
        # Stop rotation
        cmd = Twist()
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.sleep(1.5)
        rospy.loginfo(f"[{self.name}] Terminating orientation behavior with status: {new_status}") 