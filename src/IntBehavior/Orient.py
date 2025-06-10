import numpy as np
import py_trees
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *
import rospy

class Orient(py_trees.behaviour.Behaviour):
    def __init__(self, name="Orient", tolerance=0.05, damping=0.07, goal_source="aruco_goal", start_pos_index=None, angle_offset=0.0):
        super().__init__(name)
        self.tolerance = tolerance
        self.damping = damping
        self.robot = MobileManipulator()
        self.tp = None
        self.angle_offset = angle_offset  # Angle offset in radians to position ArUco in workspace
        self.goal = None
        self.desired_yaw = None
        self.goal_source = goal_source  # "aruco_goal" or "start_pos"
        self.start_pos_index = start_pos_index  # which index to use from start_pos list
        
        self.blackboard = py_trees.blackboard.Client(name="OrientBB")
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.READ)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)

    def initialise(self):
        self.tp = None
        self.goal = None
        self.desired_yaw = None

        # Read goal from blackboard based on goal_source
        try:
            if self.goal_source == "aruco_goal":
                # Use ArUco goal
                aruco_goal = np.array(getattr(self.blackboard, "aruco_goal"))
                if aruco_goal.size != 3:
                    self.logger.warning(f"[Orient] Invalid aruco_goal: {aruco_goal}")
                    return
                self.goal = aruco_goal.reshape(3, 1)
                rospy.loginfo(f"[Orient] Using aruco_goal: {aruco_goal}")
                
            elif self.goal_source == "start_pos":
                # Use start_pos list
                start_pos_list = getattr(self.blackboard, "start_pos", [])
                if not isinstance(start_pos_list, list) or len(start_pos_list) == 0:
                    self.logger.warning(f"[Orient] Invalid or empty start_pos list: {start_pos_list}")
                    return
                
                # Use specified index or default to 0 (initial start position)
                index = self.start_pos_index if self.start_pos_index is not None else 0
                if index >= len(start_pos_list):
                    self.logger.warning(f"[Orient] start_pos index {index} out of range (list size: {len(start_pos_list)})")
                    return
                
                start_goal = np.array(start_pos_list[index])
                if start_goal.size != 3:
                    self.logger.warning(f"[Orient] Invalid start_pos[{index}]: {start_goal}")
                    return
                self.goal = start_goal.reshape(3, 1)
                rospy.loginfo(f"[Orient] Using start_pos[{index}]: {start_goal}")
                
            else:
                self.logger.warning(f"[Orient] Unknown goal_source: {self.goal_source}")
                return
                
        except Exception as e:
            self.logger.warning(f"[Orient] Error reading {self.goal_source}: {e}")
            return

        # Compute desired yaw to face the ArUco marker (similar to MoveBase)
        robot_pose = self.robot.state.flatten()  # [x_r, y_r, theta_r]
        goal_pos = self.goal[:2].flatten()       # [x_g, y_g]
        dx = goal_pos[0] - robot_pose[0]
        dy = goal_pos[1] - robot_pose[1]
        self.desired_yaw = np.arctan2(dy, dx)
        
        # Apply angle offset to position ArUco within arm workspace
        if self.angle_offset != 0.0:
            self.desired_yaw += self.angle_offset
            rospy.loginfo(f"[Orient] Applied angle offset of {np.degrees(self.angle_offset):.1f}° for workspace positioning")

        # Create tasks for orientation only (no position control)
        self.tasks = [
            # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 0),
            JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.5, 0.001, -0.70, 0.001]), 1),
            JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.001, -0.60, 0.001]), 2),
            JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.001, -1.5708, 0.001]), 3),
            BaseOrientation("BaseOrientation", np.array([[self.desired_yaw]]), self.robot, link=1)
        ]

        # Initialize TaskPriority with high weight on base orientation
        self.tp = TaskPriority(
            robot=self.robot,
            goals=[self.goal],
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[1, 10000, 10000, 10000, 10000, 10000],  # High priority on base orientation
            caller="Orient",
            damping=self.damping
        )
        
        base_angle = np.degrees(self.desired_yaw - self.angle_offset)
        final_angle = np.degrees(self.desired_yaw)
        rospy.loginfo(f"[Orient] Base angle to {self.goal_source}: {base_angle:.1f}°, Final angle with offset: {final_angle:.1f}°")

    def update(self):
        if self.tp is None:
            self.initialise()
            if self.tp is None:
                return py_trees.common.Status.FAILURE

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        
        # Check if orientation is achieved
        # current_yaw = self.robot.state[2, 0]
        # yaw_error = abs(self.desired_yaw - current_yaw)
        
        # # Handle angle wrapping
        # if yaw_error > np.pi:
        #     yaw_error = 2 * np.pi - yaw_error
            
        # rospy.loginfo_throttle(1.0, f"[Orient] Yaw error: {np.degrees(yaw_error):.1f}°")
        rospy.loginfo(f"[Orient]  Error{err_norm}")
        if round(err_norm,2) < self.tolerance:  # 5 degree tolerance
            rospy.loginfo("[Orient] Orientation achieved!")
            return py_trees.common.Status.SUCCESS
            
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.SUCCESS:
            if self.tp:
                self.tp.save_error_log("Orient")