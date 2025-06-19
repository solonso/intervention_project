import numpy as np
import py_trees
import rospy
from std_srvs.srv import SetBool
from std_msgs.msg import Bool
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *
from visualization_msgs.msg import Marker

class MoveArm(py_trees.behaviour.Behaviour):
    def __init__(self, name, suction_on=True, z_offset=-0.1, z_lift=-0.03, goal_key="goal", start_pos_index=None):
        super().__init__(name)
        self.tolerance = 0.05
        self.z_offset = z_offset       # approach offset
        self.z_lift = z_lift           # lift offset after suction
        self.suction_on = suction_on
        self.goal_key = goal_key
        self.start_pos_index = start_pos_index  # which index to use from start_pos list
        self.click_sensor_state = False
        self.debug_bypass_sensor = rospy.get_param('~debug_bypass_sensor', False)  # Debug parameter to bypass click sensor check
        rospy.loginfo(f"[MoveArm] Debug bypass sensor mode: {self.debug_bypass_sensor}")

        self.robot = MobileManipulator()
        self.tp = None
        self.goal = None

        self.phase = "approach"

        self.blackboard = py_trees.blackboard.Client(name="blackboard")
        
        # Register the goal_key if it's not start_pos
        if self.goal_key != "start_pos":
            self.blackboard.register_key(key=self.goal_key, access=py_trees.common.Access.READ)
        
        # Always register start_pos since dropArm might use it
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)
        self.marker_pub = rospy.Publisher("/aruco_marker", Marker, queue_size=10)
        rospy.Subscriber('/turtlebot/swiftpro/vacuum_gripper/limit_switch_state', Bool, self.click_sensor_callback)

    def click_sensor_callback(self, msg):
        self.click_sensor_state = msg.data
        # rospy.loginfo(f"[MoveArm] Click sensor state updated: {self.click_sensor_state}")

    def initialise(self):
        self.tp = None
        self.phase = "approach"
        
        rospy.loginfo(f"[MoveArm] {self.name} initialising with goal_key='{self.goal_key}', start_pos_index={self.start_pos_index}")

        try:
            if self.goal_key == "start_pos":
                # Handle start_pos list like Orient does
                rospy.loginfo(f"[MoveArm] Reading start_pos list from blackboard...")
                start_pos_list = getattr(self.blackboard, "start_pos", [])
                rospy.loginfo(f"[MoveArm] Got start_pos_list: {start_pos_list}")
                
                if not isinstance(start_pos_list, list) or len(start_pos_list) == 0:
                    self.logger.warning(f"[MoveArm] Invalid or empty start_pos list: {start_pos_list}")
                    return
                
                # Use specified index or default to 0 (initial start position)
                index = self.start_pos_index if self.start_pos_index is not None else 0
                rospy.loginfo(f"[MoveArm] Using index {index} from start_pos list")
                
                if index >= len(start_pos_list):
                    self.logger.warning(f"[MoveArm] start_pos index {index} out of range (list size: {len(start_pos_list)})")
                    return
                
                goal_array = np.array(start_pos_list[index])
                rospy.loginfo(f"[MoveArm] Goal array from start_pos[{index}]: {goal_array}, size: {goal_array.size}")
                
                if goal_array.size != 3:
                    self.logger.warning(f"[MoveArm] Invalid start_pos[{index}]: {goal_array}")
                    return
                self.goal = goal_array.reshape(3, 1)
                rospy.loginfo(f"[MoveArm] Using start_pos[{index}]: {goal_array}")
                
            else:
                # Handle regular goal keys (aruco_goal, goal, etc.)
                rospy.loginfo(f"[MoveArm] Reading {self.goal_key} from blackboard...")
                goal = np.array(getattr(self.blackboard, self.goal_key))
                if goal.size != 3:
                    self.logger.warning(f"[MoveArm] Invalid {self.goal_key}: {goal}")
                    return
                self.goal = goal.reshape(3, 1)
                rospy.loginfo(f"[MoveArm] Using {self.goal_key}: {goal}")
                
        except Exception as e:
            rospy.logerr(f"[MoveArm] Failed to read {self.goal_key}: {e}")
            rospy.logerr(f"[MoveArm] Exception details: {type(e).__name__}: {str(e)}")
            import traceback
            rospy.logerr(f"[MoveArm] Full traceback: {traceback.format_exc()}")
            return

        approach_goal = self.goal.copy() 
        # approach_goal[1, 0] -= 0.05
        approach_goal[2, 0] += self.z_offset
        
        self.pub_marker(approach_goal)

        self.tasks = [
                # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.005, -1.5708, 0.005]), 0),
                # JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 1),
                # JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 2),
                # JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.01, -1.5708, 0.01]), 3),
                Position3D("Approach", approach_goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[approach_goal], tasks=self.tasks,
                               tolerance=self.tolerance, use_timer=False,
                               weight=[1e8, 1e8, 1, 1, 1, 1], caller="MoveArm")
        rospy.loginfo(f"[MoveArm] {self.name} TaskPriority initialized successfully for approach with goal: {approach_goal.flatten()}")
        rospy.loginfo(f"[MoveArm] {self.name} initialise() completed successfully")

    def pub_marker(self, goal):
        goal_marker = Marker()
        goal_marker.header.frame_id = "odom"
        goal_marker.header.stamp = rospy.Time.now()
        goal_marker.ns = "pickgoal"
        goal_marker.id = 100989
        goal_marker.type = Marker.SPHERE
        goal_marker.action = Marker.ADD
        goal_marker.pose.position.x = goal[0]
        goal_marker.pose.position.y = goal[1]
        goal_marker.pose.position.z = goal[2]
        goal_marker.pose.orientation.x = 0.0
        goal_marker.pose.orientation.y = 0.0
        goal_marker.pose.orientation.z = 0.0
        goal_marker.pose.orientation.w = 1.0
        goal_marker.scale.x = 0.02
        goal_marker.scale.y = 0.02
        goal_marker.scale.z = 0.02
        goal_marker.color.r = 0.0
        goal_marker.color.g = 1.0
        goal_marker.color.b = 0.0
        goal_marker.color.a = 1.0
        self.marker_pub.publish(goal_marker)

    def update(self):
        rospy.loginfo_throttle(1.0, f"[MoveArm] {self.name} update() called - goal_key: {self.goal_key}, tp: {self.tp is not None}, has_goal: {hasattr(self, 'goal')}")
        
        # Force re-initialization for dropArm that uses start_pos
        if self.goal_key == "start_pos":
            rospy.loginfo_throttle(1.0, f"[MoveArm] {self.name} is start_pos type, forcing re-init")
            self.tp = None
            
        if self.tp is None:
            rospy.loginfo(f"[MoveArm] {self.name} calling initialise() because tp is None")
            self.initialise()
            if self.tp is None:
                rospy.logerr(f"[MoveArm] {self.name} initialise() failed - tp is still None!")
                return py_trees.common.Status.FAILURE
            else:
                rospy.loginfo(f"[MoveArm] {self.name} initialise() succeeded!")
        
        # Debug: Show current goal info
        if hasattr(self, 'goal') and self.goal is not None:
            rospy.loginfo_throttle(2.0, f"[MoveArm] {self.name} working toward goal: {self.goal.flatten()}")
        else:
            rospy.logwarn_throttle(2.0, f"[MoveArm] {self.name} has no goal set!")

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        # CRITICAL: Add error norm and tolerance logging for debugging purposes only
        rospy.loginfo(f"[MoveArm] {self.name} Phase: {self.phase}, Error norm: {err_norm:.6f}, Tolerance: {self.tolerance:.6f}")
        
        # Also log current EE position for debugging
        try:
            T = self.tp.robot.getEETransform()
            current_ee_pos = T[:3, 3]
            rospy.loginfo_throttle(2.0, f"[MoveArm] {self.name} Current EE position: [{current_ee_pos[0]:.3f}, {current_ee_pos[1]:.3f}, {current_ee_pos[2]:.3f}]")
        except Exception as e:
            rospy.logwarn(f"[MoveArm] {self.name} Could not get EE transform: {e}")

        # Check for suction activation based on click sensor state during approach phase
        if self.phase == "approach" and (self.click_sensor_state or self.debug_bypass_sensor):
            rospy.loginfo(f"[MoveArm] Suction condition met - click_sensor: {self.click_sensor_state}, debug_bypass: {self.debug_bypass_sensor}")
            # Engage suction
            try:
                rospy.wait_for_service('/turtlebot/swiftpro/vacuum_gripper/set_pump', timeout=2)
                pump = rospy.ServiceProxy('/turtlebot/swiftpro/vacuum_gripper/set_pump', SetBool)
                result = pump(self.suction_on)
                if result.success:
                    rospy.loginfo("[MoveArm] Suction ON - (click sensor is True OR debug bypass is enabled)")
                    # Transition to lift after successful suction
                    lift_goal = self.goal.copy()
                    lift_goal[2, 0] -= self.z_offset
                    lift_goal[2, 0] -= self.z_lift
                    self.tasks = [
                        # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.005, -1.5708, 0.005]), 0),
                        # JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 1),
                        # JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 2),
                        # JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.01, -1.5708, 0.01]), 3),
                        Position3D("EE Position", lift_goal, self.robot, link=6)]
                    self.tp = TaskPriority(robot=self.robot, goals=[lift_goal], tasks=self.tasks,
                                           tolerance=self.tolerance, use_timer=False,
                                           weight=[100000, 100000, 1, 1, 1, 1], caller="MoveArm")
                    self.phase = "lift"
                    rospy.loginfo("[MoveArm] Switching to lift phase after suction.")
                    return py_trees.common.Status.RUNNING
                else:
                    rospy.logwarn("[MoveArm] Suction activation failed: " + result.message)
            except (rospy.ServiceException, rospy.ROSException) as e:
                rospy.logerr(f"[MoveArm] Suction call failed: {e}")
                return py_trees.common.Status.FAILURE
        elif self.phase == "approach":
            rospy.loginfo_throttle(1.0, f"[MoveArm] Suction not activated - click_sensor: {self.click_sensor_state} (must be True unless debug_bypass is enabled)")

        # Check if in lift phase to complete the behavior (without relying on err_norm)
        if self.phase == "lift":
            # Store lifted pose for MoveToBack
            lift_pose = self.goal.copy()
            lift_pose[2, 0] += self.z_offset + self.z_lift
            self.blackboard.register_key("lifted_pos", access=py_trees.common.Access.WRITE)
            self.blackboard.lifted_pos = lift_pose.flatten().tolist()

            rospy.loginfo("[MoveArm] Stored lifted_pos to blackboard.")
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.SUCCESS:
            self.tp.save_error_log("MoveArm")

    # def update(self):
    #     if self.tp is None:
    #         self.initialise()
    #         if self.tp is None:
    #             return py_trees.common.Status.FAILURE

    #     dq, err_norm = self.tp.run_control_step()
    #     self.tp.send_velocity(dq)

    #     if err_norm < self.tolerance:
    #         if self.phase == "approach":
    #             # Engage suction
    #             try:
    #                 rospy.wait_for_service('/turtlebot/swiftpro/vacuum_gripper/set_pump', timeout=2)
    #                 pump = rospy.ServiceProxy('/turtlebot/swiftpro/vacuum_gripper/set_pump', SetBool)
    #                 result = pump(self.suction_on)
    #                 if result.success:
    #                     rospy.loginfo("[MoveArm] Suction ON")
    #                 else:
    #                     rospy.logwarn("[MoveArm] Suction activation failed")
    #             except (rospy.ServiceException, rospy.ROSException) as e:
    #                 rospy.logerr(f"[MoveArm] Suction call failed: {e}")
    #                 return py_trees.common.Status.FAILURE

    #             # Transition to lift
    #             lift_goal = self.goal.copy()
    #             lift_goal[2, 0] += self.z_offset + self.z_lift
    #             self.tasks = [Position3D("Lift", lift_goal, self.robot, link=6)]
    #             self.tp = TaskPriority(robot=self.robot, goals=[lift_goal], tasks=self.tasks,
    #                                    tolerance=self.tolerance, use_timer=False,
    #                                    weight=[100000, 100000, 1, 1, 1, 1])
    #             self.phase = "lift"
    #             rospy.loginfo("[MoveArm] Switching to lift phase.")
    #             return py_trees.common.Status.RUNNING

    #         elif self.phase == "lift":
    #             return py_trees.common.Status.SUCCESS

    #     return py_trees.common.Status.RUNNING