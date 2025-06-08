import numpy as np
import py_trees
import rospy
from std_srvs.srv import SetBool
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *
from visualization_msgs.msg import Marker

class MoveArm(py_trees.behaviour.Behaviour):
    def __init__(self, name, suction_on=True, z_offset=-0.1, z_lift=-0.03, goal_key="goal"):
        super().__init__(name)
        self.tolerance = 0.01
        self.z_offset = z_offset       # approach offset
        self.z_lift = z_lift           # lift offset after suction
        self.suction_on = suction_on
        self.goal_key = goal_key

        self.robot = MobileManipulator()
        self.tp = None
        self.goal = None

        self.phase = "approach"

        self.blackboard = py_trees.blackboard.Client(name="blackboard")
        self.blackboard.register_key(key=self.goal_key, access=py_trees.common.Access.READ)
        self.marker_pub = rospy.Publisher("/aruco_marker", Marker, queue_size=10)

    def initialise(self):
        self.tp = None
        self.phase = "approach"

        try:
            goal = np.array(getattr(self.blackboard, self.goal_key))
            if goal.size != 3:
                self.logger.warning(f"[MoveArm] Invalid goal: {goal}")
                return
            self.goal = goal.reshape(3, 1)
        except Exception as e:
            self.logger.warning(f"[MoveArm] Failed to read goal: {e}")
            return

        approach_goal = self.goal.copy()
        approach_goal[1, 0] +=0.05
        approach_goal[2, 0] += self.z_offset
        
        self.pub_marker(approach_goal)

        self.tasks = [
                # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.005, -1.5708, 0.005]), 0),
                JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 1),
                JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 2),
                JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.01, -1.5708, 0.01]), 3),
                Position3D("Approach", approach_goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[approach_goal], tasks=self.tasks,
                               tolerance=self.tolerance, use_timer=False,
                               weight=[1e8, 1e8, 1, 1, 1, 1], caller="MoveArm")
        self.logger.info("[MoveArm] TaskPriority initialized for approach.")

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
        if self.tp is None:
            self.initialise()
            if self.tp is None:
                return py_trees.common.Status.FAILURE

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        if err_norm < self.tolerance:
            if self.phase == "approach":
                # Engage suction
                try:
                    rospy.wait_for_service('/turtlebot/swiftpro/vacuum_gripper/set_pump', timeout=2)
                    pump = rospy.ServiceProxy('/turtlebot/swiftpro/vacuum_gripper/set_pump', SetBool)
                    result = pump(self.suction_on)
                    if result.success:
                        rospy.loginfo("[MoveArm] Suction ON")
                    else:
                        rospy.logwarn("[MoveArm] Suction activation failed")
                except (rospy.ServiceException, rospy.ROSException) as e:
                    rospy.logerr(f"[MoveArm] Suction call failed: {e}")
                    return py_trees.common.Status.FAILURE

                # Transition to lift
                lift_goal = self.goal.copy()
                # lift_goal[2, 0] += self.z_offset + self.z_lift
                lift_goal[2, 0] -= self.z_offset
                lift_goal[2, 0] -= self.z_lift
                self.tasks = [
                    # JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([1.5708, 0.005, -1.5708, 0.005]), 0),
                    JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 1),
                    JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.05, 0.01, -1.5708, 0.01]), 2),
                    JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([1.5708, 0.01, -1.5708, 0.01]), 3),
                    Position3D("EE Position", lift_goal, self.robot, link=6)]
                    # Position3D("Lift", lift_goal, self.robot, link=6)]
                self.tp = TaskPriority(robot=self.robot, goals=[lift_goal], tasks=self.tasks,
                                       tolerance=self.tolerance, use_timer=False,
                                       weight=[100000, 100000, 1, 1, 1, 1], caller="MoveArm")
                self.phase = "lift"
                rospy.loginfo("[MoveArm] Switching to lift phase.")
                return py_trees.common.Status.RUNNING

            # elif self.phase == "lift":
            #     # Clear both goals from blackboard
            #     self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
            #     self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
            #     self.blackboard.aruco_goal = []
            #     self.blackboard.goal = []
            #     rospy.loginfo("[MoveArm] Cleared aruco_goal and goal after lift.")
            #     return py_trees.common.Status.SUCCESS

            elif self.phase == "lift":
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