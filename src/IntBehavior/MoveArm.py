import numpy as np
import py_trees
import rospy
from std_srvs.srv import SetBool
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *

class MoveArm(py_trees.behaviour.Behaviour):
    def __init__(self, name, suction_on=True, z_offset=-0.1, z_lift=-0.03, goal = np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011])):
        super().__init__(name)
        self.tolerance = 0.01
        self.z_offset = z_offset       # approach offset
        self.z_lift = z_lift           # lift offset after suction
        self.suction_on = suction_on
        self.goal = goal

        self.robot = MobileManipulator()
        self.tp = None
        # self.goal = None

        self.phase = "approach"

        self.blackboard = py_trees.blackboard.Client(name="blackboard")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.READ)

    def initialise(self):
        self.tp = None
        self.phase = "approach"

        try:
            # self.goal =  np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011]) #np.array([0.2267636983169091*5, -0.003391963579206585, -0.2791825008726011]) #np.array(self.blackboard.goal)
            # if goal.size != 3:
            #     self.logger.warning(f"[MoveArm] Invalid goal: {goal}")
            #     return
            self.goal = self.goal.reshape(3, 1)
        except Exception as e:
            self.logger.warning(f"[MoveArm] Failed to read goal: {e}")
            return

        approach_goal = self.goal.copy()
        approach_goal[2, 0] += self.z_offset

        self.tasks = [
            # JointLimits("Joint limits 1", np.array([-0.5, 0.2]), np.array([0.03, 0.05]), 2, self.robot),
            JointLimits("Joint limits 2", np.array([-0.5, 0.2]), np.array([0.03, 0.05]), 3, self.robot),
            Position3D("Approach", approach_goal, self.robot, link=6)]
        self.tp = TaskPriority(robot=self.robot, goals=[approach_goal], tasks=self.tasks,
                               tolerance=self.tolerance, use_timer=False,
                               weight=[100000, 100000, 1, 1, 1, 1])
        self.logger.info("[MoveArm] TaskPriority initialized for approach.")

    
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
    #                                 tolerance=self.tolerance, use_timer=False,
    #                                 weight=[100000, 100000, 1, 1, 1, 1])
    #             self.phase = "lift"
    #             rospy.loginfo("[MoveArm] Switching to lift phase.")
    #             return py_trees.common.Status.RUNNING

    #         elif self.phase == "lift":
    #             # Transition to back phase
    #             back_goal = self.goal.copy()
    #             back_goal[0, 0] = -0.30  # Move arm behind the robot
    #             back_goal[2, 0] += self.z_offset + self.z_lift  # Keep Z elevated

    #             self.tasks = [#Position3D("Back", back_goal, self.robot, link=6),
    #                           JointPosition("Back1", np.array([0.0]), self.robot, joint=1),
    #                           JointPosition("Back2", np.array([0.0]), self.robot, joint=2),
    #                           JointPosition("Back3", np.array([0.0]), self.robot, joint=3),
    #                           Position3D("Back", back_goal, self.robot, link=6)]
    #             self.tp = TaskPriority(robot=self.robot, goals=[back_goal], tasks=self.tasks,
    #                                 tolerance=self.tolerance, use_timer=False,
    #                                 weight=[100000, 100000, 1, 1, 1, 1])
    #             self.phase = "back"
    #             rospy.loginfo("[MoveArm] Switching to back phase.")
    #             return py_trees.common.Status.RUNNING

    #         elif self.phase == "back":
    #             # Clear blackboard goals
    #             self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
    #             self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
    #             self.blackboard.aruco_goal = []
    #             self.blackboard.goal = []
    #             rospy.loginfo("[MoveArm] Cleared aruco_goal and goal after moving to back.")
    #             return py_trees.common.Status.SUCCESS

    #     return py_trees.common.Status.RUNNING


    def update(self):
        if self.tp is None:
            self.initialise()
            if self.tp is None:
                return py_trees.common.Status.FAILURE

        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)
        T = self.tp.robot.getEETransform()
        print(f"Current EE Arm position: {T[0, 3]}, {T[1, 3]}, {T[2, 3]}")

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
                lift_goal[2, 0] += self.z_offset + self.z_lift
                self.tasks = [ #JointPosition("J1", np.array([-0.5]), self.robot, joint=1),
                #             JointPosition("Back1", np.array([-0.5]), self.robot, joint=2),
                            Position3D("Lift", lift_goal, self.robot, link=6)]
                self.tp = TaskPriority(robot=self.robot, goals=[lift_goal], tasks=self.tasks,
                                       tolerance=self.tolerance, use_timer=False,
                                       weight=[100000, 100000, 1, 1, 1, 1])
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
