import rospy
import numpy as np
import py_trees
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *

class MoveToBack(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveToBack", back_joints=None):
        super().__init__(name)
        self.back_joints = back_joints
        if back_joints is None:
            self.back_joints = [-1.57, -0.5, -0.5, -1.57]
        
        self.tolerance = 0.01
        self.current_idx = 0
        self.tp = None
        self.robot = MobileManipulator()
        self.goals = []
        self.blackboard = py_trees.blackboard.Client(name="MoveToBackBB")
        self.blackboard.register_key("lifted_pos", access=py_trees.common.Access.READ)
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)



    def setup(self):
        # Define tasks for moving joints to back position
        self.goals = [np.array([0, 0, 0])]  # Dummy goal for TaskPriority
        
        self.tasks = [
            JointPosition("Joint 1 Position", np.array([self.back_joints[0]]), self.robot, joint=0),
            JointPosition("Joint 2 Position", np.array([self.back_joints[1]]), self.robot, joint=1),
            JointPosition("Joint 3 Position", np.array([self.back_joints[2]]), self.robot, joint=2),
            # JointPosition("Joint 4 Position", np.array([self.back_joints[3]]), self.robot, joint=3),
        ]

        self.tp = TaskPriority(
            robot=self.robot,
            goals=self.goals,
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[1e8, 1e8, 1.0, 1.0, 1.0, 1.0],
            caller="MoveToBack"
        )
        return True

    def update(self):
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        T = self.tp.robot.getEETransform()
        rospy.loginfo(f"[MoveToBack] EE Position: x={T[0, 3]:.3f}, y={T[1, 3]:.3f}, z={T[2, 3]:.3f}")
        rospy.loginfo(f"[MoveToBack] Error norm: {err_norm:.6f}")

        task_errors = [np.linalg.norm(task.getError()) for task in self.tp.tasks]
        timestamp = rospy.get_time()

        if err_norm < self.tolerance:
            self.current_idx = (self.current_idx + 1) % len(self.goals)
            
            # Clear goals from blackboard
            self.blackboard.aruco_goal = []
            self.blackboard.goal = []
            rospy.loginfo("[MoveToBack] Reached back position. Blackboard cleared.")
            
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.SUCCESS:
            self.tp.save_error_log("MoveToBack")

# import rospy
# import numpy as np
# import py_trees
# from tp_manipulator import TaskPriority
# from mobilemanipulator import MobileManipulator
# from subtasks import *

# class MoveToBack(py_trees.behaviour.Behaviour):
#     def __init__(self, name="MoveToBack"):
#         super().__init__(name)
#         self.robot = MobileManipulator()
#         self.tp = None
#         self.tolerance = 0.01
#         self.goals = None

#         self.blackboard = py_trees.blackboard.Client(name="MoveToBackBB")
#         self.blackboard.register_key("lifted_pos", access=py_trees.common.Access.READ)
#         self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
#         self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)

#     def setup(self):
#         return True  # always succeeds

#     def update(self):
#         if self.tp is None:
#             if not self.blackboard.exists("lifted_pos"):
#                 rospy.logwarn("[MoveToBack] lifted_pos not set yet.")
#                 return py_trees.common.Status.RUNNING

#             lifted = np.array(self.blackboard.lifted_pos)
#             if lifted.size != 3:
#                 rospy.logwarn("[MoveToBack] Invalid lifted_pos.")
#                 return py_trees.common.Status.FAILURE

#             back_pos = lifted.copy()
#             back_pos[0] = -0.30
#             self.goals = [back_pos]
#             goal = back_pos.reshape(3, 1)

#             self.tasks = [
#                 JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 1),
#                 JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 2),
#                 JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 3),
#                 JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 4),
#                 JointLimits("Joint 5 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 5),
#                 JointLimits("Joint 6 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 6),
#                 JointPosition("Back1", np.array([0.0]), self.robot, joint=1),
#                 JointPosition("Back1", np.array([0.0]), self.robot, joint=2),
#                 Position3D("EE Back", goal, self.robot, link=6)
#             ]

#             self.tp = TaskPriority(
#                 robot=self.robot,
#                 goals=self.goals,
#                 tasks=self.tasks,
#                 tolerance=self.tolerance,
#                 use_timer=False,
#                 weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]
#             )
#             rospy.loginfo("[MoveToBack] TaskPriority initialized.")

#         dq, err_norm = self.tp.run_control_step()
#         self.tp.send_velocity(dq)

#         if err_norm < self.tolerance:
#             self.blackboard.aruco_goal = []
#             self.blackboard.goal = []
#             rospy.loginfo("[MoveToBack] Cleared goals.")
#             return py_trees.common.Status.SUCCESS
#         else:
#             return py_trees.common.Status.RUNNING


# class MoveToBack(py_trees.behaviour.Behaviour):
#     def __init__(self, name="MoveToBack"):
#         super().__init__(name)
#         self.robot = MobileManipulator()
#         self.tp = None
#         self.tolerance = 0.01
#         self.current_idx = 0
#         self.goals = []

#         self.blackboard = py_trees.blackboard.Client(name="MoveToBackBB")JointPosition("Back1", np.array([0.0]), self.robot, joint=1),
            # JointPosition("Back1", np.array([0.0]), self.robot, joint=2),
#         self.blackboard.register_key("lifted_pos", access=py_trees.common.Access.READ)
#         self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)
#         self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)

#     def setup(self):
#         if not self.blackboard.exists("lifted_pos"):
#             rospy.logwarn("[MoveToBack] lifted_pos not yet set.")
#             return False
        
#         lifted = np.array(self.blackboard.lifted_pos)
#         if lifted.size != 3:
#             rospy.logwarn("[MoveToBack] Invalid lifted_pos")
#             return False

#         # Set back goal: same y, z as lifted, x = -0.3
#         back_pos = lifted.copy()
#         back_pos[0] = -0.30
#         self.goals = [back_pos]
#         goal = back_pos.reshape(3, 1)

#         self.tasks = [
#             JointLimits("Joint 1 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 1),
#             JointLimits("Joint 2 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 2),
#             JointLimits("Joint 3 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 3),
#             JointLimits("Joint 4 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 4),
#             JointLimits("Joint 5 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 5),
#             JointLimits("Joint 6 limit", np.array([[0.0]]), np.array([0.5, 0.05, -0.5, 0.05]), 6),
#             JointPosition("Back1", np.array([0.0]), self.robot, joint=1),
#             JointPosition("Back2", np.array([0.0]), self.robot, joint=2),
#             Position3D("EE Back", goal, self.robot, link=6)
#         ]

#         self.tp = TaskPriority(
#             robot=self.robot,
#             goals=self.goals,
#             tasks=self.tasks,
#             tolerance=self.tolerance,
#             use_timer=False,
#             weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]
#         )
#         rospy.loginfo("[MoveToBack] TaskPriority initialized.")
#         return True

#     def update(self):
#         dq, err_norm = self.tp.run_control_step()
#         self.tp.send_velocity(dq)

#         if err_norm < self.tolerance:
#             self.current_idx = (self.current_idx + 1) % len(self.goals)

#             self.blackboard.goal = []
#             self.blackboard.aruco_goal = []
#             rospy.loginfo("[MoveToBack] Cleared goal and aruco_goal after reaching back.")

#             return py_trees.common.Status.SUCCESS

#         return py_trees.common.Status.RUNNING



# import numpy as np
# import py_trees
# import rospy
# from tp_manipulator import TaskPriority
# from mobilemanipulator import MobileManipulator
# from subtasks import *

# class MoveToBack(py_trees.behaviour.Behaviour):
#     def __init__(self, name="MoveToBack"):
#         super().__init__(name)
#         self.robot = MobileManipulator()
#         self.tp = None
#         self.tolerance = 0.01
#         self.goal = None

#         self.blackboard = py_trees.blackboard.Client(name="MoveToBackBB")
#         self.blackboard.register_key("lifted_pos", access=py_trees.common.Access.READ)
#         self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
#         self.blackboard.register_key("goal", access=py_trees.common.Access.WRITE)

#     def initialise(self):
#         self.tp = None

#         try:
#             lifted = np.array(self.blackboard.lifted_pos)
#             if lifted.size != 3:
#                 self.logger.warning("[MoveToBack] Invalid lifted_pos from blackboard.")
#                 return

#             back_goal = lifted.copy()
#             back_goal[0] = -0.30  # move arm behind robot
#             goal = back_goal.reshape(3, 1)

#             # self.tasks = [Position3D("Back Position", goal, self.robot, link=6)]
#             self.tasks = [
#             JointPosition("Back1", np.array([0.0]), self.robot, joint=1),
#             JointPosition("Back1", np.array([0.0]), self.robot, joint=2),
#             JointLimits(
#                 "Joint 1 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 1
#             ),

#             JointLimits(
#                 "Joint 2 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 2
#             ),
#             JointLimits(
#                 "Joint 3 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 3
#             ),

#             JointLimits(
#                 "Joint 4 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 4
#             ),
#             JointLimits(
#                 "Joint 5 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 5
#             ),

#             JointLimits(
#                 "Joint 6 limit",
#                 np.array([[0.0]]),
#                 np.array([0.5, 0.05, -0.5, 0.05]),
#                 6
#             ),
#             Position3D("Back", back_goal, self.robot, link=6)]

#             # self.tasks = [
#             #                 Position3D("Back", back_goal, self.robot, link=6),
#             #                 # JointPosition("Back1", np.array([-np.pi]), self.robot, joint=0),
#             #                 #   JointPosition("Back2", np.array([0.0]), self.robot, joint=2),
#             #                 #   JointPosition("Back3", np.array([0.0]), self.robot, joint=3),
#             #                 #   Position3D("Back", back_goal, self.robot, link=6)
#             #                   ]
#             self.tp = TaskPriority(robot=self.robot, goals=[goal], tasks=self.tasks,
#                                    tolerance=self.tolerance, use_timer=False,
#                                    weight=[100000, 100000, 1, 1, 1, 1])
#             rospy.loginfo("[MoveToBack] TaskPriority initialized with back goal.")

#         except Exception as e:
#             self.logger.error(f"[MoveToBack] Error reading lifted_pos: {e}")

#     def update(self):
#         if self.tp is None:
#             self.initialise()
#             if self.tp is None:
#                 return py_trees.common.Status.FAILURE

#         dq, err_norm = self.tp.run_control_step()
#         self.tp.send_velocity(dq)

#         if err_norm < self.tolerance:
#             # Clear blackboard goals now
#             self.blackboard.aruco_goal = []
#             self.blackboard.goal = []
#             rospy.loginfo("[MoveToBack] Cleared aruco_goal and goal.")
#             return py_trees.common.Status.SUCCESS

#         return py_trees.common.Status.RUNNING
