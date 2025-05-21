import rospy
import numpy as np
import py_trees
from tp_manipulator import TaskPriority
from mobilemanipulator import MobileManipulator
from subtasks import *

class MoveToHome(py_trees.behaviour.Behaviour):
    def __init__(self, name, goals = [np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011])]):
        super().__init__(name)
        self.goals = goals
        self.tolerance = 0.01
        self.current_idx = 0
        self.robot = MobileManipulator()
        self.tp = None

        self.saved_once = False

        self.blackboard = py_trees.blackboard.Client(name="MoveToHome")
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("reset_home", access=py_trees.common.Access.READ)

    def initialise(self):
        if self.blackboard.reset_home:
            rospy.loginfo("[MoveToHome] Resetting home pose to default.")
            self.current_idx = 0
            self.saved_once = False

        goal = self.goals[self.current_idx].reshape(3, 1)

        self.tasks = [
            JointPosition("Back1", np.array([-0.5]), self.robot, joint=1),
            JointPosition("Back2", np.array([-0.5]), self.robot, joint=2),
            Position3D("EE Position", goal, self.robot, link=6)
        ]

        self.tp = TaskPriority(
            robot=self.robot,
            goals=[goal],
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]
        )

    def update(self):
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        T = self.tp.robot.getEETransform()
        print(f"[MoveToHome] Current EE position: {T[0, 3]}, {T[1, 3]}, {T[2, 3]}")

        if err_norm < self.tolerance:
            self.current_idx = (self.current_idx + 1) % len(self.goals)

            if not self.saved_once:
                self.blackboard.start_pos = self.goals[0].tolist()
                rospy.loginfo(f"[MoveToHome] start_pos saved: {self.blackboard.start_pos}")
                self.saved_once = True

            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING



# import rospy
# import numpy as np
# import py_trees
# from tp_manipulator import TaskPriority
# from mobilemanipulator import MobileManipulator
# from subtasks import *

# class MoveToHome(py_trees.behaviour.Behaviour):
#     def __init__(self, name, goals = [np.array([-0.2267636983169091, -0.003391963579206585, -0.2791825008726011])]):
#         super().__init__(name)
#         self.goals = goals
#         self.tolerance = 0.01
#         self.current_idx = 0
#         self.robot = MobileManipulator()
#         self.tp = None

#     def setup(self):
#         goal = self.goals[self.current_idx].reshape(3, 1)
#         # self.tasks = [Position3D("EE Position", goal, self.robot, link=6)]
#         self.tasks = [
#             JointPosition("Back1", np.array([-0.5]), self.robot, joint=1),
#             JointPosition("Back2", np.array([-0.5]), self.robot, joint=2),     
#             Position3D("EE Position", goal, self.robot, link=6)] 
#         self.tp = TaskPriority(robot=self.robot, goals=self.goals, tasks=self.tasks,\
#                                tolerance=self.tolerance, use_timer=False, \
#                                weight=[100000000.0, 100000000.0, 1.0, 1.0, 1.0, 1.0]

#                               )
#         return True
    
#     def update(self):
#         dq, err_norm = self.tp.run_control_step()
#         self.tp.send_velocity(dq)
#         T = self.tp.robot.getEETransform()
#         print(f"Current EE Home position: {T[0, 3]}, {T[1, 3]}, {T[2, 3]}")

#         if err_norm < self.tolerance:
#             self.current_idx = (self.current_idx + 1) % len(self.goals)

#             # Save start_pos directly (no TF needed)
#             # self.blackboard = py_trees.blackboard.Client(name="MoveToHome")
#             # self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
#             # self.blackboard.start_pos = self.goals[0].tolist()
#             # rospy.loginfo(f"[MoveToHome] start_pos saved: {self.blackboard.start_pos}")


#             if not hasattr(self, 'saved_once') or not self.saved_once:
#                 self.blackboard = py_trees.blackboard.Client(name="MoveToHome")
#                 self.blackboard.register_key("start_pos", access=py_trees.common.Access.WRITE)
#                 self.blackboard.start_pos = self.goals[0].tolist()
#                 rospy.loginfo(f"[MoveToHome] start_pos saved: {self.blackboard.start_pos}")
#                 self.saved_once = True


#             return py_trees.common.Status.SUCCESS
#         else:
#             return py_trees.common.Status.RUNNING