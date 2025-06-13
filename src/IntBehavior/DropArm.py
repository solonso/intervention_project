import rospy
import numpy as np
import py_trees
from std_srvs.srv import SetBool
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *

class DropArm(py_trees.behaviour.Behaviour):
    def __init__(self, name, suction_on=False, drop_joints=None, home_joints=None):
        super().__init__(name)
        self.suction_on = suction_on
        
        # Default drop position joints (can be customized)
        self.drop_joints = drop_joints
        if drop_joints is None:
            self.drop_joints = [0.0, -0.5, -0.5, 0.0]  # Drop position
            
        # Home position joints (should match retry_home_intervention_2)
        self.home_joints = home_joints  
        if home_joints is None:
            self.home_joints = [1.57, -0.5, -0.5, 1.57]  # Home position

        self.goals = [np.array([0, 0, 0])]
        self.tolerance = 0.01
        self.robot = MobileManipulator()
        self.tp = None
        self.phase = "drop"  # "drop" -> "suction_off" -> "home"

    def setup_drop_phase(self):
        """Setup tasks for moving to drop position"""
        self.tasks = [
            JointPosition("Drop Joint 1", np.array([self.drop_joints[0]]), self.robot, joint=0),
            JointPosition("Drop Joint 2", np.array([self.drop_joints[1]]), self.robot, joint=1),
            JointPosition("Drop Joint 3", np.array([self.drop_joints[2]]), self.robot, joint=2),
            JointPosition("Drop Joint 4", np.array([self.drop_joints[3]]), self.robot, joint=3),
        ]

        self.tp = TaskPriority(
            robot=self.robot,
            goals=self.goals,
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[1e8, 1e8, 1e8, 1e8, 1.0, 1.0],
            caller="DropArm_Drop"
        )
        rospy.loginfo(f"[DropArm] Setup drop phase with joints: {self.drop_joints}")

    def setup_home_phase(self):
        """Setup tasks for moving back to home position"""
        self.tasks = [
            JointPosition("Home Joint 1", np.array([self.home_joints[0]]), self.robot, joint=0),
            JointPosition("Home Joint 2", np.array([self.home_joints[1]]), self.robot, joint=1),
            JointPosition("Home Joint 3", np.array([self.home_joints[2]]), self.robot, joint=2),
            JointPosition("Home Joint 4", np.array([self.home_joints[3]]), self.robot, joint=3),
        ]

        self.tp = TaskPriority(
            robot=self.robot,
            goals=self.goals,
            tasks=self.tasks,
            tolerance=self.tolerance,
            use_timer=False,
            weight=[1e8, 1e8, 1e8, 1e8, 1.0, 1.0],
            caller="DropArm_Home"
        )
        rospy.loginfo(f"[DropArm] Setup home phase with joints: {self.home_joints}")

    def initialise(self):
        """Initialize behavior - start with drop phase"""
        self.phase = "drop"
        self.setup_drop_phase()
        rospy.loginfo(f"[DropArm] {self.name} initializing - starting drop phase")

    def turn_off_suction(self):
        """Turn off suction"""
        try:
            rospy.wait_for_service('/turtlebot/swiftpro/vacuum_gripper/set_pump', timeout=2)
            pump = rospy.ServiceProxy('/turtlebot/swiftpro/vacuum_gripper/set_pump', SetBool) 
            result = pump(False)  # Turn off suction
            if result.success:
                rospy.loginfo("[DropArm] Suction OFF - object dropped")
                return True
            else:
                rospy.logwarn("[DropArm] Suction deactivation failed")
                return False
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logerr(f"[DropArm] Suction call failed: {e}")
            return False

    def update(self):
        if self.tp is None:
            self.initialise()
            if self.tp is None:
                return py_trees.common.Status.FAILURE

        # Run control step
        dq, err_norm = self.tp.run_control_step()
        self.tp.send_velocity(dq)

        # Get current joint positions for debugging
        current_joints = self.robot.q
        rospy.loginfo_throttle(1.0, f"[DropArm] Phase: {self.phase}, Error: {err_norm:.6f}")
        rospy.loginfo_throttle(2.0, f"[DropArm] Current joints: {current_joints.flatten()}")

        # Check if current phase is complete
        if err_norm < self.tolerance:
            if self.phase == "drop":
                # Drop phase complete - turn off suction
                rospy.loginfo("[DropArm] Drop position reached, turning off suction...")
                if self.turn_off_suction():
                    self.phase = "suction_off"
                    rospy.sleep(0.5)  # Brief pause after dropping
                    rospy.loginfo("[DropArm] Moving to home position...")
                    self.setup_home_phase()
                    return py_trees.common.Status.RUNNING
                else:
                    rospy.logerr("[DropArm] Failed to turn off suction")
                    return py_trees.common.Status.FAILURE
                    
            elif self.phase == "suction_off":
                # Home phase complete - behavior successful
                rospy.loginfo("[DropArm] Successfully returned to home position")
                return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status == py_trees.common.Status.SUCCESS:
            if self.tp:
                self.tp.save_error_log("DropArm")
        rospy.loginfo(f"[DropArm] {self.name} terminated with status: {new_status}") 