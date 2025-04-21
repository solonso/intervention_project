#!/usr/bin/env python
import rospy
import numpy as np
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker
from tasks import Position3D, JointPositionN  # Your task definitions
from manipulator import Manipulator        # Your updated manipulator class
from common import *

class TaskPriority:
    def __init__(self):
        # Define a set of goal positions (in [x,y,z] in the manipulator base frame)
        self.goals = [
            np.array([0.1853, 0.1502, -0.1230]),
            np.array([0.1701, 0.1561, -0.161]),
            np.array([0.20,   0.1968, -0.1000]),
            np.array([0.0656, 0.1760, -0.055])
        ]
        self.goal_idx = 0
        self.wait_counter = 0
        self.goal_wait_steps = 100

        # Initialize publishers for joint commands, EE pose, goal pose, and visualization marker
        self.vel_pub = rospy.Publisher("/swiftpro/joint_velocity_controller/command", 
                                       Float64MultiArray, queue_size=10)
        self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
        self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)

    def solve_task_priority(self, tasks, robot):
        """
        Solve inverse kinematics using task-priority control.
        Each task computes its own error, desired velocity, etc.
        """

        # T = robot.kinematics_chain()
        # J = robot.Jacobian_chain()
        dof = robot.q.shape[0]
        dq = np.zeros((dof, 1))
        P = np.eye(dof)  # Initial null-space projector

        for task in tasks:
            task.update(robot)  # Update task data from the robot state
            J = task.getJacobian()         # Task Jacobian (6xN or 3xN)
            err = task.getError()          # Task error (6x1 or 3x1)
            J_bar = J @ P
            dq = dq + DLS(J_bar, 0.1) @ (err - J @ dq)  # Damped Least Squares
            P = P - np.linalg.pinv(J_bar) @ J_bar  # Update null-space projector
            # K = task.getK()                # Gain matrix
            # FF = task.getFeedForwardVelocity()  # Feedforward (optional)

            # J_eff = J @ P
            # if np.linalg.matrix_rank(J_eff) > 0:
            #     J_pinv = np.linalg.pinv(J_eff)
            #     dq += J_pinv @ (K @ err + FF)
            #     P = P @ (np.eye(dof) - J_pinv @ J_eff)  # Update null-space projector
        return dq

    def visualize_goal(self, goal):
        """
        Publish goal as a PoseStamped and as a Marker for visualization.
        """
        # Publish PoseStamped for the goal position
        pose = PoseStamped()
        pose.header.frame_id = "swiftpro/manipulator_base_link"
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = goal.flatten()
        self.goal_pub.publish(pose)

        # Publish a small sphere marker at the goal location
        marker = Marker()
        marker.header.frame_id = "swiftpro/manipulator_base_link"
        marker.header.stamp = rospy.Time.now()
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = goal.flatten()
        marker.scale.x = marker.scale.y = marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

    def publish_EE_pose(self, robot):
        """
        Publish the current end-effector pose as a PoseStamped.
        """
        T = robot.getEETransform()
        # Compute quaternion from rotation matrix (using scipy)
        from scipy.spatial.transform import Rotation as R
        quat = R.from_matrix(T[:3, :3]).as_quat()
        p = PoseStamped()
        p.header.frame_id = "swiftpro/manipulator_base_link"
        p.header.stamp = rospy.Time.now()
        p.pose.position.x, p.pose.position.y, p.pose.position.z = T[0, 3], T[1, 3], T[2, 3]
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = quat
        self.pose_EE_pub.publish(p)

def main():
    rospy.init_node('task_priority_node', anonymous=True)
    
    # Initialize robot manipulator
    robot = Manipulator()
    robot.update(0.0, 0.0)
    
    resolver = TaskPriority()

    # Initialize the Position3D task with the first goal.
    # We assume Position3D has an attribute "desired" that holds its desired EE position.
    current_goal = resolver.goals[resolver.goal_idx].reshape(3, 1)
    task1 = Position3D("EE Position", current_goal, robot, link=4)
    tasks = [task1]  # You can add more tasks (e.g., joint posture) as secondary tasks

    rate = rospy.Rate(20)  # 20 Hz control loop
    dt = 1.0 / 20.0

    while not rospy.is_shutdown():
        # Update task goal with current desired position
        current_goal = resolver.goals[resolver.goal_idx].reshape(3, 1)
        task1.sigma_d = current_goal  # Update desired position in the task

        # Solve task priority controller for joint velocities
        dq = resolver.solve_task_priority(tasks, robot)
        robot.update(dq, dt)
        
        # Publish joint velocity command
        vel_msg = Float64MultiArray()
        vel_msg.data = dq.flatten().tolist()
        resolver.vel_pub.publish(vel_msg)
        
        # Publish end-effector pose for visualization
        resolver.publish_EE_pose(robot)
        resolver.visualize_goal(current_goal)

        # Check if the task error is below threshold
        error = task1.getError()
        print(error)
        if np.linalg.norm(error) < 0.01:
            resolver.wait_counter += 1
            if resolver.wait_counter >= resolver.goal_wait_steps:
                resolver.goal_idx = (resolver.goal_idx + 1) % len(resolver.goals)
                resolver.wait_counter = 0
        else:
            resolver.wait_counter = 0

        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass


# #!/usr/bin/env python
# import rospy
# import numpy as np
# from std_msgs.msg import Float64MultiArray
# from geometry_msgs.msg import PoseStamped
# from visualization_msgs.msg import Marker
# from tasks import Position3D, JointPositionN
# from manipulator import Manipulator  # Updated path if renamed

# class TaskPriority:
#     def __init__(self):
        
#         self.goals = [
#             np.array([0.1853, 0.1502, -0.1230]),
#             np.array([0.1701, 0.1561, -0.161]),
#             np.array([0.20, 0.1968, -0.1000]),
#             np.array([0.0656, 0.1760, -0.055]),
#         ]

#         self.goal_idx = 0
#         self.wait_counter = 0
#         self.goal_wait_steps = 100

#         # Publishers
#         self.vel_pub = rospy.Publisher(
#             "/swiftpro/joint_velocity_controller/command", 
#             Float64MultiArray, queue_size=10
#         )
#         self.pose_EE_pub = rospy.Publisher('pose_EE', PoseStamped, queue_size=10)
#         self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
#         self.marker_pub = rospy.Publisher('visualization_marker', Marker, queue_size=10)

#     def solve_task_priority(self, tasks, robot):
#         """
#         Solve inverse kinematics using task-priority control.
#         """
#         dof = robot.q.shape[0]
#         dq = np.zeros((dof, 1))
#         P = np.eye(dof)  # Initial null-space projector

#         for task in tasks:
#             task.update(robot)
#             J = task.getJacobian()         # Task Jacobian (6xN)
#             err = task.getError()          # Task error (6x1 or 3x1)
#             K = task.getK()                # Gain matrix
#             FF = task.getFeedForwardVelocity()  # Feedforward (optional)

#             J_eff = J @ P
#             if np.linalg.matrix_rank(J_eff) > 0:
#                 J_pinv = np.linalg.pinv(J_eff)
#                 dq += J_pinv @ (K @ err + FF)
#                 P = P @ (np.eye(dof) - J_pinv @ J_eff)  # Update projector
#         return dq

# def main():
#     rospy.init_node('task_priority_node', anonymous=True)

#     # Initialize the manipulator with default joint angles
#     robot = Manipulator()
#     robot.update(0.0, 0.0)
#     # Task 1: End-effector position control
#     desired_pos = np.array([[0.3], [0.2], [0.1]])  # [x, y, z]
#     task1 = Position3D("EE Position", desired_pos, robot, link=3)

#     # Task 2 (optional): Joint centering task
#     # desired_joints = np.zeros((robot.q.shape[0], 1))
#     # task2 = JointPositionN("Joint Centering", desired_joints, robot)

#     tasks = [task1]  # Add task2 for secondary priority

#     resolver = TaskPriority()
#     rate = rospy.Rate(20)
#     dt = 1.0 / 20.0

#     while not rospy.is_shutdown():
#         dq = resolver.solve_task_priority(tasks, robot)
#         robot.update(dq, dt)

#         # Publish joint velocities
#         msg = Float64MultiArray()
#         msg.data = dq.flatten().tolist()
#         resolver.vel_pub.publish(msg)

#         # Optional: Publish EE pose and goal pose
#         # You could format this using robot.getEETransform()

#         rate.sleep()

# if __name__ == '__main__':
#     try:
#         main()
#     except rospy.ROSInterruptException:
#         pass
