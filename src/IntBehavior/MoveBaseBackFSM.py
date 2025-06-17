import rospy
import py_trees
import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion

class MoveBaseBackFSM(py_trees.behaviour.Behaviour):
    def __init__(self, name="MoveBaseBack", tolerance=0.1, retreat_distance=0.3, max_linear_speed=0.4, max_angular_speed=0.7):
        super().__init__(name)
        self.tolerance = tolerance
        self.retreat_distance = retreat_distance  # Distance to move back along x-axis
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        
        self.state = "INIT"  # FSM states: INIT, RETREAT, DONE
        self.current_pose = None
        self.target_pose = None
        
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        rospy.loginfo(f"[{self.name}] Initialized with retreat distance: {self.retreat_distance}m")

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose
        orientation_q = self.current_pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (_, _, self.current_yaw) = euler_from_quaternion(orientation_list)

    def initialise(self):
        self.state = "INIT"
        self.target_pose = None
        rospy.loginfo(f"[{self.name}] FSM initialized to state: {self.state}")

    def compute_retreat_goal(self):
        if self.current_pose is None:
            rospy.logwarn(f"[{self.name}] No odometry data available to compute retreat goal")
            return False
        
        self.target_pose = self.current_pose.position
        # Move back by retreat_distance along the robot's current x-axis (forward direction, negative for retreat)
        self.target_pose.x -= self.retreat_distance * np.cos(self.current_yaw)
        self.target_pose.y -= self.retreat_distance * np.sin(self.current_yaw)
        rospy.loginfo(f"[{self.name}] Computed retreat goal: x={self.target_pose.x:.3f}, y={self.target_pose.y:.3f}")
        return True

    def update(self):
        if self.current_pose is None:
            rospy.logwarn_throttle(2.0, f"[{self.name}] Waiting for odometry data...")
            return py_trees.common.Status.RUNNING

        if self.state == "INIT":
            if self.compute_retreat_goal():
                self.state = "RETREAT"
                rospy.loginfo(f"[{self.name}] Transition to state: {self.state}")
            else:
                return py_trees.common.Status.RUNNING

        elif self.state == "RETREAT":
            # Calculate distance to target
            dx = self.target_pose.x - self.current_pose.position.x
            dy = self.target_pose.y - self.current_pose.position.y
            distance = np.sqrt(dx**2 + dy**2)
            rospy.loginfo_throttle(1.0, f"[{self.name}] Distance to retreat goal: {distance:.3f}m")

            if distance < self.tolerance:
                self.state = "DONE"
                rospy.loginfo(f"[{self.name}] Retreat goal reached. Transition to state: {self.state}")
                cmd = Twist()
                self.cmd_vel_pub.publish(cmd)  # Stop movement
                return py_trees.common.Status.SUCCESS
            else:
                # Compute direction to target
                target_yaw = np.arctan2(dy, dx)
                yaw_error = target_yaw - self.current_yaw
                if yaw_error > np.pi:
                    yaw_error -= 2 * np.pi
                elif yaw_error < -np.pi:
                    yaw_error += 2 * np.pi

                # Publish velocity command
                cmd = Twist()
                # Linear velocity (move backward if facing away from target)
                linear_speed = min(self.max_linear_speed, distance * 0.5)
                cmd.linear.x = linear_speed if abs(yaw_error) < 0.2 else 0.0
                # Angular velocity to align with target direction
                cmd.angular.z = min(self.max_angular_speed, max(-self.max_angular_speed, yaw_error * 2.0))
                self.cmd_vel_pub.publish(cmd)
                rospy.loginfo_throttle(2.0, f"[{self.name}] Moving back: linear={cmd.linear.x:.3f}, angular={cmd.angular.z:.3f}")
                return py_trees.common.Status.RUNNING

        elif self.state == "DONE":
            return py_trees.common.Status.SUCCESS

        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        if new_status != py_trees.common.Status.SUCCESS:
            cmd = Twist()
            self.cmd_vel_pub.publish(cmd)  # Stop movement on termination
            rospy.loginfo(f"[{self.name}] Stopped movement on termination") 