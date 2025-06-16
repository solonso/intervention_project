#!/usr/bin/env python
import rospy
import py_trees
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Bool
import numpy as np
import tf

# Import arm control modules
from src.tp_manipulator import TaskPriority
from src.mobilemanipulator import MobileManipulator
from src.subtasks import *

class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name, keep_arm_home=True, home_joints=None):
        super(Explore, self).__init__(name)
        self.cmd_pub = None
        self.rate = None
        # self.bridge_pub =  rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
        self.stitch_time = rospy.get_param("~stitch_time", 2)     # How often to stitch while scanning
        self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
        rospy.Timer(rospy.Duration(self.stitch_time), self.stitch_cb)

        self.sub = rospy.Subscriber("/filtered_cloud", PointCloud2, self._cb_cloud, queue_size=1)
        self.latest_cloud_msg = None
        self.scanning = False

        self.grid_map_sub = rospy.Subscriber("/projected_map", OccupancyGrid, self._cb_grid_map)
        self.projected_scan =  rospy.Publisher('/projected_scan', OccupancyGrid, queue_size=1)
        self.last_projected_scan = None

        self.odom_sub = rospy.Subscriber('/turtlebot/kobuki/odom', Odometry, self._cb_odom, queue_size=1)
        self.current_pose = None

        # Arm home maintenance
        self.keep_arm_home = keep_arm_home
        self.home_joints = home_joints
        if home_joints is None:
            self.home_joints = [1.57, -0.5, -0.5, 1.57]  # Safe home position
        
        # Arm control components
        self.robot = None
        self.arm_tp = None
        self.arm_initialized = False

    def setup_arm_home_control(self):
        """Setup TaskPriority controller for maintaining arm at home position"""
        if self.robot is None:
            self.robot = MobileManipulator()
        
        # Dummy goal for TaskPriority (not used for position control)
        goals = [np.array([0, 0, 0])]
        
        # Create tasks for joint position control
        tasks = [
            JointPosition("Joint 1 Position", np.array([self.home_joints[0]]), self.robot, joint=0),
            JointPosition("Joint 2 Position", np.array([self.home_joints[1]]), self.robot, joint=1),
            JointPosition("Joint 3 Position", np.array([self.home_joints[2]]), self.robot, joint=2),
            JointPosition("Joint 4 Position", np.array([self.home_joints[3]]), self.robot, joint=3),
        ]

        self.arm_tp = TaskPriority(
            robot=self.robot,
            goals=goals,
            tasks=tasks,
            tolerance=0.02,
            use_timer=False,  # We'll control manually
            weight=[1e8, 1e8, 1e8, 1e8, 1.0, 1.0],  # High priority on joint positions
            caller="Explore_ArmHome",
            damping=0.05
        )
        
        rospy.loginfo(f"[{self.name}] Arm home controller initialized with joints: {self.home_joints}")

    def maintain_arm_home(self):
        """Maintain arm at home position - call this during scanning"""
        if not self.keep_arm_home:
            return True
            
        if self.arm_tp is None:
            self.setup_arm_home_control()
            if self.arm_tp is None:
                rospy.logwarn(f"[{self.name}] Failed to initialize arm home controller")
                return False

        try:
            # Run control step
            dq, err_norm = self.arm_tp.run_control_step()
            self.arm_tp.send_velocity(dq)
            
            # Log status periodically
            rospy.loginfo_throttle(10.0, f"[{self.name}] Arm home maintenance - Error: {err_norm:.6f}")
            
            return True
        except Exception as e:
            rospy.logwarn(f"[{self.name}] Arm home maintenance error: {e}")
            return False

    def stop_arm_motion(self):
        """Stop all arm motion"""
        if self.arm_tp is not None:
            try:
                zero_dq = np.zeros((self.robot.getDOF(), 1))
                self.arm_tp.send_velocity(zero_dq)
                rospy.loginfo(f"[{self.name}] Stopped arm motion")
            except Exception as e:
                rospy.logwarn(f"[{self.name}] Error stopping arm motion: {e}")

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.rate = rospy.Rate(10)  # 10 Hz
    
    def _cb_grid_map(self, msg):
        self.last_projected_scan = msg

    def _cb_cloud(self, msg):
        if self.scanning:
            self.latest_cloud_msg = msg

    def _cb_odom(self, odom):
        _, _, yaw = tf.transformations.euler_from_quaternion([odom.pose.pose.orientation.x, 
                                                              odom.pose.pose.orientation.y,
                                                              odom.pose.pose.orientation.z,
                                                              odom.pose.pose.orientation.w])

        # Store current position (x, y, yaw) as a np.array in self.current_pose var.
        self.current_pose = np.array([(odom.pose.pose.position.x), 
                                      (odom.pose.pose.position.y), 
                                      yaw])

    def stitch_cb(self, event):
        if self.scanning  and self.latest_cloud_msg is not None:
            rospy.loginfo("Explorer: Stitching and publishing point cloud to OctoMap.")
            self.exploration_cloud_pub.publish(self.latest_cloud_msg) 
     
    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising rotation behavior.")
        # Reset rotation state for fresh start
        self.rotation_started = False
        self.scanning = False
        
        # Initialize arm home control if needed
        if self.keep_arm_home and not self.arm_initialized:
            self.setup_arm_home_control()
            self.arm_initialized = True

    def shortest_angular_distance(self, from_angle, to_angle):
        return np.arctan2(np.sin(to_angle - from_angle), np.cos(to_angle - from_angle))

        
    def update(self):
        """
        Rotate 360° using odometry-based tracking with proper angle wrapping handling.
        Also maintains arm at home position during scanning.
        """
        if self.current_pose is None:
            rospy.logwarn(f"{self.name}: No pose information available yet.")
            return py_trees.common.Status.RUNNING

        # Initialize rotation on first call
        if not hasattr(self, 'rotation_started') or not self.rotation_started:
            self.start_yaw = self.current_pose[2]
            self.total_rotation = 0.0
            self.previous_yaw = self.start_yaw
            self.scanning = True
            self.rotation_started = True
            self.start_time = rospy.Time.now()
            rospy.loginfo(f"{self.name}: Starting 360° rotation from yaw: {np.degrees(self.start_yaw):.1f}°")

        # Maintain arm at home position during scanning
        if self.keep_arm_home:
            arm_ok = self.maintain_arm_home()
            if not arm_ok:
                rospy.logwarn(f"{self.name}: Arm home maintenance failed, but continuing scan")

        # Continue rotation
        cmd = Twist()
        cmd.angular.z = -0.55  # Rotate counter-clockwise
        self.cmd_pub.publish(cmd)

        # Calculate angular change using shortest path
        current_yaw = self.current_pose[2]
        delta_yaw = self.shortest_angular_distance(self.previous_yaw, current_yaw)
        self.total_rotation += abs(delta_yaw)  # Accumulate absolute rotation
        self.previous_yaw = current_yaw

        # Check if completed full rotation (360° = 2π radians)
        if self.total_rotation >= 2 * np.pi - 0.1:  # Small tolerance for precision
            # Stop rotation
            cmd.angular.z = 0
            self.cmd_pub.publish(cmd)
            self.scanning = False
            self.rotation_started = False
            
            # Stop arm motion
            if self.keep_arm_home:
                self.stop_arm_motion()
            
            rospy.loginfo(f"{self.name}: Rotation completed! Total rotation: {np.degrees(self.total_rotation):.1f}°")
            return py_trees.common.Status.SUCCESS

        # Still rotating - log progress
        rospy.loginfo_throttle(2, f"{self.name}: Rotating... {np.degrees(self.total_rotation):.1f}° / 360°")
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        """
        Called when the behavior is stopped or transitions to another state.
        """
        cmd = Twist()
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        
        # Stop arm motion
        if self.keep_arm_home:
            self.stop_arm_motion()
            
        rospy.loginfo(f"{self.name}: Terminating behavior.")


if __name__ == '__main__':
    rospy.init_node('explore')
    # Create behavior instance
    explore = Explore(name="Explore360")

    # Run setup
    explore.setup()
    # Run one full tick manually
    # explore.tick_once()
    rospy.sleep(100)
    # Optional: run multiple ticks in a loop (only needed if behavior requires ticking) 
    while not rospy.is_shutdown():
        explore.tick_once()
        rospy.sleep(15)