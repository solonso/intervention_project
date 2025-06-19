#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
import cv2.aruco as aruco
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import tf
import tf.transformations as tft
import py_trees

class ArucoDetector(py_trees.behaviour.Behaviour):
    def _init_(self, name="ArucoDetectorBehavior", marker_length=0.05):
        super()._init_(name)
        self.bridge = CvBridge()
        self.image = None
        self.camera_matrix = None
        self.dist_coeffs = None
        self.marker_length = marker_length
        
        # ArUco box dimensions from aruco_box.obj mesh file
        self.box_width = 0.07   # 7cm (X: -0.035 to +0.035)
        self.box_depth = 0.07   # 7cm (Y: -0.035 to +0.035)  
        self.box_height = 0.15  # 15cm (Z: -0.15 to 0.0)

        # Subscribers
        self.image_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/image_raw', Image, self.image_callback)
        self.info_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/camera_info', CameraInfo, self.camera_info_callback)

        # Publisher
        self.marker_pub = rospy.Publisher("/aruco_marker", Marker, queue_size=10)

        # TF listener
        self.tf_listener = tf.TransformListener()

        # ArUco detector
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
        self.parameters = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)

        # Object points for solvePnP
        half_len = self.marker_length / 2.0
        self.obj_points = np.array([
            [-half_len,  half_len, 0],
            [ half_len,  half_len, 0],
            [ half_len, -half_len, 0],
            [-half_len, -half_len, 0]
        ], dtype=np.float32)

        # Blackboard
        self.blackboard = py_trees.blackboard.Client(name="ArucoBlackboard", namespace=None)
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)
        self.blackboard.register_key("pick_goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("base_goal", access=py_trees.common.Access.WRITE)

    def image_callback(self, msg):
        try:
            self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr(f"Image conversion error: {e}")

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.dist_coeffs = np.array(msg.D)

    def update(self):
        if self.image is None or self.camera_matrix is None:
            rospy.logwarn("Waiting for image or camera info...")
            return py_trees.common.Status.RUNNING

        try:
            gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)

            if ids is not None:
                allowed_ids = {1, 31, 41, 71}
                for i in range(len(ids)):
                    marker_id = int(ids[i][0])
                    if marker_id not in allowed_ids:
                        continue
                    if self.dist_coeffs is None:
                        rospy.logwarn("dist_coeffs is None, skipping solvePnP")
                        continue
                    try:
                        retval, rvec, tvec = cv2.solvePnP(
                            self.obj_points, corners[i][0],
                            self.camera_matrix, self.dist_coeffs)

                        # Check orientation to filter out reflections
                        R, _ = cv2.Rodrigues(rvec)
                        # Compute the normal vector of the marker (z-axis in marker frame)
                        marker_normal = R[:, 2]
                        # Camera z-axis (looking direction) in camera frame is [0, 0, 1]
                        camera_z_axis = np.array([0, 0, 1])
                        # Compute dot product to see if marker is facing the camera
                        dot_product = np.dot(marker_normal, camera_z_axis)
                        # If dot product is positive, marker's z-axis is pointing towards camera (likely a reflection)
                        # We expect a negative dot product for a marker facing the camera
                        if dot_product > -0.5:  # Threshold to allow some tilt
                            rospy.loginfo(f"ID {ids[i][0]}: Skipped - Marker not facing camera (dot product: {dot_product:.2f})")
                            continue

                        # Transform from camera to odom/world
                        (trans, rot) = self.tf_listener.lookupTransform(
                            "odom", "realsense_color_frame", rospy.Time(0))

                        T_wc = tft.compose_matrix(translate=trans, angles=tft.euler_from_quaternion(rot))

                        # OpenCV to ROS rotation convention
                        R_cv2ros = np.array([
                            [0, 0, 1],
                            [-1, 0, 0],
                            [0, -1, 0]
                        ])

                        R_cm, _ = cv2.Rodrigues(rvec)
                        R_ros = R_cv2ros @ R_cm
                        tvec_ros = R_cv2ros @ tvec
                        distance = np.linalg.norm(tvec_ros)
                        if distance > 1.5:
                            rospy.loginfo(f"ID {ids[i][0]}: Skipped - Distance {distance:.2f} m > 2.0 m")
                            continue

                        T_cm = np.eye(4)
                        T_cm[:3, :3] = R_ros
                        T_cm[:3, 3] = tvec_ros.flatten()

                        T_wm = T_wc @ T_cm
                        pos = T_wm[:3, 3]
                        quat = tft.quaternion_from_matrix(T_wm)
                        aruco = pos.copy() 
                        pos[0] += 0.03
                        pos[2] = -0.298
                         
                        # Adjust Z from blackboard if available
                        # if hasattr(self.blackboard, "start_pos") and len(self.blackboard.start_pos) == 3:
                        #     pos[2] = self.blackboard.start_pos[2]
                        #     rospy.loginfo(f"[ArucoDetector] Adjusted Z to match start_pos: {pos[2]}")
                        # else:
                        #     rospy.logwarn(f"[ArucoDetector] No start_pos found. Using default Z: {pos[2]}")

                        rospy.loginfo(f"ID {ids[i][0]}: ArUco detected at = x:{aruco[0]:.3f}, y:{aruco[1]:.3f}, z:{aruco[2]:.3f} (top of box)")
                        rospy.loginfo(f"ID {ids[i][0]}: Pick goal position = x:{pos[0]:.3f}, y:{pos[1]:.3f}, z:{pos[2]:.3f}")
                        rospy.loginfo(f"ID {ids[i][0]}: Box center at Z = {aruco[2] - self.box_height/2:.3f}, Box bottom at Z = {aruco[2] - self.box_height:.3f}")
                        pick_goal =  pos.copy() 
                        # pick_goal[0] += +0.02
                        # pick_goal[2] += -0.03
                        # self.blackboard.set("pick_goal", pick_goal.tolist())
                        # base_goal =  pos.copy() 
                        # base_goal[0] += -0.1
                        # base_goal[2] += -0.1
                        # self.blackboard.set("base_goal", base_goal.tolist())
                       

                        # === RED BOX Marker (ArUco box with correct dimensions) ===
                        marker = Marker()
                        marker.header.frame_id = "odom"
                        marker.header.stamp = rospy.Time.now()
                        marker.ns = "aruco_box"
                        marker.id = int(ids[i][0])
                        marker.type = Marker.CUBE
                        marker.action = Marker.ADD
                        # Position box correctly - ArUco is on top surface, box extends downward from ArUco position
                        marker.pose.position.x = aruco[0]
                        marker.pose.position.y = aruco[1]
                        marker.pose.position.z = aruco[2] - self.box_height/2  # Box center is half-height below ArUco top surface
                        # Keep box upright (no rotation from detected ArUco orientation)
                        marker.pose.orientation.x = 0.0
                        marker.pose.orientation.y = 0.0
                        marker.pose.orientation.z = 0.0
                        marker.pose.orientation.w = 1.0
                        # Use actual box dimensions from mesh file
                        marker.scale.x = self.box_width   # 7cm
                        marker.scale.y = self.box_depth   # 7cm  
                        marker.scale.z = self.box_height  # 15cm
                        marker.color.r = 1.0
                        marker.color.g = 0.0
                        marker.color.b = 0.0
                        marker.color.a = 0.7  # Semi-transparent
                        self.marker_pub.publish(marker)

                        # === BLUE SQUARE Marker (actual ArUco marker on top of box) ===
                        aruco_marker = Marker()
                        aruco_marker.header.frame_id = "odom"
                        aruco_marker.header.stamp = rospy.Time.now()
                        aruco_marker.ns = "aruco_marker"
                        aruco_marker.id = 2000 + int(ids[i][0])
                        aruco_marker.type = Marker.CUBE
                        aruco_marker.action = Marker.ADD
                        aruco_marker.pose.position.x = aruco[0]
                        aruco_marker.pose.position.y = aruco[1]
                        aruco_marker.pose.position.z = aruco[2]  # Exactly at detected ArUco position (top of box)
                        # Use detected ArUco orientation for the marker itself
                        aruco_marker.pose.orientation.x = quat[0]
                        aruco_marker.pose.orientation.y = quat[1]
                        aruco_marker.pose.orientation.z = quat[2]
                        aruco_marker.pose.orientation.w = quat[3]
                        aruco_marker.scale.x = self.marker_length  # 5cm ArUco marker
                        aruco_marker.scale.y = self.marker_length  # 5cm ArUco marker
                        aruco_marker.scale.z = 0.002  # Very thin
                        aruco_marker.color.r = 0.0
                        aruco_marker.color.g = 0.0
                        aruco_marker.color.b = 1.0
                        aruco_marker.color.a = 1.0
                        self.marker_pub.publish(aruco_marker)

                        # # === GREEN SPHERE Marker (goal with Z offset) ===
                        

                        goal_marker = Marker()
                        goal_marker.header.frame_id = "odom"
                        goal_marker.header.stamp = rospy.Time.now()
                        goal_marker.ns = "pickgoal"
                        goal_marker.id = 1000 + int(ids[i][0])
                        goal_marker.type = Marker.SPHERE
                        goal_marker.action = Marker.ADD
                        goal_marker.pose.position.x = pick_goal[0]
                        goal_marker.pose.position.y = pick_goal[1]
                        goal_marker.pose.position.z = pick_goal[2]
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

                        # goal_marker = Marker()
                        # goal_marker.header.frame_id = "odom"
                        # goal_marker.header.stamp = rospy.Time.now()
                        # goal_marker.ns = "basegoal"
                        # goal_marker.id = 1000 + int(ids[i][0])
                        # goal_marker.type = Marker.SPHERE
                        # goal_marker.action = Marker.ADD
                        # goal_marker.pose.position.x = base_goal[0]
                        # goal_marker.pose.position.y = base_goal[1]
                        # goal_marker.pose.position.z = base_goal[2]
                        # goal_marker.pose.orientation.x = 0.0
                        # goal_marker.pose.orientation.y = 0.0
                        # goal_marker.pose.orientation.z = 0.0
                        # goal_marker.pose.orientation.w = 1.0
                        # goal_marker.scale.x = 0.02
                        # goal_marker.scale.y = 0.02
                        # goal_marker.scale.z = 0.02
                        # goal_marker.color.r = 0.0
                        # goal_marker.color.g = 1.0
                        # goal_marker.color.b = 0.0
                        # goal_marker.color.a = 1.0
                        # self.marker_pub.publish(goal_marker)

                        # Update blackboard
                        self.blackboard.aruco_goal = pos.tolist()
                        rospy.loginfo(f"Blackboard goal set to: {self.blackboard.aruco_goal}")
                        return py_trees.common.Status.SUCCESS

                    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                        rospy.logwarn("TF transform not available.")

        except Exception as e:
            rospy.logerr(f"Error in update: {e}")
            return py_trees.common.Status.FAILURE

        return py_trees.common.Status.RUNNING#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
import cv2.aruco as aruco
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import tf
import tf.transformations as tft
import py_trees

class ArucoDetector(py_trees.behaviour.Behaviour):
    def __init__(self, name="ArucoDetectorBehavior", marker_length=0.05):
        super().__init__(name)
        self.bridge = CvBridge()
        self.image = None
        self.camera_matrix = None
        self.dist_coeffs = None
        self.marker_length = marker_length
        
        # ArUco box dimensions from aruco_box.obj mesh file
        self.box_width = 0.07   # 7cm (X: -0.035 to +0.035)
        self.box_depth = 0.07   # 7cm (Y: -0.035 to +0.035)  
        self.box_height = 0.15  # 15cm (Z: -0.15 to 0.0)

        # Subscribers
        self.image_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/image_raw', Image, self.image_callback)
        self.info_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/camera_info', CameraInfo, self.camera_info_callback)

        # Publisher
        self.marker_pub = rospy.Publisher("/aruco_marker", Marker, queue_size=10)

        # TF listener
        self.tf_listener = tf.TransformListener()

        # ArUco detector
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
        self.parameters = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)

        # Object points for solvePnP
        half_len = self.marker_length / 2.0
        self.obj_points = np.array([
            [-half_len,  half_len, 0],
            [ half_len,  half_len, 0],
            [ half_len, -half_len, 0],
            [-half_len, -half_len, 0]
        ], dtype=np.float32)

        # Blackboard
        self.blackboard = py_trees.blackboard.Client(name="ArucoBlackboard", namespace=None)
        self.blackboard.register_key("aruco_goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("start_pos", access=py_trees.common.Access.READ)
        self.blackboard.register_key("pick_goal", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("base_goal", access=py_trees.common.Access.WRITE)

    def image_callback(self, msg):
        try:
            self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr(f"Image conversion error: {e}")

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.dist_coeffs = np.array(msg.D)

    def update(self):
        if self.image is None or self.camera_matrix is None:
            rospy.logwarn("Waiting for image or camera info...")
            return py_trees.common.Status.RUNNING

        try:
            gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)

            if ids is not None:
                allowed_ids = {1, 31, 41, 71}
                for i in range(len(ids)):
                    marker_id = int(ids[i][0])
                    if marker_id not in allowed_ids:
                        continue
                    if self.dist_coeffs is None:
                        rospy.logwarn("dist_coeffs is None, skipping solvePnP")
                        continue
                    try:
                        retval, rvec, tvec = cv2.solvePnP(
                            self.obj_points, corners[i][0],
                            self.camera_matrix, self.dist_coeffs)

                        # Check orientation to filter out reflections
                        R, _ = cv2.Rodrigues(rvec)
                        # Compute the normal vector of the marker (z-axis in marker frame)
                        marker_normal = R[:, 2]
                        # Camera z-axis (looking direction) in camera frame is [0, 0, 1]
                        camera_z_axis = np.array([0, 0, 1])
                        # Compute dot product to see if marker is facing the camera
                        dot_product = np.dot(marker_normal, camera_z_axis)
                        # If dot product is positive, marker's z-axis is pointing towards camera (likely a reflection)
                        # We expect a negative dot product for a marker facing the camera
                        if dot_product > -0.5:  # Threshold to allow some tilt
                            rospy.loginfo(f"ID {ids[i][0]}: Skipped - Marker not facing camera (dot product: {dot_product:.2f})")
                            continue

                        # Transform from camera to odom/world
                        (trans, rot) = self.tf_listener.lookupTransform(
                            "odom", "realsense_color_frame", rospy.Time(0))

                        T_wc = tft.compose_matrix(translate=trans, angles=tft.euler_from_quaternion(rot))

                        # OpenCV to ROS rotation convention
                        R_cv2ros = np.array([
                            [0, 0, 1],
                            [-1, 0, 0],
                            [0, -1, 0]
                        ])

                        R_cm, _ = cv2.Rodrigues(rvec)
                        R_ros = R_cv2ros @ R_cm
                        tvec_ros = R_cv2ros @ tvec
                        distance = np.linalg.norm(tvec_ros)
                        if distance > 1.5:
                            rospy.loginfo(f"ID {ids[i][0]}: Skipped - Distance {distance:.2f} m > 2.0 m")
                            continue

                        T_cm = np.eye(4)
                        T_cm[:3, :3] = R_ros
                        T_cm[:3, 3] = tvec_ros.flatten()

                        T_wm = T_wc @ T_cm
                        pos = T_wm[:3, 3]
                        quat = tft.quaternion_from_matrix(T_wm)
                        aruco = pos.copy() 
                        pos[0] += 0.03
                        pos[2] = -0.298
                         
                        # Adjust Z from blackboard if available
                        # if hasattr(self.blackboard, "start_pos") and len(self.blackboard.start_pos) == 3:
                        #     pos[2] = self.blackboard.start_pos[2]
                        #     rospy.loginfo(f"[ArucoDetector] Adjusted Z to match start_pos: {pos[2]}")
                        # else:
                        #     rospy.logwarn(f"[ArucoDetector] No start_pos found. Using default Z: {pos[2]}")

                        rospy.loginfo(f"ID {ids[i][0]}: ArUco detected at = x:{aruco[0]:.3f}, y:{aruco[1]:.3f}, z:{aruco[2]:.3f} (top of box)")
                        rospy.loginfo(f"ID {ids[i][0]}: Pick goal position = x:{pos[0]:.3f}, y:{pos[1]:.3f}, z:{pos[2]:.3f}")
                        rospy.loginfo(f"ID {ids[i][0]}: Box center at Z = {aruco[2] - self.box_height/2:.3f}, Box bottom at Z = {aruco[2] - self.box_height:.3f}")
                        pick_goal =  pos.copy() 
                        # pick_goal[0] += +0.02
                        # pick_goal[2] += -0.03
                        # self.blackboard.set("pick_goal", pick_goal.tolist())
                        # base_goal =  pos.copy() 
                        # base_goal[0] += -0.1
                        # base_goal[2] += -0.1
                        # self.blackboard.set("base_goal", base_goal.tolist())
                       

                        # === RED BOX Marker (ArUco box with correct dimensions) ===
                        marker = Marker()
                        marker.header.frame_id = "odom"
                        marker.header.stamp = rospy.Time.now()
                        marker.ns = "aruco_box"
                        marker.id = int(ids[i][0])
                        marker.type = Marker.CUBE
                        marker.action = Marker.ADD
                        # Position box correctly - ArUco is on top surface, box extends downward from ArUco position
                        marker.pose.position.x = aruco[0]
                        marker.pose.position.y = aruco[1]
                        marker.pose.position.z = aruco[2] - self.box_height/2  # Box center is half-height below ArUco top surface
                        # Keep box upright (no rotation from detected ArUco orientation)
                        marker.pose.orientation.x = 0.0
                        marker.pose.orientation.y = 0.0
                        marker.pose.orientation.z = 0.0
                        marker.pose.orientation.w = 1.0
                        # Use actual box dimensions from mesh file
                        marker.scale.x = self.box_width   # 7cm
                        marker.scale.y = self.box_depth   # 7cm  
                        marker.scale.z = self.box_height  # 15cm
                        marker.color.r = 1.0
                        marker.color.g = 0.0
                        marker.color.b = 0.0
                        marker.color.a = 0.7  # Semi-transparent
                        self.marker_pub.publish(marker)

                        # === BLUE SQUARE Marker (actual ArUco marker on top of box) ===
                        aruco_marker = Marker()
                        aruco_marker.header.frame_id = "odom"
                        aruco_marker.header.stamp = rospy.Time.now()
                        aruco_marker.ns = "aruco_marker"
                        aruco_marker.id = 2000 + int(ids[i][0])
                        aruco_marker.type = Marker.CUBE
                        aruco_marker.action = Marker.ADD
                        aruco_marker.pose.position.x = aruco[0]
                        aruco_marker.pose.position.y = aruco[1]
                        aruco_marker.pose.position.z = aruco[2]  # Exactly at detected ArUco position (top of box)
                        # Use detected ArUco orientation for the marker itself
                        aruco_marker.pose.orientation.x = quat[0]
                        aruco_marker.pose.orientation.y = quat[1]
                        aruco_marker.pose.orientation.z = quat[2]
                        aruco_marker.pose.orientation.w = quat[3]
                        aruco_marker.scale.x = self.marker_length  # 5cm ArUco marker
                        aruco_marker.scale.y = self.marker_length  # 5cm ArUco marker
                        aruco_marker.scale.z = 0.002  # Very thin
                        aruco_marker.color.r = 0.0
                        aruco_marker.color.g = 0.0
                        aruco_marker.color.b = 1.0
                        aruco_marker.color.a = 1.0
                        self.marker_pub.publish(aruco_marker)

                        # # === GREEN SPHERE Marker (goal with Z offset) ===
                        

                        goal_marker = Marker()
                        goal_marker.header.frame_id = "odom"
                        goal_marker.header.stamp = rospy.Time.now()
                        goal_marker.ns = "pickgoal"
                        goal_marker.id = 1000 + int(ids[i][0])
                        goal_marker.type = Marker.SPHERE
                        goal_marker.action = Marker.ADD
                        goal_marker.pose.position.x = pick_goal[0]
                        goal_marker.pose.position.y = pick_goal[1]
                        goal_marker.pose.position.z = pick_goal[2]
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

                        # goal_marker = Marker()
                        # goal_marker.header.frame_id = "odom"
                        # goal_marker.header.stamp = rospy.Time.now()
                        # goal_marker.ns = "basegoal"
                        # goal_marker.id = 1000 + int(ids[i][0])
                        # goal_marker.type = Marker.SPHERE
                        # goal_marker.action = Marker.ADD
                        # goal_marker.pose.position.x = base_goal[0]
                        # goal_marker.pose.position.y = base_goal[1]
                        # goal_marker.pose.position.z = base_goal[2]
                        # goal_marker.pose.orientation.x = 0.0
                        # goal_marker.pose.orientation.y = 0.0
                        # goal_marker.pose.orientation.z = 0.0
                        # goal_marker.pose.orientation.w = 1.0
                        # goal_marker.scale.x = 0.02
                        # goal_marker.scale.y = 0.02
                        # goal_marker.scale.z = 0.02
                        # goal_marker.color.r = 0.0
                        # goal_marker.color.g = 1.0
                        # goal_marker.color.b = 0.0
                        # goal_marker.color.a = 1.0
                        # self.marker_pub.publish(goal_marker)

                        # Update blackboard
                        self.blackboard.aruco_goal = pos.tolist()
                        rospy.loginfo(f"Blackboard goal set to: {self.blackboard.aruco_goal}")
                        return py_trees.common.Status.SUCCESS

                    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                        rospy.logwarn("TF transform not available.")

        except Exception as e:
            rospy.logerr(f"Error in update: {e}")
            return py_trees.common.Status.FAILURE

        return py_trees.common.Status.RUNNING