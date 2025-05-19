#!/usr/bin/env python

import rospy
import numpy as np
import cv2
import cv2.aruco as aruco
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Pose, PoseArray, Point, Quaternion
from cv_bridge import CvBridge
import tf
import tf.transformations as tft
from geometry_msgs.msg import PoseStamped


class ArucoDetector:
    def __init__(self):
        rospy.init_node('aruco_detector_node')

        self.bridge = CvBridge()

        # Camera calibration
        self.camera_matrix = None
        self.dist_coeffs = None

        # TF listener
        self.tf_listener = tf.TransformListener()

        # Subscribers
        rospy.Subscriber('/turtlebot/kobuki/realsense/color/image_raw', Image, self.image_callback)
        rospy.Subscriber('/turtlebot/kobuki/realsense/color/camera_info', CameraInfo, self.camera_info_callback)

        # Publisher
        self.pose_array_pub = rospy.Publisher('/aruco/poses_world', PoseArray, queue_size=10)

        # ArUco setup
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
        self.parameters = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)
        self.marker_length = 0.05  # in meters

        # Predefine marker 3D object points
        half_len = self.marker_length / 2.0
        self.obj_points = np.array([
            [-half_len,  half_len, 0],
            [ half_len,  half_len, 0],
            [ half_len, -half_len, 0],
            [-half_len, -half_len, 0]
        ], dtype=np.float32)

        self.aruco_pose_pub = rospy.Publisher("/aruco_pose", PoseStamped, queue_size=10)
        self.tf_broadcaster = tf.TransformBroadcaster()

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.dist_coeffs = np.array(msg.D)

    def image_callback(self, msg):
        if self.camera_matrix is None:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray)

        if ids is not None:
            aruco.drawDetectedMarkers(frame, corners, ids)

            pose_array = PoseArray()
            pose_array.header.stamp = rospy.Time.now()
            pose_array.header.frame_id = "turtlebot/kobuki/base_footprint"

            for i in range(len(ids)):
                try:
                    retval, rvec, tvec = cv2.solvePnP(
                        self.obj_points, corners[i][0],
                        self.camera_matrix, self.dist_coeffs)

                    (trans, rot) = self.tf_listener.lookupTransform(
                        "turtlebot/kobuki/base_footprint", "realsense_color_optical_frame", rospy.Time(0))
                    
                    T_wc = tft.compose_matrix(translate=trans, angles=tft.euler_from_quaternion(rot))

                    R_cv2ros = np.array([
                        [0, 0, 1],
                        [-1, 0, 0],
                        [0, -1, 0]
                    ])

                    R_cm, _ = cv2.Rodrigues(rvec)
                    R_ros = R_cv2ros @ R_cm
                    tvec_ros = R_cv2ros @ tvec
                    # offset_cam = np.array([0, 0, 0])  # offset 15 cm down in camera frame
                    # tvec_offset = tvec.flatten() + offset_cam
                    # tvec_ros = R_cv2ros @ tvec_offset


                    T_cm = np.eye(4)
                    T_cm[:3, :3] = R_ros
                    T_cm[:3, 3] = tvec_ros.flatten()

                    T_wm = T_wc @ T_cm
                    pos = T_wm[:3, 3]

                    pos[1] -= 0.15  # Add 0.5 meters along z-axis
                    # if hasattr(self.blackboard, "start_pos") and len(self.blackboard.start_pos) == 3:
                    #     pos[2] = self.blackboard.start_pos[2]
                    #     rospy.loginfo(f"[ArucoDetector] Adjusted Z to match start_pos: {pos[2]}")
                    # else:
                    #     rospy.logwarn(f"[ArucoDetector] No start_pos found. Using default Z: {pos[2]}")
                    quat = tft.quaternion_from_matrix(T_wm)

                    # Draw 3D axis and bounding box
                    # cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.03)

                    # Print marker ID and world coordinates
                    rospy.loginfo(f"ID {ids[i][0]}: Position (odom) = x:{pos[0]:.3f}, y:{pos[1]:.3f}, z:{pos[2]:.3f}")

                    # Publish pose
                    pose = Pose()
                    pose.position = Point(*pos)
                    pose.orientation = Quaternion(*quat)
                    pose_array.poses.append(pose)


                    #
                    quat = tft.quaternion_from_matrix(T_wm)

                    self.tf_broadcaster.sendTransform(
                        translation=pos,
                        rotation=quat,
                        time=rospy.Time.now(),
                        child="aruco_marker",
                        parent="turtlebot/kobuki/base_footprint"
                    )

                    pose_msg = PoseStamped()
                    pose_msg.header.stamp = rospy.Time.now()
                    pose_msg.header.frame_id = "turtlebot/kobuki/base_footprint"

                    pose_msg.pose.position.x = pos[0]
                    pose_msg.pose.position.y = pos[1]
                    pose_msg.pose.position.z = pos[2]
                    pose_msg.pose.orientation.x = quat[0]
                    pose_msg.pose.orientation.y = quat[1]
                    pose_msg.pose.orientation.z = quat[2]
                    pose_msg.pose.orientation.w = quat[3]

                    self.aruco_pose_pub.publish(pose_msg)

                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                    rospy.logwarn("TF transform from odom to camera_color_frame not available.")

            self.pose_array_pub.publish(pose_array)

        # Show the image with annotations (useful for debugging, can be removed in production)
        # cv2.imshow("Detected ArUco Markers", frame)
        cv2.waitKey(1)


if __name__ == '__main__':
    ArucoDetector()
    rospy.spin()
