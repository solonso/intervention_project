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
        rospy.Subscriber('/turtlebot/kobuki/realsense/color/image_color', Image, self.image_callback)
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
            pose_array.header.frame_id = "world_ned"

            for i in range(len(ids)):
                try:
                    retval, rvec, tvec = cv2.solvePnP(
                        self.obj_points, corners[i][0],
                        self.camera_matrix, self.dist_coeffs)

                    (trans, rot) = self.tf_listener.lookupTransform(
                        "world_ned", "camera_color_frame", rospy.Time(0))
                    
                    T_wc = tft.compose_matrix(translate=trans, angles=tft.euler_from_quaternion(rot))

                    R_cv2ros = np.array([
                        [0, 0, 1],
                        [-1, 0, 0],
                        [0, -1, 0]
                    ])

                    R_cm, _ = cv2.Rodrigues(rvec)
                    R_ros = R_cv2ros @ R_cm
                    tvec_ros = R_cv2ros @ tvec

                    T_cm = np.eye(4)
                    T_cm[:3, :3] = R_ros
                    T_cm[:3, 3] = tvec_ros.flatten()

                    T_wm = T_wc @ T_cm
                    pos = T_wm[:3, 3]
                    quat = tft.quaternion_from_matrix(T_wm)

                    # Draw 3D axis and bounding box
                    # cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.03)

                    # Print marker ID and world coordinates
                    rospy.loginfo(f"ID {ids[i][0]}: Position (world_ned) = x:{pos[0]:.3f}, y:{pos[1]:.3f}, z:{pos[2]:.3f}")

                    # Publish pose
                    pose = Pose()
                    pose.position = Point(*pos)
                    pose.orientation = Quaternion(*quat)
                    pose_array.poses.append(pose)

                except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                    rospy.logwarn("TF transform from world_ned to camera_color_frame not available.")

            self.pose_array_pub.publish(pose_array)

        # Show the image with annotations (useful for debugging, can be removed in production)
        # cv2.imshow("Detected ArUco Markers", frame)
        cv2.waitKey(1)


if __name__ == '__main__':
    ArucoDetector()
    rospy.spin()
