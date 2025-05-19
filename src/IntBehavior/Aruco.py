import rospy
import numpy as np
import cv2
import cv2.aruco as aruco
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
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

        # Subscribers
        self.image_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/image_raw', Image, self.image_callback)
        self.info_sub = rospy.Subscriber('/turtlebot/kobuki/realsense/color/camera_info', CameraInfo, self.camera_info_callback)

        self.goal_pub = rospy.Publisher('goal', PoseStamped, queue_size=10)
        # TF listener
        self.tf_listener = tf.TransformListener()

        # ArUco Detector
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
        self.parameters = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)

        # Marker object points (3D corners in marker frame)
        half_len = self.marker_length / 2.0
        self.obj_points = np.array([
            [-half_len,  half_len, 0],
            [ half_len,  half_len, 0],
            [ half_len, -half_len, 0],
            [-half_len, -half_len, 0]
        ], dtype=np.float32)

        # Blackboard for goal
        self.blackboard = py_trees.blackboard.Client(name="ArucoBlackboard")
        self.blackboard.register_key(key="goal", access=py_trees.common.Access.WRITE)

        self.received_goal = None
        rospy.Subscriber('/your_goal_topic',  # Default goal topic for navigation
                PoseStamped,
                self.goal_callback,
                queue_size=1)
        
    def goal_callback(self, msg):
        """Store received goal in self.received_goal"""
        self.received_goal = {
            'position': {
                'x': msg.pose.position.x,
                'y': msg.pose.position.y,
                'z': msg.pose.position.z
            },
            'orientation': {
                'x': msg.pose.orientation.x,
                'y': msg.pose.orientation.y,
                'z': msg.pose.orientation.z,
                'w': msg.pose.orientation.w
            },
            'frame_id': msg.header.frame_id,
            'timestamp': msg.header.stamp.to_sec()
        }

    def get_goal(self):
        """Returns the last received goal"""
        return self.received_goal
    

    def image_callback(self, msg):
        try:
            self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            rospy.logerr(f"Image conversion error: {e}")

    def camera_info_callback(self, msg):
        self.camera_matrix = np.array(msg.K).reshape((3, 3))
        self.dist_coeffs = np.array(msg.D)

    def update(self):
        # goal = self.get_goal()
        # while goal is not None:
        #     goal=self.get_goal()
        # self.blackboard.goal = goal 

        # rospy.loginfo(f"Blackboard goal set to: {self.blackboard.goal}")
        # return py_trees.common.Status.SUCCESS
    
        if self.image is None or self.camera_matrix is None:
            rospy.logwarn("Waiting for image or camera info...")
            return py_trees.common.Status.RUNNING

        try:
            gray = cv2.cvtColor(self.image, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detector.detectMarkers(gray)

            if ids is not None:
                aruco.drawDetectedMarkers(self.image, corners, ids)

                for i in range(len(ids)):
                    try:
                        retval, rvec, tvec = cv2.solvePnP(
                            self.obj_points, corners[i][0],
                            self.camera_matrix, self.dist_coeffs)

                        (trans, rot) = self.tf_listener.lookupTransform(
                            "odom", "realsense_color_frame", rospy.Time(0))
                        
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
                        pos[2] -= 0.09  # Add 0.5 meters along z-axis

                        quat = tft.quaternion_from_matrix(T_wm)

                        rospy.loginfo(f"ID {ids[i][0]}: World Position = x:{pos[0]:.3f}, y:{pos[1]:.3f}, z:{pos[2]:.3f}")

                        # Set goal to blackboard (first marker only)
                        self.blackboard.goal = pos.tolist()
                        rospy.loginfo(f"Blackboard goal set to: {self.blackboard.goal}")
                        return py_trees.common.Status.SUCCESS

                    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                        rospy.logwarn("TF transform not available.")

        except Exception as e:
            rospy.logerr(f"Error in update: {e}")
            return py_trees.common.Status.FAILURE

        return py_trees.common.Status.RUNNING
