import rospy
import py_trees
from geometry_msgs.msg import PoseArray
import math

class DetectArucoPose(py_trees.behaviour.Behaviour):
    def __init__(self, name="DetectArucoPose", proximity_threshold=0.5):
        super(DetectArucoPose, self).__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key="goals", access=py_trees.common.Access.WRITE)
        self.subscriber = None
        self.pose_array_received = False
        self.received_poses = []
        self.proximity_threshold = proximity_threshold  # in meters

    def setup(self):
        rospy.loginfo(f"[{self.name}] Setup")
        self.subscriber = rospy.Subscriber("/aruco/poses_world", PoseArray, self.pose_array_cb)

    def initialise(self):
        rospy.loginfo(f"[{self.name}] Initialise")
        self.pose_array_received = False
        self.received_poses = []

    def pose_array_cb(self, msg):
        if len(msg.poses) == 0:
            return
        self.received_poses = [[pose.position.x, pose.position.y] for pose in msg.poses]
        self.pose_array_received = True

    def are_close(self, p1, p2):
        """Check if two points are within the proximity threshold"""
        distance = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
        return distance <= self.proximity_threshold

    def update(self):
        if not self.pose_array_received:
            return py_trees.common.Status.RUNNING

        rospy.loginfo(f"[{self.name}] Markers detected: {len(self.received_poses)}")

        # Filter poses: only keep those that are far from others already selected
        filtered_goals = []
        for pose in self.received_poses:
            if all(not self.are_close(pose, other) for other in filtered_goals):
                filtered_goals.append(pose)
            else:
                rospy.loginfo(f"[{self.name}] Skipping nearby marker at {pose}")

        if len(filtered_goals) == 0:
            rospy.logwarn(f"[{self.name}] No sufficiently distant marker found.")
            return py_trees.common.Status.FAILURE

        # Save to blackboard
        if not hasattr(self.blackboard, 'goals'):
            self.blackboard.goals = []

        self.blackboard.goals.extend(filtered_goals)
        rospy.loginfo(f"[{self.name}] Added goals to blackboard: {filtered_goals}")
        return py_trees.common.Status.SUCCESS
