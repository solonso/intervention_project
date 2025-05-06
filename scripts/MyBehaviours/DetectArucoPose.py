import rospy
import py_trees
from geometry_msgs.msg import PoseArray

class DetectArucoPose(py_trees.behaviour.Behaviour):
    def __init__(self, name="DetectArucoPose"):
        super(DetectArucoPose, self).__init__(name)
        self.blackboard = py_trees.blackboard.Blackboard()
        self.subscriber = None
        self.pose_array_received = False
        self.received_poses = []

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

    def update(self):
        if self.pose_array_received:
            rospy.loginfo(f"[{self.name}] Marker rilevati: {len(self.received_poses)}")
            if not hasattr(self.blackboard, 'goals'):
                self.blackboard.goals = []

            self.blackboard.goals.extend(self.received_poses)
            rospy.loginfo(f"[{self.name}] Goals aggiunti alla blackboard: {self.blackboard.goals}")
            return py_trees.common.Status.SUCCESS
        else:
            return py_trees.common.Status.RUNNING
