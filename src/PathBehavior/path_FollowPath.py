#!/usr/bin/env python
import rospy
import py_trees
import tf
import numpy as np
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from path_controllers.PidController import PidController
from visualization_msgs.msg import Marker,MarkerArray


class FollowPath(py_trees.behaviour.Behaviour):
    def __init__(self, name="FollowPlannedPath"):
        super(FollowPath, self).__init__(name)
        self.controller = PidController(
            odom_topic="/turtlebot/kobuki/odom",
            cmd_vel_topic="/turtlebot/kobuki/commands/velocity"
        )
        self.timer = None
        self.path_received = False

        # Add publishers for clearing RViz visuals and controlling bridge
        self.tree_pub = rospy.Publisher("/turtlebot/rrt_tree", MarkerArray, queue_size=1, latch=True)
        self.path_pub = rospy.Publisher("/turtlebot/planning_path", Path, queue_size=1, latch=True)
        self.bridge_pub = rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
        
    def initialise(self):
        # Deactivate bridge during path following - no need for continuous mapping
        self.bridge_pub.publish(Bool(data=False))
        rospy.loginfo("[FollowPlannedPath] Deactivated bridge - no mapping during path following")
        
        try:
            rospy.loginfo("[FollowPlannedPath] Waiting for path...")
            msg = rospy.wait_for_message("/turtlebot/planned_path", Path, timeout=5.0)
            self.controller.path = [np.array([p.pose.position.x, p.pose.position.y]) for p in msg.poses]
            self.path_received = True
            rospy.loginfo("[FollowPlannedPath] Path received with {} waypoints.".format(len(self.controller.path)))
            self.timer = rospy.Timer(rospy.Duration(0.1), self.controller_callback)
        except Exception as e:
            rospy.logerr(f"[FollowPlannedPath] Failed to receive path: {e}")
            self.path_received = False

    def controller_callback(self, event):
        self.controller.update()

    def update(self):
        if not self.path_received:
            return py_trees.common.Status.FAILURE
        if self.controller.goal_reached:
            rospy.loginfo("[FollowPlannedPath] Goal reached.")
            self.cleanup()
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        self.cleanup()

    def cleanup(self):
        if self.timer:
            self.timer.shutdown()
        self.controller.send_command(0.0, 0.0)
        self.controller.goal_reached = False
        self.controller.path = []

        # Clear RRT tree markers
        delete_marker_array = MarkerArray()
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        delete_marker.ns = "rrt_tree"
        delete_marker.header.frame_id = "odom"
        delete_marker.header.stamp = rospy.Time.now()
        delete_marker_array.markers.append(delete_marker)
        self.tree_pub.publish(delete_marker_array)

        # Clear path
        empty_path = Path()
        empty_path.header.frame_id = "odom"
        empty_path.header.stamp = rospy.Time.now()
        self.path_pub.publish(empty_path)

        rospy.loginfo("[FollowPlannedPath] Cleared RRT and Path from RViz")
