import rospy
import py_trees
from geometry_msgs.msg import Twist
import numpy as np

class MoveBack(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(MoveBack, self).__init__(name)
        self.cmd_pub = None
        self.rate = None
        self.duration = rospy.get_param("~move_back_duration", 1.0)  # seconds to move back
        self.speed = rospy.get_param("~move_back_speed", 0.15)       # linear speed (m/s), positive forward, so backward is negative

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.rate = rospy.Rate(10)  # 10 Hz

    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising MoveBack behavior.")

    def update(self):
        """
        Moves the robot backward at fixed speed for the configured duration.
        """
        cmd = Twist()
        cmd.linear.x = -abs(self.speed)  # Negative for backward motion

        rospy.loginfo(f"{self.name}: Moving backward at speed {cmd.linear.x} m/s for {self.duration} seconds.")

        start_time = rospy.Time.now()
        while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < self.duration:
            self.cmd_pub.publish(cmd)
            self.rate.sleep()

        # Stop the robot
        stop_cmd = Twist()
        self.cmd_pub.publish(stop_cmd)
        rospy.sleep(0.2)

        rospy.loginfo(f"{self.name}: MoveBack completed.")
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called when behavior stops or transitions.
        """
        cmd = Twist()
        cmd.linear.x = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Terminating behavior.")


if __name__ == '__main__':
    rospy.init_node('move_back_behavior')

    move_back = MoveBack(name="MoveBackAfterPickup")
    move_back.setup()

    rospy.sleep(1)  # Allow publisher connections

    while not rospy.is_shutdown():
        move_back.tick_once()
        rospy.sleep(10)  # Run periodically or triggered externally
