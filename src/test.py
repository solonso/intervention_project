import rospy
import tf
import tf.transformations

if __name__ == '__main__':
    rospy.init_node('tf_listener_example')

    listener = tf.TransformListener()

    rate = rospy.Rate(10.0)
    while not rospy.is_shutdown():
        try:
            # Trasformazione da 'base_link' a 'camera_link'
            (trans, rot) = listener.lookupTransform('/turtlebot/kobuki/base_footprint', 'world_ned', rospy.Time(0))
            print("Translation:", trans)
            print("Rotation:", tf.transformations.euler_from_quaternion(rot))
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            continue

        rate.sleep()