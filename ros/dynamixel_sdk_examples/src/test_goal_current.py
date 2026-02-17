import rospy
from dynamixel_sdk_examples.msg import SyncSetCurrent

def publish_current():
    """Publish current values from 1 to 100 to the motors."""
    rospy.init_node('current_publisher_node', anonymous=True)

    # Publisher for goal current
    pub = rospy.Publisher('/sync_set_current', SyncSetCurrent, queue_size=10)

    
    rate = rospy.Rate(10)  # 10 Hz

    try:
        while not rospy.is_shutdown():
            for current in range(-10, 10):
                # Create a SyncSetCurrent message
                msg = SyncSetCurrent()
                msg.currents = [current] * 7  # Assuming 6 motors
                pub.publish(msg)
                rospy.loginfo(f"Published current: {msg.currents}")
                rate.sleep()
    except rospy.ROSInterruptException:
        rospy.loginfo("Shutting down current publisher.")

if __name__ == "__main__":
    try:
        publish_current()
    except rospy.ROSInterruptException:
        pass
