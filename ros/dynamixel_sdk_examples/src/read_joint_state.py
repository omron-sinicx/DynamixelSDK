import rospy
from std_msgs.msg import Float32
from dynamixel_sdk_examples.msg import SyncSetCurrent

# List of joint names
joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint"
]

def joint_callback(data, args):
    """Callback for joint messages."""
    joint_name, data_type = args
    rospy.loginfo(f"[{joint_name}] {data_type}: {data.data}")

def joint_state_listener():
    """Subscribe to joint state topics."""
    for joint in joint_names:
        # Subscribe to each message type for each joint
        rospy.Subscriber(f'/dynamixel_states/{joint}/position', Float32, joint_callback, callback_args=(joint, 'position'))
        rospy.Subscriber(f'/dynamixel_states/{joint}/velocity', Float32, joint_callback, callback_args=(joint, 'velocity'))
        rospy.Subscriber(f'/dynamixel_states/{joint}/current', Float32, joint_callback, callback_args=(joint, 'current'))
    rospy.loginfo("Subscribed to all joint state topics.")

def publish_current():
    """Publish current values from -30 to 30 to the motors."""
    # Publisher for goal current
    pub = rospy.Publisher('/sync_set_current', SyncSetCurrent, queue_size=10)
    rate = rospy.Rate(10)  # 10 Hz

    try:
        while not rospy.is_shutdown():
            for current in range(-30, 30):
                # Create a SyncSetCurrent message
                msg = SyncSetCurrent()
                msg.currents = [current] * 6  # Assuming 6 motors
                pub.publish(msg)
                rospy.loginfo(f"Published current: {msg.currents}")
                rate.sleep()
    except rospy.ROSInterruptException:
        rospy.loginfo("Shutting down current publisher.")

def main():
    rospy.init_node('dynamixel_joint_state_and_current_node', anonymous=True)

    # Start joint state listener
    joint_state_listener()

    # Start current publisher
    publish_current()

if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
