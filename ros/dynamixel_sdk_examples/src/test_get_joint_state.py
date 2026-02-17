#!/usr/bin/env python
import rospy
import math
from std_msgs.msg import Float32
from dynamixel_sdk_examples.msg import SyncData  # Custom msg with currents[], velocities[], positions[]

# List of joint names (must match the length of each array from the C++ node)
joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
    "gripper"
]

# Create publishers for each joint: position, velocity, current
state_publishers = {}

position_offsets = {}     # For applying offsets if needed
offsets_initialized = False

def handle_dynamixel_data(msg):
    global offsets_initialized, position_offsets

    # The incoming msg has:
    #  msg.currents[]   (int16)
    #  msg.velocities[] (int32)
    #  msg.positions[]  (int32)

    currents = msg.currents
    positions = msg.positions
    velocities = msg.velocities

    if len(currents) != len(joint_names) or \
       len(positions) != len(joint_names) or \
       len(velocities) != len(joint_names):
        rospy.logerr("Mismatch in array lengths from dynamixel_data topic.")
        return

    # Conversion factors
    POSITION_CONVERSION_FACTOR = 2.0 * math.pi / 4096.0  # pulses -> radians
    # For X-series velocity, typical raw data is in "rev/min" (if using default settings).
    # Some docs say 1 raw unit = 0.229rpm for X-series. 
    # Then convert rpm -> rad/s: rpm * 2π/60
    # So factor = 0.229 * 2π/60
    VELOCITY_CONVERSION_FACTOR = 0.229 * (2.0 * math.pi / 60.0)

    # Initialize offsets on the first iteration (if desired)
    if not offsets_initialized:
        for i, joint in enumerate(joint_names):
            # Save the initial position in radians so we can treat that as zero
            initial_radians = positions[i] * POSITION_CONVERSION_FACTOR
            position_offsets[joint] = initial_radians
        offsets_initialized = True
        rospy.loginfo("Position offsets initialized based on first reading.")

    # Publish data for each joint
    for i, joint in enumerate(joint_names):
        # Convert raw position to radians, subtract offset
        raw_radians = positions[i] * POSITION_CONVERSION_FACTOR
        position_radians = raw_radians - position_offsets[joint]

        # Wrap to -π..+π or any convenient range
        position_radians = (position_radians + math.pi) % (2.0 * math.pi) - math.pi

        # Convert velocity to rad/s
        velocity_rad_s = velocities[i] * VELOCITY_CONVERSION_FACTOR

        # Publish to the three topics:
        state_publishers[joint]["position"].publish(position_radians)
        state_publishers[joint]["velocity"].publish(velocity_rad_s)
        state_publishers[joint]["current"].publish(float(currents[i]))


def main():
    rospy.init_node("dynamixel_state_republisher", anonymous=True)

    # Create dictionary of publishers
    global state_publishers
    for joint in joint_names:
        state_publishers[joint] = {
            "position": rospy.Publisher(f'/dynamixel_states/{joint}/position', Float32, queue_size=50),
            "velocity": rospy.Publisher(f'/dynamixel_states/{joint}/velocity', Float32, queue_size=50),
            "current":  rospy.Publisher(f'/dynamixel_states/{joint}/current',  Float32, queue_size=50),
        }

    # Subscribe to the data published by the C++ node
    rospy.Subscriber("/dynamixel_data", SyncData, handle_dynamixel_data, queue_size=50)

    rospy.loginfo("Python node subscribed to /dynamixel_data. Republishing to /dynamixel_states/<joint>/*")
    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
