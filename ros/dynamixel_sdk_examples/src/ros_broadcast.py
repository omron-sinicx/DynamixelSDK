#!/usr/bin/env python

import rospy
import threading
from std_msgs.msg import Int16
from sensor_msgs.msg import JointState
from dynamixel_sdk import *

# Control Table addresses for Dynamixel X/MX series (Protocol 2.0)
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_POSITION = 132

# Default settings
JOINT_IDS = [1, 2, 3, 4, 5, 6]  # Dynamixel IDs from 1 to 6
JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint"
]
BAUDRATE = 57600  # Dynamixel default baudrate
DEVICENAME = '/dev/ttyUSB0'  # Serial port device name
PROTOCOL_VERSION = 2.0

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0

# Conversion constants
TICKS_PER_REV = 4096.0  # Position resolution
RAD_PER_TICK = (2.0 * 3.141592653589793) / TICKS_PER_REV
MA_TO_A = 0.001  # 1 mA = 0.001 A

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

# Lock for port operations
port_lock = threading.Lock()

def set_goal_current(joint_id, goal_current):
    """
    Set goal current for a given joint with thread-safe access to the port.
    """
    with port_lock:
        dxl_comm_result, dxl_error = packetHandler.write2ByteTxRx(
            portHandler, joint_id, ADDR_GOAL_CURRENT, goal_current
        )
    if dxl_comm_result != COMM_SUCCESS:
        rospy.logerr(packetHandler.getTxRxResult(dxl_comm_result))
    elif dxl_error != 0:
        rospy.logerr(packetHandler.getRxPacketError(dxl_error))
    else:
        rospy.loginfo("Set Goal Current of ID %d = %d mA" % (joint_id, goal_current))

def set_goal_current_callback(joint_id, msg):
    """
    Subscriber callback to set goal current for a given joint.
    """
    goal_current = msg.data
    if joint_id not in JOINT_IDS:
        rospy.logerr("Invalid joint ID: %d" % joint_id)
        return
    set_goal_current(joint_id, goal_current)

def main():
    rospy.init_node('joint_current_node', anonymous=True)

    # Open port
    with port_lock:
        if not portHandler.openPort():
            rospy.logerr("Failed to open the port")
            return

        # Set port baudrate
        if not portHandler.setBaudRate(BAUDRATE):
            rospy.logerr("Failed to change the baudrate")
            return

    # Enable torque on all joints
    try:
        with port_lock:
            for dxl_id in JOINT_IDS:
                dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(
                    portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
                )
                if dxl_comm_result != COMM_SUCCESS:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getTxRxResult(dxl_comm_result)))
                    return
                elif dxl_error != 0:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getRxPacketError(dxl_error)))
                    return
                else:
                    rospy.loginfo("DYNAMIXEL ID %d has been successfully connected and torque enabled." % dxl_id)

        # Create subscribers for each joint
        for joint_id, joint_name in zip(JOINT_IDS, JOINT_NAMES):
            rospy.Subscriber(
                f'set_joint_current_{joint_name}',
                Int16,
                lambda msg, jid=joint_id: set_goal_current_callback(jid, msg)
            )

        # Publisher for joint states
        joint_states_pub = rospy.Publisher('/dynamixel_states', JointState, queue_size=10)

        rate = rospy.Rate(10)  # 10 Hz
        joint_state_msg = JointState()
        joint_state_msg.name = JOINT_NAMES

        while not rospy.is_shutdown():
            positions = []
            currents = []

            for dxl_id in JOINT_IDS:
                with port_lock:
                    # Present Current (2 bytes)
                    dxl_present_current, dxl_comm_result, dxl_error = packetHandler.read2ByteTxRx(
                        portHandler, dxl_id, ADDR_PRESENT_CURRENT
                    )
                if dxl_comm_result != COMM_SUCCESS:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getTxRxResult(dxl_comm_result)))
                    # Move on to next joint
                    positions.append(0.0)
                    currents.append(0.0)
                    continue
                elif dxl_error != 0:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getRxPacketError(dxl_error)))
                    positions.append(0.0)
                    currents.append(0.0)
                    continue

                with port_lock:
                    # Present Position (4 bytes)
                    dxl_present_position, dxl_comm_result, dxl_error = packetHandler.read4ByteTxRx(
                        portHandler, dxl_id, ADDR_PRESENT_POSITION
                    )
                if dxl_comm_result != COMM_SUCCESS:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getTxRxResult(dxl_comm_result)))
                    positions.append(0.0)
                    currents.append(0.0)
                    continue
                elif dxl_error != 0:
                    rospy.logerr("ID %d: %s" % (dxl_id, packetHandler.getRxPacketError(dxl_error)))
                    positions.append(0.0)
                    currents.append(0.0)
                    continue

                # Convert position to radians
                pos_rad = dxl_present_position * RAD_PER_TICK
                positions.append(pos_rad)

                # Current in A
                cur_A = dxl_present_current
                currents.append(cur_A)

            # Update and publish joint states
            joint_state_msg.header.stamp = rospy.Time.now()
            joint_state_msg.position = positions
            joint_state_msg.effort = currents
            joint_states_pub.publish(joint_state_msg)

            rate.sleep()
    finally:
        # Ensure the port is closed even if an exception occurs
        rospy.loginfo("Disabling torque and closing port.")
        with port_lock:
            for dxl_id in JOINT_IDS:
                packetHandler.write1ByteTxRx(portHandler, dxl_id, ADDR_TORQUE_ENABLE, TORQUE_DISABLE)
            portHandler.closePort()

if __name__ == '__main__':
    main()
