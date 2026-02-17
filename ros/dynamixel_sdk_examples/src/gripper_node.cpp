#include <ros/ros.h>
#include "std_msgs/String.h"
#include "std_msgs/Int32.h" // for publishing and subscribing goal/position values
#include "dynamixel_sdk/dynamixel_sdk.h"

using namespace dynamixel;

// Control table addresses
#define ADDR_TORQUE_ENABLE 64
#define ADDR_PRESENT_CURRENT 126 // New: Present current address
#define ADDR_PRESENT_POSITION 132
#define ADDR_GOAL_POSITION 116

// Protocol version
#define PROTOCOL_VERSION 2.0 // Default Protocol version of DYNAMIXEL X series.

// Motor ID for motor 10
#define DXL_ID 10
// Motor ID for motor 20
#define DXL_ID_2 20

#define BAUDRATE 1000000           // Baudrate for all motors

// Define read length to cover both current (2 bytes) and position (4 bytes)
// The current value starts at 126 and position at 132 so we use 10 bytes (126 to 135)
#define READ_LEN 10

// Create a PortHandler instance
PortHandler *portHandler;  // Declare without initialization
// Create a PacketHandler instance
PacketHandler *packetHandler = PacketHandler::getPacketHandler(PROTOCOL_VERSION);

// Declare the GroupSync objects (will be initialized in main)
GroupSyncWrite *groupSyncWrite_motor10;
GroupSyncRead *groupSyncRead_motor10;
GroupSyncWrite *groupSyncWrite_motor20;
GroupSyncRead *groupSyncRead_motor20;

// Global publisher objects for publishing motor position and current
ros::Publisher motor10_pub;
ros::Publisher motor10_current_pub;
// Publishers for motor 20
ros::Publisher motor20_pub;
ros::Publisher motor20_current_pub;

// Subscriber callback to set motor 10's position
void setPositionCallbackMotor10(const std_msgs::Int32::ConstPtr &msg)
{
    uint8_t dxl_error = 0;
    int dxl_comm_result = COMM_TX_FAIL;
    int dxl_addparam_result = false;
    uint8_t param_goal_position[4];

    uint32_t position = static_cast<uint32_t>(msg->data);
    param_goal_position[0] = DXL_LOBYTE(DXL_LOWORD(position));
    param_goal_position[1] = DXL_HIBYTE(DXL_LOWORD(position));
    param_goal_position[2] = DXL_LOBYTE(DXL_HIWORD(position));
    param_goal_position[3] = DXL_HIBYTE(DXL_HIWORD(position));

    dxl_addparam_result = groupSyncWrite_motor10->addParam((uint8_t)DXL_ID, param_goal_position);
    if (!dxl_addparam_result)
    {
        ROS_ERROR("Failed to add param for motor ID %d", DXL_ID);
        return;
    }

    dxl_comm_result = groupSyncWrite_motor10->txPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        // ROS_INFO("Set motor %d position to %d", DXL_ID, msg->data);
    }
    else
    {
        ROS_ERROR("Failed to set position for motor %d! Result: %d", DXL_ID, dxl_comm_result);
    }
    groupSyncWrite_motor10->clearParam();
}

// Subscriber callback to set motor 20's position
void setPositionCallbackMotor20(const std_msgs::Int32::ConstPtr &msg)
{
    uint8_t dxl_error = 0;
    int dxl_comm_result = COMM_TX_FAIL;
    int dxl_addparam_result = false;
    uint8_t param_goal_position[4];

    uint32_t position = static_cast<uint32_t>(msg->data);
    param_goal_position[0] = DXL_LOBYTE(DXL_LOWORD(position));
    param_goal_position[1] = DXL_HIBYTE(DXL_LOWORD(position));
    param_goal_position[2] = DXL_LOBYTE(DXL_HIWORD(position));
    param_goal_position[3] = DXL_HIBYTE(DXL_HIWORD(position));

    dxl_addparam_result = groupSyncWrite_motor20->addParam((uint8_t)DXL_ID_2, param_goal_position);
    if (!dxl_addparam_result)
    {
        ROS_ERROR("Failed to add param for motor ID %d", DXL_ID_2);
        return;
    }

    dxl_comm_result = groupSyncWrite_motor20->txPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        // ROS_INFO("Set motor %d position to %d", DXL_ID_2, msg->data);
    }
    else
    {
        ROS_ERROR("Failed to set position for motor %d! Result: %d", DXL_ID_2, dxl_comm_result);
    }
    groupSyncWrite_motor20->clearParam();
}

// Timer callback to publish motor 10 position and current
void publishPositionsCallback(const ros::TimerEvent &)
{
    uint8_t dxl_error = 0;
    int dxl_comm_result = COMM_TX_FAIL;
    int dxl_addparam_result = false;

    // Add motor 10 to the group read object
    dxl_addparam_result = groupSyncRead_motor10->addParam((uint8_t)DXL_ID);
    if (!dxl_addparam_result)
    {
        ROS_ERROR("Failed to add param for motor %d in read group", DXL_ID);
        return;
    }

    // Add motor 20 to its group read object
    dxl_addparam_result = groupSyncRead_motor20->addParam((uint8_t)DXL_ID_2);
    if (!dxl_addparam_result)
    {
        ROS_ERROR("Failed to add param for motor %d in read group", DXL_ID_2);
        groupSyncRead_motor10->clearParam(); // Clear motor 10 params before returning
        return;
    }

    // Read data for motor 10
    dxl_comm_result = groupSyncRead_motor10->txRxPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        // Retrieve position (4 bytes) from its register
        int32_t position = groupSyncRead_motor10->getData((uint8_t)DXL_ID, ADDR_PRESENT_POSITION, 4);
        // Retrieve current (2 bytes) from its register
        int16_t current = groupSyncRead_motor10->getData((uint8_t)DXL_ID, ADDR_PRESENT_CURRENT, 2);

        std_msgs::Int32 pos_msg;
        pos_msg.data = position;
        motor10_pub.publish(pos_msg);

        std_msgs::Int32 cur_msg;
        cur_msg.data = current;
        motor10_current_pub.publish(cur_msg);

        // ROS_INFO("Published motor %d position: %d, current: %d", DXL_ID, position, current);
    }
    else
    {
        ROS_ERROR("Failed to read data for motor %d! Result: %d", DXL_ID, dxl_comm_result);
    }

    // Read data for motor 20
    dxl_comm_result = groupSyncRead_motor20->txRxPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        // Retrieve position (4 bytes) from its register
        int32_t position = groupSyncRead_motor20->getData((uint8_t)DXL_ID_2, ADDR_PRESENT_POSITION, 4);
        // Retrieve current (2 bytes) from its register
        int16_t current = groupSyncRead_motor20->getData((uint8_t)DXL_ID_2, ADDR_PRESENT_CURRENT, 2);

        std_msgs::Int32 pos_msg;
        pos_msg.data = position;
        motor20_pub.publish(pos_msg);

        std_msgs::Int32 cur_msg;
        cur_msg.data = current;
        motor20_current_pub.publish(cur_msg);

        // ROS_INFO("Published motor %d position: %d, current: %d", DXL_ID_2, position, current);
    }
    else
    {
        ROS_ERROR("Failed to read data for motor %d! Result: %d", DXL_ID_2, dxl_comm_result);
    }

    groupSyncRead_motor10->clearParam();
    groupSyncRead_motor20->clearParam();
}

int main(int argc, char **argv)
{
    uint8_t dxl_error = 0;
    int dxl_comm_result = COMM_TX_FAIL;

    ros::init(argc, argv, "gripper_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");  // For private parameters

    // Get device name from parameter using private node handle
    std::string device_name;
    private_nh.param<std::string>("device_name", device_name, "/dev/ttyUSB0");

    // Log the device name
    ROS_INFO("Using Dynamixel device: %s", device_name.c_str());

    // Initialize portHandler with the parameter
    portHandler = PortHandler::getPortHandler(device_name.c_str());

    // Open port and set baudrate
    if (!portHandler->openPort())
    {
        ROS_ERROR("Failed to open the port %s!", device_name.c_str());
        return -1;
    }
    if (!portHandler->setBaudRate(BAUDRATE))
    {
        ROS_ERROR("Failed to set the baudrate!");
        return -1;
    }

    // Initialize the GroupSync objects now that portHandler is set up
    groupSyncWrite_motor10 = new GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, 4);
    groupSyncRead_motor10 = new GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_CURRENT, READ_LEN);
    groupSyncWrite_motor20 = new GroupSyncWrite(portHandler, packetHandler, ADDR_GOAL_POSITION, 4);
    groupSyncRead_motor20 = new GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_CURRENT, READ_LEN);

    // Create a GroupSyncWrite instance for torque enable
    GroupSyncWrite groupSyncWriteTorque(portHandler, packetHandler, ADDR_TORQUE_ENABLE, 1);
    
    // Prepare torque enable value (1 byte)
    uint8_t torque_enable = 1;  // 1 to enable torque
    
    // Add parameter for motor 10
    bool dxl_addparam_result = groupSyncWriteTorque.addParam((uint8_t)DXL_ID, &torque_enable);
    if (!dxl_addparam_result) {
        ROS_ERROR("Failed to add parameter for motor %d to sync write for torque enable", DXL_ID);
        return -1;
    }
    
    // Add parameter for motor 20
    dxl_addparam_result = groupSyncWriteTorque.addParam((uint8_t)DXL_ID_2, &torque_enable);
    if (!dxl_addparam_result) {
        ROS_ERROR("Failed to add parameter for motor %d to sync write for torque enable", DXL_ID_2);
        return -1;
    }
    
    // Perform the sync write operation to enable torque on both motors simultaneously
    dxl_comm_result = groupSyncWriteTorque.txPacket();
    if (dxl_comm_result != COMM_SUCCESS) {
        ROS_ERROR("Failed to enable torque for motors! Result: %d", dxl_comm_result);
        return -1;
    } else {
        ROS_INFO("Successfully enabled torque for motors %d and %d", DXL_ID, DXL_ID_2);
    }
    
    // Clear the parameter storage
    groupSyncWriteTorque.clearParam();

    // Subscriber for motor 10 position command
    ros::Subscriber motor10_set_sub = nh.subscribe("motor10_set_position", 10, setPositionCallbackMotor10);
    // Subscriber for motor 20 position command
    ros::Subscriber motor20_set_sub = nh.subscribe("motor20_set_position", 10, setPositionCallbackMotor20);

    // Publishers for motor 10 position and current
    motor10_pub = nh.advertise<std_msgs::Int32>("motor10_position", 10);
    motor10_current_pub = nh.advertise<std_msgs::Int32>("motor10_current", 10);
    // Publishers for motor 20 position and current
    motor20_pub = nh.advertise<std_msgs::Int32>("motor20_position", 10);
    motor20_current_pub = nh.advertise<std_msgs::Int32>("motor20_current", 10);

    // Timer to periodically publish the current position and current of motor 10 at 10 Hz
    ros::Timer timer = nh.createTimer(ros::Duration(0.1), publishPositionsCallback);

    ros::spin();

    portHandler->closePort();
    return 0;
}
