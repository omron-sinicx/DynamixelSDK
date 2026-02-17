#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include "dynamixel_sdk_examples/SyncSetCurrent.h" // Service-like msg for setting currents
#include "dynamixel_sdk/dynamixel_sdk.h"

// Control table addresses (example for X-series)
#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_CURRENT 102
#define ADDR_PRESENT_CURRENT 126
#define ADDR_PRESENT_VELOCITY 128
#define ADDR_PRESENT_POSITION 132

#define PROTOCOL_VERSION 2.0

#define BAUDRATE 4000000
// #define BAUDRATE 57600

using namespace dynamixel;

// Example list of joint names & IDs
static const std::vector<std::string> JOINT_NAMES = {
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
    "gripper",
    };

// Match each name to its Dynamixel ID
static const int dxl_ids[] = {1, 2, 3, 4, 5, 6};

// Lever ID (separate handling)
static const int LEVER_ID = 8;

static const int NUM_MOTORS = 6;

// Dynamixel handlers
static PortHandler *portHandler;
static PacketHandler *packetHandler = PacketHandler::getPacketHandler(PROTOCOL_VERSION);

// Publishers: one set of 3 topics per joint
static std::vector<ros::Publisher> pos_pubs; // /dynamixel_states/<joint>/position
static std::vector<ros::Publisher> vel_pubs; // /dynamixel_states/<joint>/velocity
static std::vector<ros::Publisher> cur_pubs; // /dynamixel_states/<joint>/current

// Separate publishers for lever
static ros::Publisher lever_pos_pub; // /lever_state/position
static ros::Publisher lever_vel_pub; // /lever_state/velocity
static ros::Publisher lever_cur_pub; // /lever_state/current

// For offset logic
static std::vector<double> position_offsets(NUM_MOTORS, 0.0);
static bool offsets_initialized = false;
static double lever_position_offset = 0.0;
static bool lever_offset_initialized = false;

// Direction multipliers (1.0 or -1.0)
static const double DIRECTION_MULT[NUM_MOTORS] = {
    1.0,  // shoulder_pan_joint
    -1.0, // shoulder_lift_joint
    -1.0, // elbow_joint
    1.0,  // wrist_1_joint
    1.0,  // wrist_2_joint
    1.0,  // wrist_3_joint
    // 1.0   // gripper_joint
};
static const double LEVER_DIRECTION_MULT = 1.0;

static const double INITIAL_OFFSET[NUM_MOTORS] = {
    M_PI / 2,  // shoulder_pan_joint ( 90 deg)
    -M_PI / 2, // shoulder_lift_joint (-90 deg)
    M_PI / 2,  // elbow_joint         ( 90 deg)
    -M_PI / 2, // wrist_1_joint       (-90 deg)
    -M_PI / 2, // wrist_2_joint       (-90 deg)
    M_PI / 2,  // wrist_3_joint       ( 90 deg)
    // 0.0        // gripper_joint
};
static const double LEVER_INITIAL_OFFSET = 0.0;

// Conversion factors (X-series assumptions)
static const double POSITION_CONVERSION = 2.0 * M_PI / 4096.0;         // raw -> rad
static const double VELOCITY_CONVERSION = 0.229 * (2.0 * M_PI / 60.0); // raw -> rad/s

// --- Global pointer for GroupSyncRead ---
static GroupSyncRead *groupSyncReadPtr = nullptr;
static GroupSyncRead *leverSyncReadPtr = nullptr;
static const int READ_LEN = 10; // reading addresses [126..135]

// ----------------------------------------------------------------------------
// Callback for setting current
// ----------------------------------------------------------------------------
void syncSetCurrentCallback(const dynamixel_sdk_examples::SyncSetCurrent::ConstPtr &msg)
{
    if ((int)msg->currents.size() < NUM_MOTORS)
    {
        ROS_ERROR("syncSetCurrent: Not enough currents! Expected %d, got %zu",
                  NUM_MOTORS, msg->currents.size());
        return;
    }

    GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_CURRENT, 2);

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        int16_t current = msg->currents[i];
        uint8_t param_goal_current[2];
        param_goal_current[0] = DXL_LOBYTE(current);
        param_goal_current[1] = DXL_HIBYTE(current);
        if (!groupSyncWrite.addParam(dxl_ids[i], param_goal_current))
            ROS_ERROR("Failed to addParam for ID=%d", dxl_ids[i]);
    }

    int dxl_comm_result = groupSyncWrite.txPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        // ROS_INFO_THROTTLE(1, "Set current via /sync_set_current");
    }
    else
    {
        ROS_ERROR("Failed groupSyncWrite. Result=%d", dxl_comm_result);
    }
}

// ----------------------------------------------------------------------------
// Callback for setting lever current
// ----------------------------------------------------------------------------
void setLeverCurrentCallback(const std_msgs::Float32::ConstPtr &msg)
{
    int16_t current = static_cast<int16_t>(msg->data);
    uint8_t param_goal_current[2];
    param_goal_current[0] = DXL_LOBYTE(current);
    param_goal_current[1] = DXL_HIBYTE(current);

    GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_CURRENT, 2);

    if (!groupSyncWrite.addParam(LEVER_ID, param_goal_current))
    {
        ROS_ERROR("Failed to addParam for lever ID=%d", LEVER_ID);
        return;
    }

    int dxl_comm_result = groupSyncWrite.txPacket();
    if (dxl_comm_result == COMM_SUCCESS)
    {
        ROS_INFO_THROTTLE(1, "Set lever current via /set_lever_current");
    }
    else
    {
        ROS_ERROR("Failed lever groupSyncWrite. Result=%d", dxl_comm_result);
    }
}

// ----------------------------------------------------------------------------
// readAndPublishData()
//    Uses the preconfigured GroupSyncRead to get data and publish topics.
// ----------------------------------------------------------------------------
void readAndPublishData()
{
    // Read data for main motors
    int dxl_comm_result = groupSyncReadPtr->txRxPacket();
    if (dxl_comm_result != COMM_SUCCESS)
    {
        ROS_ERROR_THROTTLE(1, "SyncReadAll failed, result=%d", dxl_comm_result);
        return;
    }

    for (int i = 0; i < NUM_MOTORS; i++)
    {
        int16_t raw_current = groupSyncReadPtr->getData(dxl_ids[i], ADDR_PRESENT_CURRENT, 2);
        int32_t raw_velocity = groupSyncReadPtr->getData(dxl_ids[i], ADDR_PRESENT_VELOCITY, 4);
        int32_t raw_position = groupSyncReadPtr->getData(dxl_ids[i], ADDR_PRESENT_POSITION, 4);

        // Convert to float for publishing
        float f_current = static_cast<float>(raw_current);

        // Apply direction multiplier to velocity
        float f_velocity = static_cast<float>(raw_velocity) * VELOCITY_CONVERSION;
        f_velocity *= static_cast<float>(DIRECTION_MULT[i]);

        // Start with raw -> rad
        float f_position = static_cast<float>(raw_position) * POSITION_CONVERSION;

        // Initialize offsets on first iteration
        if (!offsets_initialized)
        {
            // 'position_offsets[i]' captures the first read position
            // so that we treat that as "zero" plus the user-defined offset.
            position_offsets[i] = static_cast<double>(f_position);
            if (i == NUM_MOTORS - 1)
            {
                offsets_initialized = true;
                ROS_INFO("Position offsets initialized from first reading");
            }
        }

        // Subtract the zero offset we captured
        f_position -= static_cast<float>(position_offsets[i]);

        // Apply direction multiplier & initial offset in radians
        f_position = static_cast<float>(DIRECTION_MULT[i]) * f_position + static_cast<float>(INITIAL_OFFSET[i]);

        // Wrap to (-π, π)
        f_position = fmod(f_position + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
        if (f_position < 0)
            f_position += 2.0f * static_cast<float>(M_PI);
        f_position -= static_cast<float>(M_PI);

        // Publish messages
        std_msgs::Float32 msg_pos, msg_vel, msg_cur;
        msg_pos.data = f_position;
        msg_vel.data = f_velocity;
        msg_cur.data = f_current;

        pos_pubs[i].publish(msg_pos);
        vel_pubs[i].publish(msg_vel);
        cur_pubs[i].publish(msg_cur);
    }

    // Read data for lever
    // dxl_comm_result = leverSyncReadPtr->txRxPacket();
    // if (dxl_comm_result != COMM_SUCCESS)
    // {
    //     ROS_ERROR_THROTTLE(1, "Lever SyncRead failed, result=%d", dxl_comm_result);
    //     return;
    // }

    // Process lever data
    // int16_t lever_raw_current = leverSyncReadPtr->getData(LEVER_ID, ADDR_PRESENT_CURRENT, 2);
    // int32_t lever_raw_velocity = leverSyncReadPtr->getData(LEVER_ID, ADDR_PRESENT_VELOCITY, 4);
    // int32_t lever_raw_position = leverSyncReadPtr->getData(LEVER_ID, ADDR_PRESENT_POSITION, 4);

    // Convert to float for publishing
    // float lever_current = static_cast<float>(lever_raw_current);

    // // Apply direction multiplier to velocity
    // float lever_velocity = static_cast<float>(lever_raw_velocity) * VELOCITY_CONVERSION;
    // lever_velocity *= LEVER_DIRECTION_MULT;

    // // Start with raw -> rad
    // float lever_position = static_cast<float>(lever_raw_position) * POSITION_CONVERSION;

    // Initialize offset on first iteration
    // if (!lever_offset_initialized)
    // {
    //     lever_position_offset = static_cast<double>(lever_position);
    //     lever_offset_initialized = true;
    //     ROS_INFO("Lever position offset initialized from first reading");
    // }

    // // Subtract the zero offset we captured
    // lever_position -= static_cast<float>(lever_position_offset);

    // // Apply direction multiplier & initial offset in radians
    // lever_position = LEVER_DIRECTION_MULT * lever_position + static_cast<float>(LEVER_INITIAL_OFFSET);

    // // Wrap to (-π, π)
    // lever_position = fmod(lever_position + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
    // if (lever_position < 0)
    //     lever_position += 2.0f * static_cast<float>(M_PI);
    // lever_position -= static_cast<float>(M_PI);

    // // Publish lever messages
    // std_msgs::Float32 lever_msg_pos, lever_msg_vel, lever_msg_cur;
    // lever_msg_pos.data = lever_position;
    // lever_msg_vel.data = lever_velocity;
    // lever_msg_cur.data = lever_current;

    // lever_pos_pub.publish(lever_msg_pos);
    // lever_vel_pub.publish(lever_msg_vel);
    // lever_cur_pub.publish(lever_msg_cur);
}

// ----------------------------------------------------------------------------
// main()
// ----------------------------------------------------------------------------
int main(int argc, char **argv)
{
    ros::init(argc, argv, "combined_sync_read_write_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");  // Add this line for private parameters

    // Get device name from parameter using private node handle
    std::string device_name;
    private_nh.param<std::string>("device_name", device_name, "/dev/ttyUSB0");

    // Log the device name
    ROS_INFO("Using Dynamixel device: %s", device_name.c_str());

    // Update portHandler initialization to use the parameter
    portHandler = PortHandler::getPortHandler(device_name.c_str());

    // 1. Open port and set baud
    if (!portHandler->openPort())
    {
        ROS_ERROR("Failed to open port %s", device_name.c_str());
        return -1;
    }
    if (!portHandler->setBaudRate(BAUDRATE))
    {
        ROS_ERROR("Failed to set baudrate=%d", BAUDRATE);
        return -1;
    }

    // 2. Enable torque on each motor
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        uint8_t dxl_error = 0;
        int rc = packetHandler->write1ByteTxRx(portHandler, dxl_ids[i],
                                               ADDR_TORQUE_ENABLE, 1, &dxl_error);
        if (rc != COMM_SUCCESS)
        {
            ROS_WARN("Failed to enable torque on ID=%d, result=%d", dxl_ids[i], rc);
        }
    }

    // // Enable torque on lever
    // {
    //     uint8_t dxl_error = 0;
    //     int rc = packetHandler->write1ByteTxRx(portHandler, LEVER_ID,
    //                                          ADDR_TORQUE_ENABLE, 1, &dxl_error);
    //     if (rc != COMM_SUCCESS)
    //     {
    //         ROS_WARN("Failed to enable torque on lever ID=%d, result=%d", LEVER_ID, rc);
    //     }
    // }

    // 3. Initialize current to 0
    {
        GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_CURRENT, 2);
        uint8_t param_zero[2] = {0, 0};
        for (int i = 0; i < NUM_MOTORS; i++)
            groupSyncWrite.addParam(dxl_ids[i], param_zero);
        // groupSyncWrite.addParam(LEVER_ID, param_zero);
        groupSyncWrite.txPacket();
    }

    // 4. Create publishers for each joint
    pos_pubs.resize(NUM_MOTORS);
    vel_pubs.resize(NUM_MOTORS);
    cur_pubs.resize(NUM_MOTORS);
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        std::string joint_name = JOINT_NAMES[i];
        pos_pubs[i] = nh.advertise<std_msgs::Float32>("/dynamixel_states/" + joint_name + "/position", 10);
        vel_pubs[i] = nh.advertise<std_msgs::Float32>("/dynamixel_states/" + joint_name + "/velocity", 10);
        cur_pubs[i] = nh.advertise<std_msgs::Float32>("/dynamixel_states/" + joint_name + "/current", 10);
    }

    // Create separate publishers for lever
    lever_pos_pub = nh.advertise<std_msgs::Float32>("/lever_state/position", 10);
    lever_vel_pub = nh.advertise<std_msgs::Float32>("/lever_state/velocity", 10);
    lever_cur_pub = nh.advertise<std_msgs::Float32>("/lever_state/current", 10);

    // 5. Create subscriber for setting currents
    ros::Subscriber sub_set_current = nh.subscribe("/sync_set_current", 10, syncSetCurrentCallback);

    // Create separate subscriber for lever current
    // ros::Subscriber sub_set_lever_current = nh.subscribe("/set_lever_current", 10, setLeverCurrentCallback);

    // 6. Create and configure GroupSyncRead for main motors
    groupSyncReadPtr = new GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_CURRENT, READ_LEN);
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        if (!groupSyncReadPtr->addParam(dxl_ids[i]))
            ROS_ERROR("Failed to addParam for ID=%d", dxl_ids[i]);
    }

    // Create and configure GroupSyncRead for lever
    // leverSyncReadPtr = new GroupSyncRead(portHandler, packetHandler, ADDR_PRESENT_CURRENT, READ_LEN);
    // if (!leverSyncReadPtr->addParam(LEVER_ID))
    //     ROS_ERROR("Failed to addParam for lever ID=%d", LEVER_ID);

    // 7. Main loop: read data and publish at desired rate
    ros::Rate loop_rate(500); // Set to 500 Hz
    while (ros::ok())
    {
        readAndPublishData();
        ros::spinOnce();
        loop_rate.sleep();  // Uncomment this line

        // Add diagnostic output (optional)
        static ros::Time last_time = ros::Time::now();
        static int count = 0;
        count++;
        if ((ros::Time::now() - last_time).toSec() >= 1.0) {  // Every second
            // ROS_INFO("Current publishing rate: %d Hz", count);
            count = 0;
            last_time = ros::Time::now();
        }
    }

    // 8. On shutdown, disable torque and clean up
    for (int i = 0; i < NUM_MOTORS; i++)
    {
        uint8_t dxl_error = 0;
        packetHandler->write1ByteTxRx(portHandler, dxl_ids[i], ADDR_TORQUE_ENABLE, 0, &dxl_error);
    }

    // // Disable torque on lever
    // {
    //     uint8_t dxl_error = 0;
    //     packetHandler->write1ByteTxRx(portHandler, LEVER_ID, ADDR_TORQUE_ENABLE, 0, &dxl_error);
    // }

    delete groupSyncReadPtr;
    // delete leverSyncReadPtr;
    portHandler->closePort();
    return 0;
}
