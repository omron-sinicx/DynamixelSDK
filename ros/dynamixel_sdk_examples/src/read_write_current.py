#!/usr/bin/env python
import rospy
import numpy as np
from std_msgs.msg import Float32, Float64MultiArray
from sensor_msgs.msg import JointState
from dynamixel_sdk_examples.msg import SyncSetCurrent

class TorqueToCurrentControllerAllJoints:
    def __init__(self):
        rospy.init_node('torque_to_current_all_joints', anonymous=True)

        # Parameters
        self.send_commands = rospy.get_param('~send_commands', 1)
        self.current_limit = rospy.get_param('~current_limit', 500)

        # Control frequency in Hz (e.g., 50 Hz). Adjust as desired.
        self.control_frequency = rospy.get_param('~control_frequency', 10.0)

        # Robot joint configuration
        self.dynamixel_to_joint = {
            1: "shoulder_pan_joint",
            2: "shoulder_lift_joint",
            3: "elbow_joint",
            4: "wrist_1_joint",
            5: "wrist_2_joint",
            6: "wrist_3_joint"
        }
        self.joint_names = [self.dynamixel_to_joint[i] for i in sorted(self.dynamixel_to_joint.keys())]
        self.joint_to_dynamixel = {v: k for k, v in self.dynamixel_to_joint.items()}
        self.name_to_idx = {name: i for i, name in enumerate(self.joint_names)}
        self.num_joints = len(self.joint_names)

        # Leader states: position, velocity, current
        self.leader_pos = np.zeros(self.num_joints)
        self.leader_vel = np.zeros(self.num_joints)
        self.leader_eff = np.zeros(self.num_joints)
        self.leader_ready = False

        # A small helper to track how many updates we've received for each joint
        self.leader_received = {
            jn: [False, False, False] for jn in self.joint_names
        }

        # Follower states: position, velocity
        self.follower_pos = np.zeros(self.num_joints)
        self.follower_vel = np.zeros(self.num_joints)
        self.follower_ready = False

        # Reference positions (set after first callback)
        self.leader_ref_pos = None
        self.follower_ref_pos = None

        # Robot mass factor
        self.M_n = 1

        # Gains
        self.K_p = {
            "shoulder_pan_joint": 10,
            "shoulder_lift_joint": 10,
            "elbow_joint": 10,
            "wrist_1_joint": 10.0,
            "wrist_2_joint": 1.0,
            "wrist_3_joint": 1.0
        }
        self.K_d = {
            "shoulder_pan_joint": 10.0,
            "shoulder_lift_joint": 10.0,
            "elbow_joint": 10.0,
            "wrist_1_joint": 1.0,
            "wrist_2_joint": 1.0,
            "wrist_3_joint": 1.0
        }
        self.K_f = {
            "shoulder_pan_joint": 0.1,
            "shoulder_lift_joint": 0.1,
            "elbow_joint": 0.1,
            "wrist_1_joint": 0.1,
            "wrist_2_joint": 0.1,
            "wrist_3_joint": 0.1
        }

        # Direction map for follower joints
        self.joint_direction_map = {
            "elbow_joint": -1.0  # invert direction for follower elbow joint
        }

        # Gravity compensation scaling factors
        self.gravity_compensation_scale = {
            "shoulder_lift_joint": rospy.get_param('~gravity_compensation_scale/shoulder_lift_joint', -1.0),
            "elbow_joint": rospy.get_param('~gravity_compensation_scale/elbow_joint', -1.0),
            "wrist_1_joint": rospy.get_param('~gravity_compensation_scale/wrist_1_joint', 1.0)
        }

        # Example gravity coefficients (scaled)
        scale = 10
        self.gravity_coefficients = {
            "shoulder_lift_joint": {
                "A": rospy.get_param('~gravity_coefficients/shoulder_lift_joint/A', 18.0945*scale),
                "B": rospy.get_param('~gravity_coefficients/shoulder_lift_joint/B', 18.1505*scale)
            },
            "elbow_joint": {
                "C": rospy.get_param('~gravity_coefficients/elbow_joint/C', 13*scale),
                "D": rospy.get_param('~gravity_coefficients/elbow_joint/D', 5*scale)
            },
            "wrist_1_joint": {
                "E": rospy.get_param('~gravity_coefficients/wrist_1_joint/E', 100)
            }
        }

        # Publishers for debug
        self.currents_pub = rospy.Publisher('/joint_currents', Float64MultiArray, queue_size=1)
        self.position_term_pub = rospy.Publisher('/position_term', Float64MultiArray, queue_size=1)
        self.velocity_term_pub = rospy.Publisher('/velocity_term', Float64MultiArray, queue_size=1)
        self.torque_term_pub = rospy.Publisher('/torque_term', Float64MultiArray, queue_size=1)

        # Publisher for synchronously setting currents on all joints
        self.sync_current_pub = rospy.Publisher('/sync_set_current', SyncSetCurrent, queue_size=10)

        # Subscribers: we expect the follower states from /joint_states,
        # but the leader states come from 3 separate Float32 topics per joint.
        rospy.Subscriber('/joint_states', JointState, self.follower_joint_states_callback, queue_size=1, tcp_nodelay=True)

        # Instead of handling the control logic in the /joint_torques callback, we just store torque data:
        self.latest_torque = None
        rospy.Subscriber('/joint_torques', Float64MultiArray, self.torque_store_callback, queue_size=1, tcp_nodelay=True)

        # For each leader joint, we have 3 separate topics
        for jn in self.joint_names:
            rospy.Subscriber(f'/dynamixel_states/{jn}/position', Float32,
                             self.leader_position_callback, callback_args=jn)
            rospy.Subscriber(f'/dynamixel_states/{jn}/velocity', Float32,
                             self.leader_velocity_callback, callback_args=jn)
            rospy.Subscriber(f'/dynamixel_states/{jn}/current', Float32,
                             self.leader_current_callback, callback_args=jn)

        # Create a ROS Timer to run our control loop at self.control_frequency
        rospy.Timer(rospy.Duration(1.0 / self.control_frequency), self.control_loop)

        rospy.loginfo("TorqueToCurrentControllerAllJoints node initialized.")

    # --------------------------------------------------------------------------
    # Store the torque array (just saving, not controlling directly)
    # --------------------------------------------------------------------------
    def torque_store_callback(self, msg):
        if len(msg.data) == self.num_joints:
            self.latest_torque = np.array(msg.data, dtype=float)

    # --------------------------------------------------------------------------
    # The actual control logic runs in a timer callback at fixed frequency
    # --------------------------------------------------------------------------
    def control_loop(self, event):
        """
        This callback executes at a fixed rate (e.g., 50 Hz).
        We'll check if we have valid data, then run the control logic.
        """
        if (self.leader_ready and self.follower_ready and
            self.latest_torque is not None):
            self.torque_control_logic(self.latest_torque)

    # --------------------------------------------------------------------------
    # The main PD/gravity control logic extracted into its own method
    # --------------------------------------------------------------------------
    def torque_control_logic(self, tau_res):
        # Apply direction corrections to follower positions
        corrected_follower_pos = np.copy(self.follower_pos)
        for i, jn in enumerate(self.joint_names):
            factor = self.joint_direction_map.get(jn, 1.0)
            corrected_follower_pos[i] *= factor
            if jn == "elbow_joint":
                corrected_follower_pos[i] -= np.pi

        # Position error
        theta_error = ((self.leader_pos - self.leader_ref_pos) -
                       (corrected_follower_pos - self.follower_ref_pos))

        # Apply direction corrections to velocities
        corrected_leader_vel = np.copy(self.leader_vel)
        corrected_follower_vel = np.copy(self.follower_vel)
        for i, jn in enumerate(self.joint_names):
            factor = self.joint_direction_map.get(jn, 1.0)
            corrected_leader_vel[i] *= factor
            corrected_follower_vel[i] *= factor

        dot_theta_error = corrected_leader_vel - corrected_follower_vel

        # Gravity compensation (based on leader's angles)
        gravity_torques = self.compute_gravity_compensation(self.leader_pos)

        # Adjust leader_eff for direction map
        corrected_leader_eff = np.copy(self.leader_eff)
        for i, jn in enumerate(self.joint_names):
            factor = self.joint_direction_map.get(jn, 1.0)
            corrected_leader_eff[i] *= factor

        # Example additional scaling with gravity
        corrected_leader_eff += 2.67 * gravity_torques

        # Torque error
        tau_error = corrected_leader_eff - tau_res

        # PD + feedforward torque control (example usage, might be omitted)
        term1 = np.zeros(self.num_joints)
        term2 = np.zeros(self.num_joints)
        term3 = np.zeros(self.num_joints)

        for i, jn in enumerate(self.joint_names):
            term1[i] = (self.M_n / 2) * self.K_p[jn] * theta_error[i]      # Position term
            term2[i] = (self.M_n / 2) * self.K_d[jn] * dot_theta_error[i]  # Velocity term
            term3[i] = 0.5 * self.K_f[jn] * tau_error[i]                   # Torque/effort term

        # Reference torque (for demonstration, user might add these up)
        tau_ref = gravity_torques

        # Convert to current (basic assumption: current ~ -tau_ref)
        current_values = -tau_ref

        # Ensure 16-bit int range
        current_values = np.clip(current_values, -32768, 32767).astype(np.int16)

        # Check current limit
        if np.any(np.abs(current_values) > self.current_limit):
            rospy.logerr("Current limit exceeded. Stopping...")
            rospy.signal_shutdown("Current limit exceeded.")
            return

        # Debug publish: Show the computed torque (as Float64MultiArray)
        current_msg = Float64MultiArray()
        current_msg.data = tau_ref.tolist()
        self.currents_pub.publish(current_msg)

        # Publish debug terms
        position_msg = Float64MultiArray()
        position_msg.data = theta_error.tolist()
        self.position_term_pub.publish(position_msg)

        velocity_msg = Float64MultiArray()
        velocity_msg.data = term2.tolist()
        self.velocity_term_pub.publish(velocity_msg)

        torque_msg = Float64MultiArray()
        torque_msg.data = term3.tolist()
        self.torque_term_pub.publish(torque_msg)

        # Finally publish the SyncSetCurrent if we're allowed to send commands
        if self.send_commands:
            sync_msg = SyncSetCurrent()
            sync_msg.currents = [0] * self.num_joints

            # Fill in each motor's current in ascending order of motor IDs
            motor_ids = sorted(self.dynamixel_to_joint.keys())  # e.g., [1, 2, 3, 4, 5, 6]
            for i, motor_id in enumerate(motor_ids):
                jn = self.dynamixel_to_joint[motor_id]
                idx = self.name_to_idx[jn]
                sync_msg.currents[i] = int(current_values[idx])

            self.sync_current_pub.publish(sync_msg)

    # --------------------------------------------------------------------------
    # Leader callbacks: position, velocity, current
    # --------------------------------------------------------------------------
    def leader_position_callback(self, msg, joint_name):
        idx = self.name_to_idx[joint_name]
        self.leader_pos[idx] = msg.data
        self.leader_received[joint_name][0] = True
        self.update_leader_ready()

    def leader_velocity_callback(self, msg, joint_name):
        idx = self.name_to_idx[joint_name]
        self.leader_vel[idx] = msg.data
        self.leader_received[joint_name][1] = True
        self.update_leader_ready()

    def leader_current_callback(self, msg, joint_name):
        idx = self.name_to_idx[joint_name]
        self.leader_eff[idx] = msg.data
        self.leader_received[joint_name][2] = True
        self.update_leader_ready()

    def update_leader_ready(self):
        """
        If every joint has received at least one position, velocity, and current update,
        then mark leader_ready = True.
        """
        for jn in self.joint_names:
            if not all(self.leader_received[jn]):  # [pos, vel, eff] all True?
                return
        # If we got here, it means all are True
        if self.leader_ref_pos is None:
            self.leader_ref_pos = np.copy(self.leader_pos)
        self.leader_ready = True

    # --------------------------------------------------------------------------
    # Follower states callback
    # --------------------------------------------------------------------------
    def follower_joint_states_callback(self, msg):
        received_joints = set(msg.name)
        if not all(j in received_joints for j in self.joint_names):
            return

        for i, name in enumerate(msg.name):
            if name in self.name_to_idx:
                idx = self.name_to_idx[name]
                self.follower_pos[idx] = msg.position[i]
                self.follower_vel[idx] = msg.velocity[i]

        if self.follower_ref_pos is None:
            self.follower_ref_pos = np.copy(self.follower_pos)
            # Apply corrections for follower's initial offset/direction
            for i, jn in enumerate(self.joint_names):
                factor = self.joint_direction_map.get(jn, 1.0)
                self.follower_ref_pos[i] *= factor
                if jn == "elbow_joint":
                    self.follower_ref_pos[i] -= np.pi

        self.follower_ready = True

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    controller = TorqueToCurrentControllerAllJoints()
    controller.run()
