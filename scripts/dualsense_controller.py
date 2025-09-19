#!/usr/bin/env python3
"""
DualSense Controller for 4-DOF Humanoid Arm Control
Maps PlayStation 5 DualSense controller inputs to joint positions
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String
from sensor_msgs.msg import Joy, JointState
import math

class DualSenseController(Node):
    def __init__(self):
        super().__init__('dualsense_controller')
        
        # Publisher for joint commands
        self.joint_pub = self.create_publisher(
            Float64MultiArray,
            '/forward_position_controller/commands',
            10
        )
        
        # Publisher for control mode status
        self.mode_pub = self.create_publisher(
            String,
            '/dualsense_controller/mode',
            10
        )
        
        # Publisher for target joint states (for PlotJuggler comparison)
        self.target_joint_pub = self.create_publisher(
            JointState,
            '/joint_targets',
            10
        )
        
        # Subscriber for joystick input
        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )
        
        # Controller state - 4 joints: shoulder_roll, shoulder_pitch, shoulder_yaw, elbow_pitch
        self.joint_positions = [0.0, 0.0, 0.0, 0.0]
        self.joint_velocities = [0.0, 0.0, 0.0, 0.0]
        
        # Joint limits (from URDF)
        self.joint_limits = {
            'shoulder_roll': (-3.141593, 1.570796),
            'shoulder_pitch': (-3.141593, 0.0),
            'shoulder_yaw': (-1.22173, 0.349066), 
            'elbow_pitch': (0.0, 1.570796)
        }
        
        # Control parameters
        self.velocity_scale = 2.0      # rad/s max velocity
        self.deadzone = 0.15           # Joystick deadzone
        self.precision_factor = 0.3    # Precision mode factor
        
        # Button mapping (DualSense)
        self.button_map = {
            'cross': 0, 'circle': 1, 'square': 2, 'triangle': 3,
            'L1': 4, 'R1': 5, 'L2': 6, 'R2': 7,
            'share': 8, 'options': 9, 'PS': 10,
            'L3': 11, 'R3': 12
        }
        
        # Axis mapping
        self.axis_map = {
            'left_stick_x': 0, 'left_stick_y': 1, 'L2_trigger': 2,
            'right_stick_x': 3, 'right_stick_y': 4, 'R2_trigger': 5,
            'dpad_x': 6, 'dpad_y': 7
        }
        
        # Control modes
        self.control_mode = "velocity"   # "position", "velocity", or "ik"
        self.precision_mode = False      # Precision mode for fine control
        
        # IK mode parameters - start in comfortable position
        # Max reach now ≈ 0.589m, much more workspace available!
        self.end_effector_position = [0.35, 0.0, 0.25]  # [x, y, z] in meters - better working position
        self.ik_scale = 0.4  # Scale factor for end-effector movement (can be faster now)
        
        # Timer for continuous control updates
        self.control_timer = self.create_timer(0.02, self.update_joints)  # 50 Hz
        
        self.connection_status = "Disconnected"
        self.last_joy_time = self.get_clock().now()
        
        # Publish initial mode
        self.create_timer(1.0, self.publish_initial_mode)
        
        self.get_logger().info("4-DOF Humanoid Arm DualSense Controller initialized")
        self.get_logger().info("Controls:")
        self.get_logger().info("  JOINT MODE - Left Stick Y: Shoulder Roll, X: Shoulder Pitch")
        self.get_logger().info("              Right Stick X: Shoulder Yaw, Y: Elbow Pitch")
        self.get_logger().info("  IK MODE - Left Stick: Move end-effector in horizontal plane")
        self.get_logger().info("           Right Stick Y: Move end-effector up/down (elevation)")
        self.get_logger().info("  L2/R2: Precision mode (hold)")
        self.get_logger().info("  Options: Reset to home position")
        self.get_logger().info("  Share: Cycle control mode (vel → pos → ik)")
        
    def apply_deadzone(self, value, deadzone=None):
        """Apply deadzone to joystick input"""
        if deadzone is None:
            deadzone = self.deadzone
            
        if abs(value) < deadzone:
            return 0.0
        else:
            sign = 1.0 if value > 0 else -1.0
            return sign * (abs(value) - deadzone) / (1.0 - deadzone)
    
    def clamp_joint(self, joint_idx, position):
        """Clamp joint position to its limits"""
        joint_names = ['shoulder_roll', 'shoulder_pitch', 'shoulder_yaw', 'elbow_pitch']
        joint_name = joint_names[joint_idx]
        min_pos, max_pos = self.joint_limits[joint_name]
        return max(min_pos, min(max_pos, position))
    
    def joy_callback(self, msg):
        """Process joystick input"""
        self.last_joy_time = self.get_clock().now()
        self.connection_status = "Connected"
        
        if len(msg.axes) < 8 or len(msg.buttons) < 13:
            return
            
        # Get stick inputs
        left_x = self.apply_deadzone(msg.axes[self.axis_map['left_stick_x']])
        left_y = self.apply_deadzone(msg.axes[self.axis_map['left_stick_y']])
        right_x = self.apply_deadzone(msg.axes[self.axis_map['right_stick_x']])
        right_y = self.apply_deadzone(msg.axes[self.axis_map['right_stick_y']])
        
        # Debug: Log stick inputs occasionally
        if hasattr(self, '_debug_counter'):
            self._debug_counter += 1
        else:
            self._debug_counter = 0
        
        if self._debug_counter % 50 == 0 and (abs(left_x) > 0.01 or abs(left_y) > 0.01 or abs(right_x) > 0.01 or abs(right_y) > 0.01):
            self.get_logger().info(f"🕹️ Sticks: L({left_x:.2f},{left_y:.2f}) R({right_x:.2f},{right_y:.2f}) Mode:{self.control_mode}")
        
        # Get trigger values (for precision mode)
        l2_trigger = msg.axes[self.axis_map['L2_trigger']]
        r2_trigger = msg.axes[self.axis_map['R2_trigger']]
        
        # Precision mode when triggers are held
        self.precision_mode = (l2_trigger < -0.5) or (r2_trigger < -0.5)
        precision = self.precision_factor if self.precision_mode else 1.0
        
                
        # Control mode switching - cycle through all modes
        if msg.buttons[self.button_map['share']]:
            if not hasattr(self, '_share_pressed') or not self._share_pressed:
                self._share_pressed = True
                old_mode = self.control_mode
                if self.control_mode == "velocity":
                    self.control_mode = "position"
                elif self.control_mode == "position":
                    self.control_mode = "ik"
                    # Reset to comfortable working position when entering IK mode
                    self.end_effector_position = [0.35, 0.0, 0.25]
                    self.get_logger().info(f"🎮 Entered IK mode - End-effector reset to: {self.end_effector_position}")
                else:  # ik
                    self.control_mode = "velocity"
                
                self.get_logger().info(f"🎮 Mode switch: {old_mode.upper()} → {self.control_mode.upper()}")
                
                # Publish mode change
                mode_msg = String()
                mode_msg.data = self.control_mode.upper()
                self.mode_pub.publish(mode_msg)
        else:
            if hasattr(self, '_share_pressed'):
                self._share_pressed = False
        
        # Reset position
        if msg.buttons[self.button_map['options']]:
            self.joint_positions = [0.0, 0.0, 0.0, 0.0]
            self.joint_velocities = [0.0, 0.0, 0.0, 0.0]
            self.get_logger().info("Reset to zero position")
        
        # Joint control based on mode
        dt = 0.02  # 50 Hz update rate
        
        if self.control_mode == "ik":
            # Inverse Kinematics Mode - intuitive end-effector control
            # Left stick: Move in horizontal plane (forward/back, left/right)
            # Right stick Y: Move up/down (elevation)
            
            # Track if any movement occurred
            moved = False
            old_pos = self.end_effector_position[:]
            
            if abs(left_y) > 0.01:  # Left stick Y = forward/backward
                self.end_effector_position[0] += left_y * self.ik_scale * precision * dt  # X-axis (forward/back)
                moved = True
            if abs(left_x) > 0.01:  # Left stick X = left/right  
                self.end_effector_position[1] += left_x * self.ik_scale * precision * dt  # Y-axis (left/right)
                moved = True
            if abs(right_y) > 0.01:  # Right stick Y = up/down
                self.end_effector_position[2] += -right_y * self.ik_scale * precision * dt  # Z-axis (up/down)
                moved = True
            
            # Debug: Log movement occasionally  
            if moved and hasattr(self, '_ik_move_counter'):
                self._ik_move_counter += 1
                if self._ik_move_counter % 25 == 0:
                    self.get_logger().info(f"🕹️ IK movement: {old_pos} → {self.end_effector_position}")
            elif moved:
                self._ik_move_counter = 1
            
            # Simple clamping - let IK solver handle reachability
            self.end_effector_position[0] = max(0.2, min(0.6, self.end_effector_position[0]))
            self.end_effector_position[1] = max(-0.3, min(0.3, self.end_effector_position[1]))
            self.end_effector_position[2] = max(0.05, min(0.4, self.end_effector_position[2])) 
            
            # Solve inverse kinematics to get joint angles
            joint_angles = self.solve_ik(self.end_effector_position)
            if joint_angles is not None:
                self.joint_positions = joint_angles
                # Reset failure counter on success
                if hasattr(self, '_ik_fail_counter'):
                    self._ik_fail_counter = 0
            else:
                # If IK fails, log it but keep previous position
                if hasattr(self, '_ik_fail_counter'):
                    self._ik_fail_counter += 1
                else:
                    self._ik_fail_counter = 0
                
                if self._ik_fail_counter % 25 == 0:  # Log every 0.5 seconds
                    x, y, z = self.end_effector_position
                    distance = (x*x + y*y + z*z)**0.5
                    self.get_logger().warn(f"⚠️ IK failed: target=({x:.3f},{y:.3f},{z:.3f}) dist={distance:.3f}m")
        
        else:
            # Joint control modes (position/velocity)
            
            # Left stick Y controls Shoulder Roll (joint 0) - REVERSED
            if abs(left_y) > 0.01:
                if self.control_mode == "position":
                    target = -left_y * 1.5 * precision  # Scale for shoulder roll range
                    self.joint_positions[0] = self.clamp_joint(0, target)
                else:  # velocity mode
                    vel = -left_y * self.velocity_scale * precision
                    self.joint_positions[0] = self.clamp_joint(0, self.joint_positions[0] + vel * dt)
            
            # Left stick X controls Shoulder Pitch (joint 1) - REVERSED
            if abs(left_x) > 0.01:
                if self.control_mode == "position":
                    target = left_x * 1.5 * precision  # Scale for shoulder pitch range
                    self.joint_positions[1] = self.clamp_joint(1, target)
                else:  # velocity mode
                    vel = left_x * self.velocity_scale * precision
                    self.joint_positions[1] = self.clamp_joint(1, self.joint_positions[1] + vel * dt)
            
            # Right stick X controls Shoulder Yaw (joint 2)
            if abs(right_x) > 0.01:
                if self.control_mode == "position":
                    target = right_x * 0.7 * precision  # Scale for shoulder yaw range
                    self.joint_positions[2] = self.clamp_joint(2, target)
                else:  # velocity mode
                    vel = right_x * self.velocity_scale * precision
                    self.joint_positions[2] = self.clamp_joint(2, self.joint_positions[2] + vel * dt)
            
            # Right stick Y controls Elbow Pitch (joint 3)
            if abs(right_y) > 0.01:
                if self.control_mode == "position":
                    target = -right_y * 0.7 * precision  # Scale for elbow range
                    self.joint_positions[3] = self.clamp_joint(3, target)
                else:  # velocity mode
                    vel = -right_y * self.velocity_scale * precision
                    self.joint_positions[3] = self.clamp_joint(3, self.joint_positions[3] + vel * dt)
        
        # D-pad for fine adjustments to all joints
        dpad_x = msg.axes[self.axis_map['dpad_x']] if len(msg.axes) > 6 else 0.0
        dpad_y = msg.axes[self.axis_map['dpad_y']] if len(msg.axes) > 7 else 0.0
        
        # Use L1/R1 buttons to select which joint the D-pad controls
        if msg.buttons[self.button_map['L1']] and abs(dpad_y) > 0.5:  # L1 + D-pad for shoulder roll
            adjustment = 0.05 * (-dpad_y) * precision
            self.joint_positions[0] = self.clamp_joint(0, self.joint_positions[0] + adjustment)
            
        if msg.buttons[self.button_map['L1']] and abs(dpad_x) > 0.5:  # L1 + D-pad for shoulder pitch
            adjustment = 0.05 * dpad_x * precision
            self.joint_positions[1] = self.clamp_joint(1, self.joint_positions[1] + adjustment)
            
        if msg.buttons[self.button_map['R1']] and abs(dpad_y) > 0.5:  # R1 + D-pad for shoulder yaw
            adjustment = 0.05 * (-dpad_y) * precision
            self.joint_positions[2] = self.clamp_joint(2, self.joint_positions[2] + adjustment)
            
        if msg.buttons[self.button_map['R1']] and abs(dpad_x) > 0.5:  # R1 + D-pad for elbow pitch
            adjustment = 0.05 * dpad_x * precision
            self.joint_positions[3] = self.clamp_joint(3, self.joint_positions[3] + adjustment)
    
    def solve_ik(self, target_pos):
        """Improved IK for straight-line end-effector motion"""
        import math
        
        x, y, z = target_pos
        
        # Link lengths from URDF analysis
        L1 = 0.05   # Base height (Component1 to roll joint)
        L2 = 0.075  # Roll to pitch effective distance 
        L3 = 0.18   # Pitch to yaw distance
        L4 = 0.19   # Yaw joint to elbow joint
        L5 = 0.3    # Elbow joint to actual end-effector tip
        
        try:
            # Step 1: Calculate target position for the elbow joint
            # The end-effector is L5 distance away from elbow joint
            # We need to work backwards to find where the elbow joint should be
            
            # Direction from base to end-effector target
            if abs(x) < 0.001 and abs(y) < 0.001:
                shoulder_roll = 0.0
                target_direction_xy = [1.0, 0.0]
            else:
                shoulder_roll = math.atan2(y, x)
                r_xy = math.sqrt(x*x + y*y)
                target_direction_xy = [x/r_xy, y/r_xy]
            
            # Calculate where the elbow joint needs to be to place end-effector at target
            # If end-effector extends backward from elbow, then elbow must be CLOSER to base
            elbow_target_x = x - L5 * target_direction_xy[0]  # Elbow closer to base than end-effector
            elbow_target_y = y - L5 * target_direction_xy[1]
            elbow_target_z = z  # Z stays same (simplified assumption)
            
            # Step 2: Now solve IK to the elbow joint position
            r_xy_elbow = math.sqrt(elbow_target_x*elbow_target_x + elbow_target_y*elbow_target_y)
            z_adj = elbow_target_z
            
            # Step 3: 2-link IK to elbow position
            upper_arm = L2 + L3  # Combined shoulder segment = 0.255m
            forearm = L4         # Just to elbow joint = 0.19m
            
            # Distance to elbow target from shoulder
            elbow_distance = math.sqrt(r_xy_elbow*r_xy_elbow + z_adj*z_adj)
            
            # Check reachability for elbow position
            max_reach_elbow = upper_arm + forearm  # 0.255 + 0.19 = 0.445m (to elbow joint)
            min_reach_elbow = abs(upper_arm - forearm)  # |0.255 - 0.19| = 0.065m
            
            if elbow_distance > max_reach_elbow * 0.98 or elbow_distance < min_reach_elbow:
                # Debug: Log why it failed
                if hasattr(self, '_ik_debug_counter'):
                    self._ik_debug_counter += 1
                else:
                    self._ik_debug_counter = 0
                
                if self._ik_debug_counter % 50 == 0:
                    self.get_logger().warn(
                        f"🔍 IK unreachable: elbow_dist={elbow_distance:.3f}m, "
                        f"limits=[{min_reach_elbow:.3f}, {max_reach_elbow*0.95:.3f}]m, "
                        f"end_effector=({x:.3f},{y:.3f},{z:.3f}), elbow=({elbow_target_x:.3f},{elbow_target_y:.3f},{elbow_target_z:.3f})"
                    )
                return None  # Unreachable
            
            # Step 4: Calculate elbow angle using law of cosines (to elbow position)
            cos_elbow = (upper_arm*upper_arm + forearm*forearm - elbow_distance*elbow_distance) / (2*upper_arm*forearm)
            cos_elbow = max(-1, min(1, cos_elbow))
            
            # Elbow angle (internal angle between upper arm and forearm)
            elbow_internal_angle = math.acos(cos_elbow)
            
            # Convert to joint angle (0 = straight, positive = bend)
            elbow_pitch = elbow_internal_angle  # Direct mapping
            
            # Step 5: Calculate shoulder pitch (to elbow position)
            # Angle from horizontal to elbow target
            elbow_angle = math.atan2(z_adj, r_xy_elbow)
            
            # Angle from upper arm to elbow line
            cos_shoulder = (upper_arm*upper_arm + elbow_distance*elbow_distance - forearm*forearm) / (2*upper_arm*elbow_distance)
            cos_shoulder = max(-1, min(1, cos_shoulder))
            shoulder_angle_offset = math.acos(cos_shoulder)
            
            # Shoulder pitch (negative convention for downward)
            shoulder_pitch = elbow_angle - shoulder_angle_offset
            
            # Step 6: Shoulder yaw (keep simple)
            shoulder_yaw = 0.0
            
            # Step 7: Create and clamp joint angles
            joint_angles = [
                self.clamp_joint(0, shoulder_roll),
                self.clamp_joint(1, shoulder_pitch), 
                self.clamp_joint(2, shoulder_yaw),
                self.clamp_joint(3, elbow_pitch)
            ]
            
            return joint_angles
            
        except (ValueError, ZeroDivisionError, OverflowError):
            return None
    
    def publish_initial_mode(self):
        """Publish initial control mode to GUI"""
        mode_msg = String()
        mode_msg.data = self.control_mode.upper()
        self.mode_pub.publish(mode_msg)
        self.get_logger().info(f"Published initial mode: {self.control_mode.upper()}")
        # Cancel this timer after first run
        self.create_timer(0.1, lambda: None).cancel()
    
    def update_joints(self):
        """Publish joint commands and check connection"""
        # Check connection timeout
        current_time = self.get_clock().now()
        time_since_joy = (current_time - self.last_joy_time).nanoseconds / 1e9
        
        if time_since_joy > 1.0:  # 1 second timeout
            self.connection_status = "Disconnected"
        
        # Publish joint commands
        msg = Float64MultiArray()
        msg.data = self.joint_positions.copy()
        self.joint_pub.publish(msg)
        
        # Publish target joint states for PlotJuggler
        target_msg = JointState()
        target_msg.header.stamp = self.get_clock().now().to_msg()
        target_msg.name = ['shoulder_roll', 'shoulder_pitch', 'shoulder_yaw', 'elbow_pitch']
        target_msg.position = self.joint_positions.copy()
        target_msg.velocity = [0.0] * 4
        target_msg.effort = [0.0] * 4
        self.target_joint_pub.publish(target_msg)
        
        # Log status (throttled)
        if hasattr(self, '_status_counter'):
            self._status_counter += 1
        else:
            self._status_counter = 0
            
        if self._status_counter % 100 == 0:  # Every 2 seconds
            mode_text = self.control_mode.upper()
            precision_text = " [PRECISION]" if self.precision_mode else ""
            
            if self.control_mode == "ik":
                self.get_logger().info(
                    f"Controller: {self.connection_status} | Mode: {mode_text}{precision_text} | "
                    f"Target: X={self.end_effector_position[0]:.3f} Y={self.end_effector_position[1]:.3f} Z={self.end_effector_position[2]:.3f} | "
                    f"Joints: {math.degrees(self.joint_positions[0]):+4.0f}° {math.degrees(self.joint_positions[1]):+4.0f}° "
                    f"{math.degrees(self.joint_positions[2]):+4.0f}° {math.degrees(self.joint_positions[3]):+4.0f}°"
                )
            else:
                self.get_logger().info(
                    f"Controller: {self.connection_status} | Mode: {mode_text}{precision_text} | "
                    f"SR: {math.degrees(self.joint_positions[0]):+5.1f}° | "
                    f"SP: {math.degrees(self.joint_positions[1]):+5.1f}° | "
                    f"SY: {math.degrees(self.joint_positions[2]):+5.1f}° | "
                    f"EP: {math.degrees(self.joint_positions[3]):+5.1f}°"
                )

def main():
    rclpy.init()
    
    controller = DualSenseController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()