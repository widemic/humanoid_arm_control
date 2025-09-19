#!/usr/bin/env python3
"""
4-DOF Humanoid Arm Control GUI
Adapted from 2-DOF RRBot system for humanoid arm control
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState, Joy
import tkinter as tk
from tkinter import ttk
import math
import time

class HumanoidArmGUI(Node):
    def __init__(self):
        super().__init__('humanoid_arm_gui')
        
        # Create publisher (can switch between different control modes)
        self.control_mode = "direct"  # Options: "direct", "realistic", "real_world"
        
        if self.control_mode == "real_world":
            self.publisher = self.create_publisher(
                Float64MultiArray, 
                '/real_world_servo_controller/commands', 
                10
            )
        elif self.control_mode == "realistic":
            self.publisher = self.create_publisher(
                Float64MultiArray, 
                '/realistic_actuator_controller/commands', 
                10
            )
        else:
            self.publisher = self.create_publisher(
                Float64MultiArray, 
                '/forward_position_controller/commands', 
                10
            )
        
        # Subscribe to joint states for effort feedback
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        
        # Subscribe to gamepad input for status display
        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )
        
        # Publisher for auto-PID tuning triggers
        from std_msgs.msg import String
        self.auto_tuning_trigger_pub = self.create_publisher(
            String,
            '/auto_pid_tuner/trigger',
            10
        )
        
        # Publisher for dynamic effort limits
        self.effort_limits_pub = self.create_publisher(
            Float64MultiArray,
            '/humanoid_arm/effort_limits',
            10
        )
        
        # Subscribe to PID gain updates from auto tuner
        self.pid_gains_sub = self.create_subscription(
            String,
            '/auto_pid_tuner/parameters',
            self.pid_gains_callback,
            10
        )
        
        # Subscribe to external position commands (from DualSense controller)
        self.external_commands_sub = self.create_subscription(
            Float64MultiArray,
            '/forward_position_controller/commands',
            self.external_commands_callback,
            10
        )
        
        # Subscribe to DualSense control mode changes
        self.mode_sub = self.create_subscription(
            String,
            '/dualsense_controller/mode',
            self.control_mode_callback,
            10
        )
        
        # Current PID gains for display (4 joints)
        self.current_pid_gains = {
            'shoulder_roll': {'kp': 200.0, 'kd': 20.0},
            'shoulder_pitch': {'kp': 180.0, 'kd': 18.0},
            'shoulder_yaw': {'kp': 150.0, 'kd': 15.0},
            'elbow_pitch': {'kp': 120.0, 'kd': 12.0}
        }
        
        # Gamepad status
        self.gamepad_connected = False
        self.gamepad_last_seen = 0.0
        self.current_control_mode = "VELOCITY"  # Track DualSense control mode
        
        # Initialize GUI
        self.root = tk.Tk()
        self.root.title("4-DOF Humanoid Arm Control System")
        self.root.geometry("900x800")  # Larger for 4 joints
        self.root.minsize(850, 750)
        
        # Joint positions (4 DOF)
        self.shoulder_roll_var = tk.DoubleVar(value=0.0)
        self.shoulder_pitch_var = tk.DoubleVar(value=0.0) 
        self.shoulder_yaw_var = tk.DoubleVar(value=0.0)
        self.elbow_pitch_var = tk.DoubleVar(value=0.0)
        
        # Effort limit variables (dynamically adjustable)
        self.shoulder_roll_effort_var = tk.DoubleVar(value=100.0)
        self.shoulder_pitch_effort_var = tk.DoubleVar(value=80.0)
        self.shoulder_yaw_effort_var = tk.DoubleVar(value=60.0) 
        self.elbow_pitch_effort_var = tk.DoubleVar(value=40.0)
        
        # Current joint positions from joint_states
        self.current_positions = [0.0, 0.0, 0.0, 0.0]
        
        # Joint effort limits based on URDF
        self.joint_torque_limits = [100.0, 80.0, 60.0, 40.0]  # Nm
        
        # Joint velocity limits  
        self.joint_velocity_limits = [5.0, 5.0, 5.0, 5.0]  # rad/s
        
        # Current joint efforts and velocities
        self.current_efforts = [0.0, 0.0, 0.0, 0.0]
        self.current_velocities = [0.0, 0.0, 0.0, 0.0]
        
        # Joint names
        self.joint_names = ['shoulder_roll', 'shoulder_pitch', 'shoulder_yaw', 'elbow_pitch']
        
        # Create widgets
        self.create_widgets()
        
        # Timer for publishing
        self.timer = self.create_timer(0.1, self.publish_commands)
        
        # Timer for updating GUI displays
        self.gui_update_timer = self.create_timer(0.5, self.update_gui_displays)
        
    def joint_state_callback(self, msg):
        """Update current joint states"""
        try:
            for i, joint_name in enumerate(self.joint_names):
                if joint_name in msg.name:
                    joint_idx = msg.name.index(joint_name)
                    self.current_positions[i] = msg.position[joint_idx]
                    
                    if len(msg.effort) > joint_idx:
                        self.current_efforts[i] = msg.effort[joint_idx]
                    if len(msg.velocity) > joint_idx:
                        self.current_velocities[i] = msg.velocity[joint_idx]
                        
        except (ValueError, IndexError):
            pass
    
    def pid_gains_callback(self, msg):
        """Update PID gains from auto tuner"""
        try:
            # Parse string message from auto tuner
            lines = msg.data.strip().split('\n')
            for line in lines:
                if ':' in line and 'P=' in line:
                    # Parse line like "shoulder_roll: P=150.5, I=0.123, D=12.34"
                    joint_name = line.split(':')[0].strip()
                    gains_part = line.split(':')[1].strip()
                    
                    # Extract P, I, D values
                    p_val = float(gains_part.split('P=')[1].split(',')[0])
                    i_val = float(gains_part.split('I=')[1].split(',')[0]) 
                    d_val = float(gains_part.split('D=')[1])
                    
                    if joint_name in self.current_pid_gains:
                        self.current_pid_gains[joint_name]['kp'] = p_val
                        self.current_pid_gains[joint_name]['ki'] = i_val
                        self.current_pid_gains[joint_name]['kd'] = d_val
                
            self.get_logger().info("✅ Updated PID gains from auto tuner")
                
        except Exception as e:
            self.get_logger().warn(f"Failed to parse PID gains: {e}")
    
    def joy_callback(self, msg):
        """Track gamepad connection status"""
        self.gamepad_connected = True
        self.gamepad_last_seen = time.time()
        
    def create_widgets(self):
        # Create notebook for tabs
        notebook = ttk.Notebook(self.root)
        notebook.pack(fill="both", expand=True, padx=10, pady=(10, 5))
        
        # Position Control Tab
        pos_frame = ttk.Frame(notebook)
        notebook.add(pos_frame, text="Position Control")
        self.create_position_controls(pos_frame)
        
        # Position Monitor Tab
        monitor_frame = ttk.Frame(notebook)
        notebook.add(monitor_frame, text="Position Monitor")
        self.create_position_monitor_tab(monitor_frame)
        
        # Auto-PID Tuning Tab (always available)
        pid_frame = ttk.Frame(notebook)
        notebook.add(pid_frame, text="Auto-PID Tuning")
        self.create_pid_tuning_tab(pid_frame)
        
        # Effort Limits Tab 
        effort_frame = ttk.Frame(notebook)
        notebook.add(effort_frame, text="Effort Limits")
        self.create_effort_limits_tab(effort_frame)
        
        # Status frame at bottom - always visible
        status_frame = tk.Frame(self.root, relief="sunken", bd=1)
        status_frame.pack(fill="x", side="bottom", padx=10, pady=5)
        
        # Main status
        self.status_label = tk.Label(status_frame, text="4-DOF Humanoid Arm Ready")
        self.status_label.pack()
        
        # Gamepad status
        gamepad_frame = tk.Frame(status_frame, relief="raised", bd=1)
        gamepad_frame.pack(fill="x", pady=3)
        
        tk.Label(gamepad_frame, text="🎮 DualSense Controller:", font=("Arial", 10, "bold")).pack(side=tk.LEFT)
        self.gamepad_status_label = tk.Label(
            gamepad_frame, 
            text="Disconnected", 
            fg="red", 
            font=("Arial", 10, "bold"),
            width=12
        )
        self.gamepad_status_label.pack(side=tk.LEFT, padx=10)
        
        # Control mode display
        tk.Label(gamepad_frame, text="Mode:", font=("Arial", 10)).pack(side=tk.LEFT, padx=(20, 5))
        self.control_mode_label = tk.Label(
            gamepad_frame,
            text="VELOCITY", 
            fg="blue", 
            font=("Arial", 10, "bold"),
            width=10
        )
        self.control_mode_label.pack(side=tk.LEFT)
        
    def create_position_controls(self, parent):
        tk.Label(parent, text="4-DOF Humanoid Arm Position Control", font=("Arial", 16, "bold")).pack(pady=10)
        
        # Joint control widgets
        joint_vars = [self.shoulder_roll_var, self.shoulder_pitch_var, 
                     self.shoulder_yaw_var, self.elbow_pitch_var]
        joint_limits = [(-3.14, 1.57), (-3.14, 0.0), (-1.22, 0.35), (0.0, 1.57)]
        joint_display_names = ["Shoulder Roll", "Shoulder Pitch", "Shoulder Yaw", "Elbow Pitch"]
        
        for i, (var, limits, name) in enumerate(zip(joint_vars, joint_limits, joint_display_names)):
            # Joint control frame
            joint_frame = tk.LabelFrame(parent, text=f"{name} Control", font=("Arial", 12, "bold"))
            joint_frame.pack(fill="x", padx=20, pady=10)
            
            # Position slider
            slider_frame = tk.Frame(joint_frame)
            slider_frame.pack(pady=5)
            
            tk.Label(slider_frame, text=f"{limits[0]:.2f}").pack(side=tk.LEFT)
            scale = tk.Scale(
                slider_frame,
                from_=limits[0],
                to=limits[1], 
                resolution=0.01,
                orient=tk.HORIZONTAL,
                length=400,
                variable=var
            )
            scale.pack(side=tk.LEFT, padx=10)
            tk.Label(slider_frame, text=f"{limits[1]:.2f}").pack(side=tk.LEFT)
            
            # Effort and velocity displays
            displays_frame = tk.Frame(joint_frame)
            displays_frame.pack(pady=5)
            
            # Effort display
            effort_frame = tk.Frame(displays_frame)
            effort_frame.pack(side=tk.LEFT, padx=20)
            tk.Label(effort_frame, text="Effort:").pack(side=tk.LEFT)
            effort_bar = ttk.Progressbar(effort_frame, length=150, mode='determinate')
            effort_bar.pack(side=tk.LEFT, padx=5)
            effort_label = tk.Label(effort_frame, text="0.0 Nm")
            effort_label.pack(side=tk.LEFT, padx=5)
            
            # Velocity display  
            vel_frame = tk.Frame(displays_frame)
            vel_frame.pack(side=tk.LEFT, padx=20)
            tk.Label(vel_frame, text="Velocity:").pack(side=tk.LEFT)
            vel_bar = ttk.Progressbar(vel_frame, length=150, mode='determinate')
            vel_bar.pack(side=tk.LEFT, padx=5)
            vel_label = tk.Label(vel_frame, text="0.0 rad/s")
            vel_label.pack(side=tk.LEFT, padx=5)
            
            # Store references for updating
            setattr(self, f'effort_bar_{i}', effort_bar)
            setattr(self, f'effort_label_{i}', effort_label)
            setattr(self, f'vel_bar_{i}', vel_bar)
            setattr(self, f'vel_label_{i}', vel_label)
        
        # Control mode selection
        control_mode_frame = tk.LabelFrame(parent, text="Control Mode", font=("Arial", 12, "bold"))
        control_mode_frame.pack(fill="x", padx=20, pady=10)
        
        self.control_mode_var = tk.StringVar(value=self.control_mode)
        
        modes = [
            ("Direct ROS2 Control", "direct"),
            ("Realistic Servo", "realistic"), 
            ("Real-World Servo", "real_world")
        ]
        
        for text, mode in modes:
            tk.Radiobutton(
                control_mode_frame,
                text=text,
                variable=self.control_mode_var,
                value=mode,
                command=self.change_control_mode,
                font=("Arial", 10)
            ).pack(anchor="w", padx=10, pady=2)
        
        # Reset button
        reset_frame = tk.Frame(parent)
        reset_frame.pack(pady=20)
        
        reset_button = tk.Button(
            reset_frame,
            text="🔄 Reset All Joints to Zero",
            command=self.reset_joints,
            bg="lightblue",
            font=("Arial", 12),
            padx=20
        )
        reset_button.pack()

    def create_position_monitor_tab(self, parent):
        """Create position monitoring tab for 4 joints"""
        tk.Label(parent, text="4-DOF Position Monitor", font=("Arial", 14, "bold")).pack(pady=20)
        
        # Create monitoring for each joint
        joint_vars = [self.shoulder_roll_var, self.shoulder_pitch_var,
                     self.shoulder_yaw_var, self.elbow_pitch_var]
        joint_names = ["Shoulder Roll", "Shoulder Pitch", "Shoulder Yaw", "Elbow Pitch"]
        
        for i, (var, name) in enumerate(zip(joint_vars, joint_names)):
            joint_frame = tk.LabelFrame(parent, text=f"{name} Tracking", font=("Arial", 11, "bold"))
            joint_frame.pack(fill="x", padx=10, pady=5)
            
            # Target, current, error displays in one row
            display_frame = tk.Frame(joint_frame)
            display_frame.pack(fill="x", padx=5, pady=5)
            
            # Target
            target_frame = tk.Frame(display_frame)
            target_frame.pack(side=tk.LEFT, fill="x", expand=True)
            tk.Label(target_frame, text="Target:", font=("Arial", 9, "bold")).pack(anchor="w")
            target_label = tk.Label(target_frame, text="0.000 rad", font=("Courier", 10), bg="lightblue")
            target_label.pack(anchor="w")
            
            # Current
            current_frame = tk.Frame(display_frame) 
            current_frame.pack(side=tk.LEFT, fill="x", expand=True)
            tk.Label(current_frame, text="Current:", font=("Arial", 9, "bold")).pack(anchor="w")
            current_label = tk.Label(current_frame, text="0.000 rad", font=("Courier", 10), bg="lightgreen")
            current_label.pack(anchor="w")
            
            # Error
            error_frame = tk.Frame(display_frame)
            error_frame.pack(side=tk.LEFT, fill="x", expand=True)
            tk.Label(error_frame, text="Error:", font=("Arial", 9, "bold")).pack(anchor="w")
            error_label = tk.Label(error_frame, text="0.000 rad", font=("Courier", 10), bg="lightyellow")
            error_label.pack(anchor="w")
            
            # Store references
            setattr(self, f'target_label_{i}', target_label)
            setattr(self, f'current_label_{i}', current_label)
            setattr(self, f'error_label_{i}', error_label)
        
        # Performance metrics
        perf_frame = tk.LabelFrame(parent, text="Performance Metrics", font=("Arial", 12, "bold"))
        perf_frame.pack(fill="x", padx=10, pady=10)
        
        self.max_errors = [0.0, 0.0, 0.0, 0.0]
        self.max_error_label = tk.Label(perf_frame, text="Max Errors: All joints 0.000 rad", font=("Courier", 10))
        self.max_error_label.pack(pady=5)
        
        # Reset button
        tk.Button(perf_frame, text="Reset Max Errors", command=self.reset_max_errors, 
                 bg="lightcoral", font=("Arial", 10, "bold")).pack(pady=5)
        
        # Initialize position update timer
        if not hasattr(self, 'position_update_timer'):
            self.position_update_timer = self.create_timer(0.1, self.update_position_display)

    def create_pid_tuning_tab(self, parent):
        """Create PID tuning tab for 4-DOF system"""
        tk.Label(parent, text="Auto-PID Tuning for 4-DOF Humanoid Arm", font=("Arial", 14, "bold")).pack(pady=20)
        
        # Tuning methods frame
        methods_frame = tk.LabelFrame(parent, text="Tuning Methods", font=("Arial", 12, "bold"))
        methods_frame.pack(fill="x", padx=20, pady=10)
        
        # Mass-based tuning
        mass_frame = tk.Frame(methods_frame)
        mass_frame.pack(fill="x", padx=10, pady=10)
        
        mass_button = tk.Button(
            mass_frame,
            text="🎯 Mass-Based Tuning", 
            command=self.trigger_mass_based_tuning,
            bg="lightgreen",
            font=("Arial", 12, "bold"),
            width=20
        )
        mass_button.pack(side=tk.LEFT)
        
        tk.Label(
            mass_frame,
            text="Automatically calculate PID gains based on link masses and inertia",
            font=("Arial", 10)
        ).pack(side=tk.LEFT, padx=10)
        
        # Current gains display
        gains_frame = tk.LabelFrame(parent, text="Current PID Gains", font=("Arial", 12, "bold"))
        gains_frame.pack(fill="x", padx=20, pady=10)
        
        self.gains_display = tk.Text(gains_frame, height=6, width=60, font=("Courier", 9))
        self.gains_display.pack(padx=10, pady=10)
        
        # Update gains display
        self.update_gains_display()
        
        # Mass configuration
        mass_config_frame = tk.LabelFrame(parent, text="Mass Configuration (from URDF)", font=("Arial", 12, "bold"))
        mass_config_frame.pack(fill="x", padx=20, pady=10)
        
        mass_info = """Shoulder Base: 126.1 kg    Shoulder Joint: 6.8 kg
Shoulder Pitch: 6.2 kg     Forearm: 7.4 kg     End Effector: 11.3 kg"""
        
        tk.Label(mass_config_frame, text=mass_info, font=("Courier", 10), fg="blue").pack(pady=10)

    def update_gains_display(self):
        """Update the PID gains display for 4 joints"""
        gains_text = "Current PID Gains (4-DOF Humanoid Arm):\n"
        for joint_name, gains in self.current_pid_gains.items():
            gains_text += f"{joint_name.replace('_', ' ').title()}: Kp = {gains['kp']:.1f}    Kd = {gains['kd']:.1f}\n"
        gains_text += "Status: Live gains from servo controller"
        
        self.gains_display.delete(1.0, tk.END)
        self.gains_display.insert(1.0, gains_text)

    def update_position_display(self):
        """Update position monitor for 4 joints"""
        if not hasattr(self, 'target_label_0'):
            return
            
        joint_vars = [self.shoulder_roll_var, self.shoulder_pitch_var,
                     self.shoulder_yaw_var, self.elbow_pitch_var]
        
        for i in range(4):
            target = joint_vars[i].get()
            current = self.current_positions[i]
            error = target - current
            
            # Update max error
            if abs(error) > abs(self.max_errors[i]):
                self.max_errors[i] = error
            
            # Update displays
            target_label = getattr(self, f'target_label_{i}')
            current_label = getattr(self, f'current_label_{i}')  
            error_label = getattr(self, f'error_label_{i}')
            
            target_label.config(text=f"{target:.3f} rad")
            current_label.config(text=f"{current:.3f} rad")
            error_label.config(text=f"{error:.3f} rad")
            
            # Color coding
            error_color = "red" if abs(error) > 0.1 else "orange" if abs(error) > 0.05 else "darkgreen"
            error_label.config(bg="lightyellow" if abs(error) > 0.05 else "lightgreen", fg=error_color)
        
        # Update max errors display
        max_text = "Max Errors: " + " | ".join([f"J{i+1}: {err:.3f}" for i, err in enumerate(self.max_errors)])
        self.max_error_label.config(text=max_text)

    def reset_max_errors(self):
        """Reset max error tracking for all joints"""
        self.max_errors = [0.0, 0.0, 0.0, 0.0]
        self.get_logger().info("🔄 Reset maximum position errors for all joints")

    def reset_joints(self):
        """Reset all joints to zero position"""
        self.shoulder_roll_var.set(0.0)
        self.shoulder_pitch_var.set(0.0)
        self.shoulder_yaw_var.set(0.0) 
        self.elbow_pitch_var.set(0.0)
        self.get_logger().info("🔄 Reset all joints to zero position")

    def change_control_mode(self):
        """Change control mode and recreate publisher"""
        new_mode = self.control_mode_var.get()
        if new_mode != self.control_mode:
            self.control_mode = new_mode
            
            # Destroy old publisher
            self.destroy_publisher(self.publisher)
            
            # Create new publisher for selected mode
            if self.control_mode == "real_world":
                self.publisher = self.create_publisher(
                    Float64MultiArray, 
                    '/real_world_servo_controller/commands', 
                    10
                )
                topic = '/real_world_servo_controller/commands'
            elif self.control_mode == "realistic":
                self.publisher = self.create_publisher(
                    Float64MultiArray, 
                    '/realistic_actuator_controller/commands', 
                    10
                )
                topic = '/realistic_actuator_controller/commands'
            else:  # direct
                self.publisher = self.create_publisher(
                    Float64MultiArray, 
                    '/forward_position_controller/commands', 
                    10
                )
                topic = '/forward_position_controller/commands'
            
            self.get_logger().info(f"🔄 Changed control mode to {new_mode}, publishing to {topic}")

    def update_gui_displays(self):
        """Update GUI status displays"""
        try:
            # Update effort and velocity bars for all joints
            for i in range(4):
                effort = self.current_efforts[i]
                velocity = self.current_velocities[i]
                
                # Update progress bars
                effort_bar = getattr(self, f'effort_bar_{i}')
                vel_bar = getattr(self, f'vel_bar_{i}')
                effort_label = getattr(self, f'effort_label_{i}')
                vel_label = getattr(self, f'vel_label_{i}')
                
                # Scale to percentage of max
                effort_pct = min(abs(effort) / self.joint_torque_limits[i] * 100, 100)
                vel_pct = min(abs(velocity) / self.joint_velocity_limits[i] * 100, 100)
                
                effort_bar['value'] = effort_pct
                vel_bar['value'] = vel_pct
                effort_label.config(text=f"{effort:.1f} Nm")
                vel_label.config(text=f"{velocity:.2f} rad/s")
            
            # Update main status
            pos_str = " | ".join([f"J{i+1}: {pos:.3f}" for i, pos in enumerate(self.current_positions)])
            self.status_label.config(text=f"Positions: {pos_str}")
            
            # Update gamepad status
            current_time = time.time()
            if self.gamepad_connected and (current_time - self.gamepad_last_seen < 1.0):
                self.gamepad_status_label.config(text="Connected", fg="green")
            else:
                self.gamepad_status_label.config(text="Disconnected", fg="red")
                
        except Exception as e:
            pass  # Ignore display update errors

    def external_commands_callback(self, msg):
        """Update target positions when external commands are received (e.g., from DualSense)"""
        if len(msg.data) >= 4:
            # Update target positions for monitoring
            # Also update GUI sliders to reflect external commands
            self.shoulder_roll_var.set(msg.data[0])
            self.shoulder_pitch_var.set(msg.data[1]) 
            self.shoulder_yaw_var.set(msg.data[2])
            self.elbow_pitch_var.set(msg.data[3])
    
    def control_mode_callback(self, msg):
        """Update control mode display when DualSense mode changes"""
        self.current_control_mode = msg.data
        
        # Update display with mode-specific colors
        if self.current_control_mode == "VELOCITY":
            self.control_mode_label.config(text="VELOCITY", fg="blue")
        elif self.current_control_mode == "POSITION":
            self.control_mode_label.config(text="POSITION", fg="green")
        elif self.current_control_mode == "IK":
            self.control_mode_label.config(text="IK", fg="purple")

    def create_effort_limits_tab(self, parent):
        """Create effort limits adjustment tab"""
        tk.Label(parent, text="Dynamic Effort Limits (Nm)", font=("Arial", 16, "bold")).pack(pady=20)
        
        joint_names = ["Shoulder Roll", "Shoulder Pitch", "Shoulder Yaw", "Elbow Pitch"]
        effort_vars = [self.shoulder_roll_effort_var, self.shoulder_pitch_effort_var,
                      self.shoulder_yaw_effort_var, self.elbow_pitch_effort_var]
        default_limits = [100.0, 80.0, 60.0, 40.0]
        
        for i, (name, var, default) in enumerate(zip(joint_names, effort_vars, default_limits)):
            # Joint effort frame
            joint_frame = tk.LabelFrame(parent, text=f"{name} Effort Limit", font=("Arial", 12, "bold"))
            joint_frame.pack(fill="x", padx=20, pady=10)
            
            # Effort limit slider
            slider_frame = tk.Frame(joint_frame)
            slider_frame.pack(pady=5)
            
            tk.Label(slider_frame, text="0").pack(side=tk.LEFT)
            scale = tk.Scale(
                slider_frame,
                from_=0,
                to=200,  # Up to 200 Nm max
                resolution=1,
                orient=tk.HORIZONTAL,
                length=400,
                variable=var,
                command=lambda val, idx=i: self.update_effort_limit(idx, val)
            )
            scale.pack(side=tk.LEFT, padx=10)
            tk.Label(slider_frame, text="200 Nm").pack(side=tk.LEFT)
            
            # Current value display
            value_label = tk.Label(joint_frame, text=f"Current: {default:.0f} Nm", font=("Arial", 10, "bold"))
            value_label.pack(pady=5)
            
            # Store reference for updates
            setattr(self, f'effort_label_{i}', value_label)
        
        # Apply all button
        apply_frame = tk.Frame(parent)
        apply_frame.pack(pady=20)
        
        tk.Button(
            apply_frame,
            text="📡 Apply All Effort Limits",
            font=("Arial", 12, "bold"),
            bg="lightgreen",
            command=self.apply_all_effort_limits,
            width=25,
            height=2
        ).pack(pady=10)
        
        # Reset to defaults button
        tk.Button(
            apply_frame,
            text="🔄 Reset to Defaults",
            font=("Arial", 12),
            bg="lightblue", 
            command=self.reset_effort_limits,
            width=25
        ).pack(pady=5)

    def update_effort_limit(self, joint_idx, value):
        """Update individual effort limit display"""
        label = getattr(self, f'effort_label_{joint_idx}')
        label.config(text=f"Current: {float(value):.0f} Nm")
        
        # Auto-apply the change
        self.apply_all_effort_limits()
        
    def apply_all_effort_limits(self):
        """Publish updated effort limits"""
        msg = Float64MultiArray()
        msg.data = [
            self.shoulder_roll_effort_var.get(),
            self.shoulder_pitch_effort_var.get(),
            self.shoulder_yaw_effort_var.get(), 
            self.elbow_pitch_effort_var.get()
        ]
        self.effort_limits_pub.publish(msg)
        
        self.get_logger().info(
            f"Updated effort limits: SR={msg.data[0]:.0f}, SP={msg.data[1]:.0f}, "
            f"SY={msg.data[2]:.0f}, EP={msg.data[3]:.0f} Nm"
        )
    
    def reset_effort_limits(self):
        """Reset effort limits to defaults"""
        defaults = [100.0, 80.0, 60.0, 40.0]
        self.shoulder_roll_effort_var.set(defaults[0])
        self.shoulder_pitch_effort_var.set(defaults[1])
        self.shoulder_yaw_effort_var.set(defaults[2])
        self.elbow_pitch_effort_var.set(defaults[3])
        
        # Update displays and apply
        for i, val in enumerate(defaults):
            self.update_effort_limit(i, val)

    def trigger_mass_based_tuning(self):
        """Trigger mass-based PID tuning for 4 joints"""
        self.get_logger().info("🎯 Triggering mass-based PID tuning for 4-DOF arm...")
        from std_msgs.msg import String
        trigger_msg = String()
        trigger_msg.data = "mass_based"
        self.auto_tuning_trigger_pub.publish(trigger_msg)

    def publish_commands(self):
        """Publish joint commands for 4 joints"""
        msg = Float64MultiArray()
        msg.data = [
            self.shoulder_roll_var.get(),
            self.shoulder_pitch_var.get(), 
            self.shoulder_yaw_var.get(),
            self.elbow_pitch_var.get()
        ]
        self.publisher.publish(msg)
        
        # Debug: Log command publishing occasionally
        current_time = time.time()
        if not hasattr(self, '_last_debug_time') or current_time - self._last_debug_time > 2.0:
            self.get_logger().info(
                f"📤 Publishing: SR={msg.data[0]:.3f}, SP={msg.data[1]:.3f}, "
                f"SY={msg.data[2]:.3f}, EP={msg.data[3]:.3f}"
            )
            self._last_debug_time = current_time

    def run(self):
        """Run the GUI"""
        self.root.mainloop()

def main():
    rclpy.init()
    
    gui = HumanoidArmGUI()
    
    try:
        # Run ROS2 in a separate thread
        import threading
        ros_thread = threading.Thread(target=rclpy.spin, args=(gui,))
        ros_thread.daemon = True
        ros_thread.start()
        
        # Run GUI in main thread
        gui.run()
        
    except KeyboardInterrupt:
        pass
    finally:
        gui.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()