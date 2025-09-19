#!/usr/bin/env python3
"""
Auto PID Tuner for 4-DOF Humanoid Arm
Automatically calculates PID gains based on system dynamics
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import math
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import os

class AutoPIDTuner(Node):
    def __init__(self):
        super().__init__('auto_pid_tuner')
        
        # Subscribe to tuning trigger
        self.trigger_sub = self.create_subscription(
            String,
            '/auto_pid_tuner/trigger',
            self.tuning_trigger_callback,
            10
        )
        
        # Publisher for PID parameters (for display purposes)
        self.pid_params_pub = self.create_publisher(
            String,
            '/auto_pid_tuner/parameters',
            10
        )
        
        # Joint properties from URDF (masses and inertias)
        self.joint_properties = {
            'shoulder_roll': {
                'mass': 6.832612948630455,  # Component3 mass
                'inertia': 0.01582840809042707,  # iyy
                'effort_limit': 100.0,
                'velocity_limit': 5.0
            },
            'shoulder_pitch': {
                'mass': 6.2330847791416195,  # Component4 mass  
                'inertia': 0.03053573372024377,  # ixx
                'effort_limit': 80.0,
                'velocity_limit': 5.0
            },
            'shoulder_yaw': {
                'mass': 7.377795300611592,  # Component5 mass
                'inertia': 0.029436671237528023,  # iyy
                'effort_limit': 60.0,
                'velocity_limit': 5.0
            },
            'elbow_pitch': {
                'mass': 11.323635673520375,  # Component6 mass
                'inertia': 0.09004425329539334,  # iyy
                'effort_limit': 40.0,
                'velocity_limit': 5.0
            }
        }
        
        self.get_logger().info("Auto-PID Tuner for 4-DOF Humanoid Arm initialized")
        self.get_logger().info("Listening for tuning triggers on /auto_pid_tuner/trigger")
    
    def tuning_trigger_callback(self, msg):
        """Handle PID tuning trigger"""
        method = msg.data.strip()
        
        if method == "mass_based":
            self.perform_mass_based_tuning()
        elif method == "ziegler_nichols":
            self.perform_ziegler_nichols_tuning()
        elif method == "adaptive":
            self.perform_adaptive_tuning()
        else:
            self.get_logger().warn(f"Unknown tuning method: {method}")
    
    def perform_mass_based_tuning(self):
        """Calculate PID gains based on mass and inertia properties"""
        self.get_logger().info("🎯 Performing mass-based PID tuning...")
        
        tuning_results = {}
        
        for joint_name, props in self.joint_properties.items():
            # Mass-based PID calculation
            mass = props['mass']
            inertia = props['inertia'] 
            effort_limit = props['effort_limit']
            velocity_limit = props['velocity_limit']
            
            # Natural frequency based on inertia and effort capability
            # Higher inertia = lower natural frequency = lower gains
            wn = math.sqrt(effort_limit / inertia) * 0.5  # Conservative factor
            
            # PID gains based on desired response characteristics
            # P gain: Position error response
            kp = wn * wn * inertia
            
            # D gain: Velocity damping (critical damping)
            kd = 2.0 * wn * inertia
            
            # I gain: Steady-state error elimination (conservative)
            ki = 0.1 * kp
            
            # Scale gains based on mass (heavier joints need more aggressive control)
            mass_factor = math.sqrt(mass / 5.0)  # Normalize around 5kg
            kp *= mass_factor
            kd *= mass_factor
            ki *= mass_factor
            
            # Limit gains to reasonable values
            kp = min(kp, effort_limit * 10)
            kd = min(kd, effort_limit * 2)
            ki = min(ki, kp * 0.2)
            
            tuning_results[joint_name] = {
                'kp': round(kp, 2),
                'ki': round(ki, 3), 
                'kd': round(kd, 3),
                'natural_freq': round(wn, 2)
            }
            
            self.get_logger().info(
                f"  {joint_name}: P={kp:.2f}, I={ki:.3f}, D={kd:.3f} "
                f"(mass={mass:.1f}kg, inertia={inertia:.3f}, wn={wn:.2f}Hz)"
            )
        
        # Publish results
        self.publish_tuning_results("mass_based", tuning_results)
        self.get_logger().info("✅ Mass-based PID tuning completed!")
    
    def perform_ziegler_nichols_tuning(self):
        """Perform Ziegler-Nichols tuning method"""
        self.get_logger().info("🔧 Performing Ziegler-Nichols PID tuning...")
        
        tuning_results = {}
        
        for joint_name, props in self.joint_properties.items():
            # Estimate ultimate gain and period based on system properties
            inertia = props['inertia']
            effort_limit = props['effort_limit']
            
            # Estimate ultimate gain (Ku) - gain at stability limit
            ku = effort_limit / (inertia * 10)  # Conservative estimate
            
            # Estimate ultimate period (Tu) - oscillation period at Ku
            tu = 2.0 * math.pi / math.sqrt(effort_limit / inertia) * 2.0
            
            # Ziegler-Nichols PID gains
            kp = 0.6 * ku
            ki = 2.0 * kp / tu
            kd = kp * tu / 8.0
            
            tuning_results[joint_name] = {
                'kp': round(kp, 2),
                'ki': round(ki, 3),
                'kd': round(kd, 3),
                'ku': round(ku, 2),
                'tu': round(tu, 3)
            }
            
            self.get_logger().info(
                f"  {joint_name}: P={kp:.2f}, I={ki:.3f}, D={kd:.3f} "
                f"(Ku={ku:.2f}, Tu={tu:.3f})"
            )
        
        self.publish_tuning_results("ziegler_nichols", tuning_results)
        self.get_logger().info("✅ Ziegler-Nichols PID tuning completed!")
    
    def perform_adaptive_tuning(self):
        """Perform adaptive PID tuning based on joint characteristics"""
        self.get_logger().info("🤖 Performing adaptive PID tuning...")
        
        tuning_results = {}
        
        for joint_name, props in self.joint_properties.items():
            mass = props['mass']
            inertia = props['inertia']
            effort_limit = props['effort_limit']
            velocity_limit = props['velocity_limit']
            
            # Adaptive factors based on joint type and characteristics
            if 'shoulder' in joint_name:
                # Shoulder joints: higher inertia, need stability
                aggressiveness = 0.7
                damping_ratio = 0.8  # Slightly underdamped
            else:  # elbow
                # Elbow joint: lighter, can be more responsive
                aggressiveness = 0.9
                damping_ratio = 0.7  # More responsive
            
            # Calculate gains with adaptive factors
            base_freq = math.sqrt(effort_limit / inertia) * aggressiveness
            
            kp = base_freq * base_freq * inertia
            kd = 2.0 * damping_ratio * base_freq * inertia
            ki = base_freq * kp * 0.1  # Conservative integral
            
            # Apply mass-based scaling
            mass_scale = math.pow(mass / 7.0, 0.3)  # Gentle scaling
            kp *= mass_scale
            kd *= mass_scale
            
            # Joint-specific adjustments
            if joint_name == 'shoulder_roll':
                kp *= 1.2  # More aggressive for primary shoulder motion
            elif joint_name == 'elbow_pitch':
                kd *= 1.3  # More damping for end-effector stability
            
            tuning_results[joint_name] = {
                'kp': round(kp, 2),
                'ki': round(ki, 3),
                'kd': round(kd, 3),
                'aggressiveness': aggressiveness,
                'damping_ratio': damping_ratio
            }
            
            self.get_logger().info(
                f"  {joint_name}: P={kp:.2f}, I={ki:.3f}, D={kd:.3f} "
                f"(agg={aggressiveness}, ζ={damping_ratio})"
            )
        
        self.publish_tuning_results("adaptive", tuning_results)
        self.get_logger().info("✅ Adaptive PID tuning completed!")
    
    def publish_tuning_results(self, method, results):
        """Publish tuning results for GUI display"""
        result_msg = String()
        result_text = f"Method: {method}\n"
        
        for joint_name, gains in results.items():
            result_text += f"{joint_name}: P={gains['kp']}, I={gains['ki']}, D={gains['kd']}\n"
        
        result_msg.data = result_text
        self.pid_params_pub.publish(result_msg)

def main():
    rclpy.init()
    
    tuner = AutoPIDTuner()
    
    try:
        rclpy.spin(tuner)
    except KeyboardInterrupt:
        pass
    finally:
        tuner.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()