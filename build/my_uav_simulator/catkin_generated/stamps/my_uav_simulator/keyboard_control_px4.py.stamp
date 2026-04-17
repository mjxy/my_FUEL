#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
PX4 Keyboard Control Node
This node provides keyboard control for PX4-based UAV simulation.
It automatically switches to OFFBOARD mode and arms the drone.

Keyboard Controls:
- W/S: Increase/Decrease altitude
- A/D: Rotate left/right (yaw)
- I/K: Move forward/backward
- J/L: Move left/right
- Z: Takeoff
- X: Land/Descend
- C: Return to initial cruise point
- V: Hover (stop all movement)
- Q: Emergency stop and exit node

Author: Generated for UAV Simulator
"""

import rospy
import sys
import select
import termios
import tty
import threading
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest
from std_msgs.msg import Header


class KeyboardControlPX4:
    def __init__(self):
        rospy.init_node('keyboard_control_px4', anonymous=True)
        
        # Parameters
        self.cruise_height = rospy.get_param('~cruise_height', 2.0)
        self.cruise_speed = rospy.get_param('~cruise_speed', 0.5)
        self.yaw_rate = rospy.get_param('~yaw_rate', 0.5)
        self.altitude_rate = rospy.get_param('~altitude_rate', 0.3)
        
        # State variables
        self.current_state = State()
        self.current_pose = PoseStamped()
        self.initial_position = None
        self.target_pose = PoseStamped()
        self.target_velocity = TwistStamped()
        self.is_armed = False
        self.is_offboard = False
        self.should_exit = False
        
        # Control mode: 'position' or 'velocity'
        self.control_mode = 'velocity'
        
        # Publishers
        self.local_pos_pub = rospy.Publisher('/mavros/setpoint_position/local', 
                                             PoseStamped, queue_size=10)
        self.velocity_pub = rospy.Publisher('/mavros/setpoint_velocity/cmd_vel',
                                           TwistStamped, queue_size=10)
        
        # Subscribers
        self.state_sub = rospy.Subscriber('/mavros/state', State, self.state_callback)
        self.pose_sub = rospy.Subscriber('/mavros/local_position/pose', 
                                        PoseStamped, self.pose_callback)
        
        # Service clients
        rospy.wait_for_service('/mavros/cmd/arming')
        rospy.wait_for_service('/mavros/set_mode')
        self.arming_client = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
        self.set_mode_client = rospy.ServiceProxy('/mavros/set_mode', SetMode)
        
        # Terminal settings for keyboard input
        self.settings = termios.tcgetattr(sys.stdin)
        
        rospy.loginfo("Keyboard Control PX4 Node Initialized")
        rospy.loginfo("Waiting for FCU connection...")
        
    def state_callback(self, msg):
        """Callback for MAVROS state"""
        self.current_state = msg
        self.is_armed = msg.armed
        self.is_offboard = (msg.mode == "OFFBOARD")
        
    def pose_callback(self, msg):
        """Callback for current pose"""
        self.current_pose = msg
        if self.initial_position is None:
            self.initial_position = PoseStamped()
            self.initial_position.pose.position.x = msg.pose.position.x
            self.initial_position.pose.position.y = msg.pose.position.y
            self.initial_position.pose.position.z = self.cruise_height
            self.initial_position.pose.orientation = msg.pose.orientation
            rospy.loginfo(f"Initial position set: x={msg.pose.position.x:.2f}, "
                         f"y={msg.pose.position.y:.2f}, z={self.cruise_height:.2f}")
    
    def get_key(self, timeout=0.1):
        """Get keyboard input with timeout"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    def set_offboard_mode(self):
        """Switch to OFFBOARD mode"""
        if not self.is_offboard:
            offb_set_mode = SetModeRequest()
            offb_set_mode.custom_mode = 'OFFBOARD'
            
            if self.set_mode_client.call(offb_set_mode).mode_sent:
                rospy.loginfo("OFFBOARD mode enabled")
                return True
            else:
                rospy.logwarn("Failed to set OFFBOARD mode")
                return False
        return True
    
    def arm_vehicle(self):
        """Arm the vehicle"""
        if not self.is_armed:
            arm_cmd = CommandBoolRequest()
            arm_cmd.value = True
            
            if self.arming_client.call(arm_cmd).success:
                rospy.loginfo("Vehicle armed")
                return True
            else:
                rospy.logwarn("Failed to arm vehicle")
                return False
        return True
    
    def disarm_vehicle(self):
        """Disarm the vehicle"""
        if self.is_armed:
            arm_cmd = CommandBoolRequest()
            arm_cmd.value = False
            
            if self.arming_client.call(arm_cmd).success:
                rospy.loginfo("Vehicle disarmed")
                return True
            else:
                rospy.logwarn("Failed to disarm vehicle")
                return False
        return True
    
    def send_initial_setpoints(self):
        """Send initial setpoints before switching to OFFBOARD mode"""
        rospy.loginfo("Sending initial setpoints...")
        rate = rospy.Rate(20)
        
        # Initialize target pose
        self.target_pose.header = Header()
        self.target_pose.header.frame_id = "map"
        self.target_pose.pose.position.x = self.current_pose.pose.position.x
        self.target_pose.pose.position.y = self.current_pose.pose.position.y
        self.target_pose.pose.position.z = self.cruise_height
        self.target_pose.pose.orientation = self.current_pose.pose.orientation
        
        # Send setpoints for 2 seconds
        for i in range(40):
            if rospy.is_shutdown():
                return False
            self.target_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(self.target_pose)
            rate.sleep()
        
        return True
    
    def takeoff(self):
        """Takeoff to cruise height"""
        rospy.loginfo(f"Taking off to {self.cruise_height}m...")
        self.control_mode = 'position'
        self.target_pose.pose.position.z = self.cruise_height
    
    def land(self):
        """Land the vehicle"""
        rospy.loginfo("Landing...")
        land_mode = SetModeRequest()
        land_mode.custom_mode = 'AUTO.LAND'
        self.set_mode_client.call(land_mode)
    
    def hover(self):
        """Hover at current position"""
        rospy.loginfo("Hovering...")
        self.control_mode = 'velocity'
        self.target_velocity.twist.linear.x = 0.0
        self.target_velocity.twist.linear.y = 0.0
        self.target_velocity.twist.linear.z = 0.0
        self.target_velocity.twist.angular.z = 0.0
    
    def return_to_initial(self):
        """Return to initial cruise point"""
        if self.initial_position is not None:
            rospy.loginfo("Returning to initial position...")
            self.control_mode = 'position'
            self.target_pose.pose.position.x = self.initial_position.pose.position.x
            self.target_pose.pose.position.y = self.initial_position.pose.position.y
            self.target_pose.pose.position.z = self.initial_position.pose.position.z
            self.target_pose.pose.orientation = self.initial_position.pose.orientation
    
    def process_keyboard_input(self, key):
        """Process keyboard input and update control commands"""
        if key == 'q' or key == 'Q':
            rospy.loginfo("Emergency stop! Exiting...")
            self.should_exit = True
            return False
        
        elif key == 'z' or key == 'Z':
            self.takeoff()
        
        elif key == 'x' or key == 'X':
            self.land()
        
        elif key == 'c' or key == 'C':
            self.return_to_initial()
        
        elif key == 'v' or key == 'V':
            self.hover()
        
        # Velocity control
        elif key == 'w' or key == 'W':
            # Increase altitude
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.z = self.altitude_rate
            rospy.loginfo("Ascending")
        
        elif key == 's' or key == 'S':
            # Decrease altitude
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.z = -self.altitude_rate
            rospy.loginfo("Descending")
        
        elif key == 'i' or key == 'I':
            # Move forward
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.x = self.cruise_speed
            rospy.loginfo("Moving forward")
        
        elif key == 'k' or key == 'K':
            # Move backward
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.x = -self.cruise_speed
            rospy.loginfo("Moving backward")
        
        elif key == 'j' or key == 'J':
            # Move left
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.y = self.cruise_speed
            rospy.loginfo("Moving left")
        
        elif key == 'l' or key == 'L':
            # Move right
            self.control_mode = 'velocity'
            self.target_velocity.twist.linear.y = -self.cruise_speed
            rospy.loginfo("Moving right")
        
        elif key == 'a' or key == 'A':
            # Rotate left (yaw)
            self.control_mode = 'velocity'
            self.target_velocity.twist.angular.z = self.yaw_rate
            rospy.loginfo("Rotating left")
        
        elif key == 'd' or key == 'D':
            # Rotate right (yaw)
            self.control_mode = 'velocity'
            self.target_velocity.twist.angular.z = -self.yaw_rate
            rospy.loginfo("Rotating right")
        
        elif key == ' ':
            # Space bar - stop all movement
            self.hover()
        
        return True
    
    def publish_control_commands(self):
        """Publish control commands based on current mode"""
        if self.control_mode == 'position':
            self.target_pose.header.stamp = rospy.Time.now()
            self.local_pos_pub.publish(self.target_pose)
        elif self.control_mode == 'velocity':
            self.target_velocity.header.stamp = rospy.Time.now()
            self.velocity_pub.publish(self.target_velocity)
    
    def print_instructions(self):
        """Print keyboard control instructions"""
        print("\n" + "="*60)
        print("PX4 KEYBOARD CONTROL")
        print("="*60)
        print("Flight Controls:")
        print("  Z - Takeoff")
        print("  X - Land/Descend")
        print("  V - Hover (stop all movement)")
        print("  C - Return to initial cruise point")
        print("\nMovement Controls:")
        print("  W/S - Increase/Decrease altitude")
        print("  A/D - Rotate left/right (yaw)")
        print("  I/K - Move forward/backward")
        print("  J/L - Move left/right")
        print("  SPACE - Stop all movement")
        print("\nEmergency:")
        print("  Q - Emergency stop and exit")
        print("="*60)
        print(f"Cruise Height: {self.cruise_height}m")
        print(f"Cruise Speed: {self.cruise_speed}m/s")
        print(f"Yaw Rate: {self.yaw_rate}rad/s")
        print("="*60 + "\n")
    
    def run(self):
        """Main control loop"""
        # Wait for FCU connection
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and not self.current_state.connected:
            rate.sleep()
        
        if rospy.is_shutdown():
            return
        
        rospy.loginfo("FCU connected")
        
        # Send initial setpoints
        if not self.send_initial_setpoints():
            return

        # Wait for external arming (e.g. via QGroundControl)
        rospy.loginfo("Waiting for vehicle to be armed externally (e.g. QGC)...")
        wait_armed_start = rospy.Time.now()
        wait_armed_timeout = rospy.Duration(30.0)
        while (not rospy.is_shutdown() and
               not self.is_armed and
               (rospy.Time.now() - wait_armed_start) < wait_armed_timeout):
            rate.sleep()

        if not self.is_armed:
            rospy.logerr("Vehicle is not armed. Please arm in QGroundControl or via MAVLink, then restart this node.")
            return

        rospy.loginfo("Vehicle is armed. Sending a few more setpoints before OFFBOARD...")
        # Send a short burst of setpoints after arming to satisfy PX4 OFFBOARD requirements
        for _ in range(20):
            if rospy.is_shutdown():
                return
            self.publish_control_commands()
            rate.sleep()

        # Switch to OFFBOARD mode (ensure state actually becomes OFFBOARD)
        rospy.loginfo("Switching to OFFBOARD mode...")
        offboard_attempts = 0
        max_offboard_attempts = 20
        while (not rospy.is_shutdown() and
               not self.is_offboard and
               offboard_attempts < max_offboard_attempts):
            self.set_offboard_mode()
            offboard_attempts += 1
            rate.sleep()

        if not self.is_offboard:
            rospy.logerr("Failed to switch to OFFBOARD mode, current mode: %s",
                         self.current_state.mode)
            return
        
        rospy.loginfo("Vehicle in OFFBOARD mode and ready for keyboard control")
        self.print_instructions()
        
        # Initialize velocity command
        self.target_velocity.header = Header()
        self.target_velocity.header.frame_id = "base_link"
        
        # Main control loop
        try:
            while not rospy.is_shutdown() and not self.should_exit:
                # Get keyboard input (non-blocking)
                key = self.get_key(timeout=0.05)
                
                if key:
                    if not self.process_keyboard_input(key):
                        break
                else:
                    # No key pressed, decay velocity to zero for smooth control
                    if self.control_mode == 'velocity':
                        self.target_velocity.twist.linear.x *= 0.9
                        self.target_velocity.twist.linear.y *= 0.9
                        self.target_velocity.twist.linear.z *= 0.9
                        self.target_velocity.twist.angular.z *= 0.9
                
                # Publish control commands
                self.publish_control_commands()
                
                rate.sleep()
        
        except Exception as e:
            rospy.logerr(f"Error in control loop: {e}")
        
        finally:
            # Cleanup
            rospy.loginfo("Shutting down keyboard control...")
            self.hover()
            for i in range(10):
                self.publish_control_commands()
                rate.sleep()
            
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            rospy.loginfo("Keyboard control node terminated")


def main():
    try:
        controller = KeyboardControlPX4()
        controller.run()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        rospy.loginfo("Keyboard interrupt received, shutting down...")
    finally:
        # Restore terminal settings
        if 'controller' in locals():
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, controller.settings)


if __name__ == '__main__':
    main()
