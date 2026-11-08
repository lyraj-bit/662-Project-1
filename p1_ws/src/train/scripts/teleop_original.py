#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from pynput import keyboard
import threading
import time


class TrainTeleop(Node):

    def __init__(self):
        super().__init__('train_teleop')

        # Publishers
        self.velocity_pub = self.create_publisher(
            Float64MultiArray,
            '/velocity_controller/commands',
            10
        )

        self.position_pub = self.create_publisher(
            Float64MultiArray,
            '/position_controller/commands',
            10
        )

        # Movement parameters
        self.max_speed = 5.0          # Maximum wheel velocity (rad/s), set negative because for some reason the direction is reversed in simulation
        self.acceleration = 3.0       # Wheel acceleration (rad/s^2)
        self.steering_angle = 0.3     # Maximum steering angle (rad)
        self.steering_rate = 1.0      # Steering speed (rad/s)

        # Current velocities
        self.right_velocity = 0.0
        self.left_velocity = 0.0

        # Current steering angles
        self.right_steering = 0.0
        self.left_steering = 0.0

        # Keyboard state
        self.pressed_keys = set()
        self.key_lock = threading.Lock()

        self.quit_requested = False

        # Timing
        self.last_time = time.monotonic()

        # Update commands at 20 Hz
        self.timer = self.create_timer(0.05, self.update)

    def on_press(self, key):

        if key == keyboard.Key.space:
            with self.key_lock:
                self.pressed_keys.add('space')
            return

        try:
            key = key.char.lower()
        except AttributeError:
            return

        with self.key_lock:
            self.pressed_keys.add(key)

            if key == 'q':
                self.quit_requested = True

    def on_release(self, key):

        if key == keyboard.Key.space:
            with self.key_lock:
                self.pressed_keys.discard('space')
            return

        try:
            key = key.char.lower()
        except AttributeError:
            return

        with self.key_lock:
            self.pressed_keys.discard(key)

    # approach target steering angle over time
    def approach(self, current, target, max_change):

        if current < target:
            return min(current + max_change, target)

        elif current > target:
            return max(current - max_change, target)

        return current


    def publish_commands(self):

        velocity_msg = Float64MultiArray()

        velocity_msg.data = [
            self.right_velocity,
            self.left_velocity
        ]

        self.velocity_pub.publish(velocity_msg)

        position_msg = Float64MultiArray()

        position_msg.data = [
            self.right_steering,
            self.left_steering
        ]

        self.position_pub.publish(position_msg)

    def stop_robot(self):

        self.right_velocity = 0.0
        self.left_velocity = 0.0

        self.publish_commands()

    def update(self):
    
            # Calculate elapsed time
            current_time = time.monotonic()
            dt = min(current_time - self.last_time, 0.1)
            self.last_time = current_time
    
            # Get keyboard state safely
            with self.key_lock:
                keys = set(self.pressed_keys)
    
            # Determine target wheel velocity
            target_velocity = 0.0
    
            if 'space' in keys:
                target_velocity = 0.0
    
            elif 'w' in keys and 's' not in keys:
                target_velocity = self.max_speed
    
            elif 's' in keys and 'w' not in keys:
                target_velocity = -self.max_speed
    
            # Determine target steering angle
            target_steering = 0.0
    
            if 'a' in keys and 'd' not in keys:
                target_steering = self.steering_angle
    
            elif 'd' in keys and 'a' not in keys:
                target_steering = -self.steering_angle
    
            # Gradually change wheel velocities
            max_velocity_change = self.acceleration * dt
    
            self.right_velocity = self.approach(
                self.right_velocity,
                target_velocity,
                max_velocity_change
            )
    
            self.left_velocity = self.approach(
                self.left_velocity,
                target_velocity,
                max_velocity_change
            )
    
            # Gradually change steering angles
            max_steering_change = self.steering_rate * dt
    
            self.right_steering = self.approach(
                self.right_steering,
                target_steering,
                max_steering_change
            )
    
            self.left_steering = self.approach(
                self.left_steering,
                -target_steering,
                max_steering_change
            )
    
            # Publish commands
            self.publish_commands()

def main(args=None):

    rclpy.init(args=args)

    node = TrainTeleop()

    # Start keyboard listener
    listener = keyboard.Listener(
        on_press=node.on_press,
        on_release=node.on_release
    )

    listener.start()

    print("\n========== TRAIN TELEOP ==========")
    print("W : Accelerate forward")
    print("S : Accelerate backward")
    print("A : Steer left")
    print("D : Steer right")
    print("Space: Stop/Brake")
    print("Q : Quit")
    print("==================================\n")

    try:

        while rclpy.ok() and not node.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        pass

    finally:

        # Stop the robot
        node.stop_robot()

        # Stop keyboard listener
        listener.stop()
        listener.join()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()