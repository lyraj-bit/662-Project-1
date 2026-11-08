#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray


class TrainGoalController(Node):

    def __init__(self):
        super().__init__('train_goal_controller')

        # Goal position
        self.goal_x = 20.0
        self.goal_y = 20.0

        # Controller parameters
        self.max_wheel_speed = 30.0       # rad/s
        self.max_steering_angle = 0.8    # rad

        self.distance_gain = 1.5
        self.steering_gain = 1.0

        self.position_tolerance = 0.15   # meters

        # Robot state
        self.x = None
        self.y = None
        self.yaw = None

        self.goal_reached = False

        # Subscribers
        self.odom_sub = self.create_subscription(
            PoseStamped,
            '/odom',
            self.odom_callback,
            10
        )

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

        # Control loop: 20 Hz
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info('Train goal controller initialized.')

    def odom_callback(self, msg):

        # Extract position
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y

        # Extract orientation quaternion
        q = msg.pose.orientation

        # Convert quaternion to yaw
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def normalize_angle(self, angle):

        return math.atan2(math.sin(angle), math.cos(angle))

    def publish_commands(self, wheel_speed, steering_angle):

        # Drive wheel commands
        velocity_msg = Float64MultiArray()
        velocity_msg.data = [
            wheel_speed,
            wheel_speed
        ]

        self.velocity_pub.publish(velocity_msg)

        # Steering joint commands
        position_msg = Float64MultiArray()
        position_msg.data = [
            steering_angle,
            -steering_angle
        ]

        self.position_pub.publish(position_msg)

    def control_loop(self):

        # Wait until odometry is received
        if self.x is None or self.y is None or self.yaw is None:
            return

        # Calculate position error
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y

        distance = math.sqrt(dx**2 + dy**2)

        # Check whether the goal has been reached
        if distance < self.position_tolerance:

            if not self.goal_reached:
                self.get_logger().info('Goal reached!')

            self.goal_reached = True
            self.publish_commands(0.0, 0.0)
            return

        # Calculate desired heading
        desired_heading = math.atan2(-dx, dy)

        # Calculate heading error
        heading_error = self.normalize_angle(
            desired_heading - self.yaw
        )

        print(dy, dx, heading_error)

        # Proportional steering controller
        steering_angle = self.steering_gain * heading_error

        # Limit steering angle
        steering_angle = max(
            -self.max_steering_angle,
            min(self.max_steering_angle, steering_angle)
        )

        # Proportional velocity controller
        wheel_speed = self.distance_gain * distance

        # Limit wheel speed
        wheel_speed = min(
            self.max_wheel_speed,
            wheel_speed
        )

        # Reduce forward speed when significantly misaligned.
        # Stop driving if the heading error exceeds 90 degrees.
        alignment_factor = max(0.0, math.cos(heading_error))
        wheel_speed *= alignment_factor

        # Publish commands
        self.publish_commands(-wheel_speed, steering_angle)

        self.get_logger().info(
            f'Position: ({self.x:.2f}, {self.y:.2f}) | '
            f'Distance: {distance:.2f} m | '
            f'Heading error: {math.degrees(heading_error):.1f} deg'
        )


def main(args=None):

    rclpy.init(args=args)

    node = TrainGoalController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.publish_commands(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()