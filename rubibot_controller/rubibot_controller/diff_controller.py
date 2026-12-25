#!/usr/bin/env python3

import math

import numpy as np
import rclpy
from rclpy.constants import S_TO_NS
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler

# Must match the joint names in the Rubibot URDF
LEFT_JOINT = "wheel_left_joint"
RIGHT_JOINT = "wheel_right_joint"
CMD_TIMEOUT = 1.0  # seconds
CONTROL_PERIOD = 0.02  # seconds (50 Hz)
MAX_LINEAR = 0.5       # m/s
MAX_ANGULAR = 2.0      # rad/s
LINEAR_ACCEL = 0.5     # m/s^2, speeding up
LINEAR_DECEL = 0.8     # m/s^2, slowing down
ANGULAR_ACCEL = 2.0    # rad/s^2, both ways


def clamp(value, limit):
    return max(-limit, min(limit, value))


def ramp(current, target, accel, decel):
    # Move current toward target by at most one step
    speeding_up = current * target >= 0.0 and abs(target) > abs(current)
    step = (accel if speeding_up else decel) * CONTROL_PERIOD
    return current + clamp(target - current, step)


class DiffController(Node):

    def __init__(self):
        super().__init__("diff_controller")

        self.declare_parameter("wheel_radius", 0.033)
        self.declare_parameter("wheel_separation", 0.1619)
        self.wheel_radius_ = self.get_parameter("wheel_radius").value
        self.wheel_separation_ = self.get_parameter("wheel_separation").value

        self.get_logger().info("Using wheel radius %.4f" % self.wheel_radius_)
        self.get_logger().info("Using wheel separation %.4f" % self.wheel_separation_)

        self.left_wheel_prev_pos_ = 0.0
        self.right_wheel_prev_pos_ = 0.0
        self.prev_time_ = None      # None until the first joint_states message
        self.last_cmd_time_ = None  # None while stopped
        self.x_ = 0.0
        self.y_ = 0.0
        self.theta_ = 0.0

        self.speed_conversion_ = np.array([
            [self.wheel_radius_ / 2, self.wheel_radius_ / 2],
            [self.wheel_radius_ / self.wheel_separation_,
             -self.wheel_radius_ / self.wheel_separation_]])
        self.get_logger().info("The conversion matrix is %s" % self.speed_conversion_)

        # Fill the messages with invariant parameters
        self.odom_msg_ = Odometry()
        self.odom_msg_.header.frame_id = "odom"
        self.odom_msg_.child_frame_id = "base_footprint"
        self.odom_msg_.pose.pose.orientation.w = 1.0

        self.br_ = TransformBroadcaster(self)
        self.transform_stamped_ = TransformStamped()
        self.transform_stamped_.header.frame_id = "odom"
        self.transform_stamped_.child_frame_id = "base_footprint"

        self.wheel_cmd_pub_ = self.create_publisher(
            Float64MultiArray, "simple_velocity_controller/commands", 10)
        self.odom_pub_ = self.create_publisher(
            Odometry, "rubibot_controller/odom", 10)
        self.vel_sub_ = self.create_subscription(
            TwistStamped, "diff_drive_controller/cmd_vel", self.velCallback, 10)
        self.joint_sub_ = self.create_subscription(
            JointState, "joint_states", self.jointCallback, 10)
        self.target_v_ = 0.0
        self.target_w_ = 0.0
        self.current_v_ = 0.0
        self.current_w_ = 0.0
        self.control_timer_ = self.create_timer(CONTROL_PERIOD, self.controlCallback)

    def velCallback(self, msg):
        # Only store the target; controlCallback moves toward it
        self.target_v_ = clamp(msg.twist.linear.x, MAX_LINEAR)
        self.target_w_ = clamp(msg.twist.angular.z, MAX_ANGULAR)
        self.last_cmd_time_ = self.get_clock().now()

    def controlCallback(self):
        # If commands stop arriving, ramp down to a stop
        if self.last_cmd_time_ is not None:
            elapsed = (self.get_clock().now() - self.last_cmd_time_).nanoseconds / S_TO_NS
            if elapsed > CMD_TIMEOUT:
                self.target_v_ = 0.0
                self.target_w_ = 0.0
                self.last_cmd_time_ = None

        self.current_v_ = ramp(
            self.current_v_, self.target_v_, LINEAR_ACCEL, LINEAR_DECEL)
        self.current_w_ = ramp(
            self.current_w_, self.target_w_, ANGULAR_ACCEL, ANGULAR_ACCEL)

        # Given v and w, calculate the velocities of the wheels
        robot_speed = np.array([[self.current_v_],
                                [self.current_w_]])
        wheel_speed = np.matmul(np.linalg.inv(self.speed_conversion_), robot_speed)

        # wheel_speed is [right, left]; the controller expects [left, right]
        wheel_speed_msg = Float64MultiArray()
        wheel_speed_msg.data = [float(wheel_speed[1, 0]), float(wheel_speed[0, 0])]
        self.wheel_cmd_pub_.publish(wheel_speed_msg)

    def jointCallback(self, msg):
        # Given the wheel positions, calculate the robot velocity and pose
        if LEFT_JOINT not in msg.name or RIGHT_JOINT not in msg.name:
            self.get_logger().warn(
                "Wheel joints not found, got: %s" % list(msg.name),
                throttle_duration_sec=5.0)
            return

        left_pos = msg.position[msg.name.index(LEFT_JOINT)]
        right_pos = msg.position[msg.name.index(RIGHT_JOINT)]
        stamp = Time.from_msg(msg.header.stamp)

        # The first message only sets the starting point
        if self.prev_time_ is None:
            self.left_wheel_prev_pos_ = left_pos
            self.right_wheel_prev_pos_ = right_pos
            self.prev_time_ = stamp
            return

        dt = (stamp - self.prev_time_).nanoseconds / S_TO_NS
        if dt <= 0.0:
            return

        dp_left = left_pos - self.left_wheel_prev_pos_
        dp_right = right_pos - self.right_wheel_prev_pos_
        self.left_wheel_prev_pos_ = left_pos
        self.right_wheel_prev_pos_ = right_pos
        self.prev_time_ = stamp

        # Position increment, then velocity
        d_s = self.wheel_radius_ * (dp_right + dp_left) / 2
        d_theta = self.wheel_radius_ * (dp_right - dp_left) / self.wheel_separation_
        linear = d_s / dt
        angular = d_theta / dt

        self.theta_ += d_theta
        self.x_ += d_s * math.cos(self.theta_)
        self.y_ += d_s * math.sin(self.theta_)

        q = quaternion_from_euler(0, 0, self.theta_)
        now = self.get_clock().now().to_msg()

        # Odometry
        self.odom_msg_.header.stamp = now
        self.odom_msg_.pose.pose.position.x = self.x_
        self.odom_msg_.pose.pose.position.y = self.y_
        self.odom_msg_.pose.pose.orientation.x = q[0]
        self.odom_msg_.pose.pose.orientation.y = q[1]
        self.odom_msg_.pose.pose.orientation.z = q[2]
        self.odom_msg_.pose.pose.orientation.w = q[3]
        self.odom_msg_.twist.twist.linear.x = linear
        self.odom_msg_.twist.twist.angular.z = angular
        self.odom_pub_.publish(self.odom_msg_)

        # TF
        self.transform_stamped_.header.stamp = now
        self.transform_stamped_.transform.translation.x = self.x_
        self.transform_stamped_.transform.translation.y = self.y_
        self.transform_stamped_.transform.rotation.x = q[0]
        self.transform_stamped_.transform.rotation.y = q[1]
        self.transform_stamped_.transform.rotation.z = q[2]
        self.transform_stamped_.transform.rotation.w = q[3]
        self.br_.sendTransform(self.transform_stamped_)


def main():
    rclpy.init()

    diff_controller = DiffController()
    try:
        rclpy.spin(diff_controller)
    except KeyboardInterrupt:
        pass
    finally:
        diff_controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()