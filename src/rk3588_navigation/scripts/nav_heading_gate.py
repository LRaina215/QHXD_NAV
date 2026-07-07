#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rcl_interfaces.msg import SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class NavHeadingGate(Node):
    def __init__(self) -> None:
        super().__init__("nav_heading_gate")

        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.input_cmd_vel_topic = self.declare_parameter(
            "input_cmd_vel_topic", "/cmd_vel_nav_raw").value
        self.output_cmd_vel_topic = self.declare_parameter(
            "output_cmd_vel_topic", "/cmd_vel_nav").value
        self.path_topic = self.declare_parameter("path_topic", "/local_plan").value

        self.lookahead_distance = float(self.declare_parameter("lookahead_distance", 0.55).value)
        self.path_timeout = float(self.declare_parameter("path_timeout", 0.50).value)
        self.align_enter_angle = float(self.declare_parameter("align_enter_angle", 0.35).value)
        self.align_exit_angle = float(self.declare_parameter("align_exit_angle", 0.12).value)
        self.track_deadband = float(self.declare_parameter("track_deadband", 0.05).value)
        self.angular_kp = float(self.declare_parameter("angular_kp", 1.20).value)
        self.track_angular_kp = float(self.declare_parameter("track_angular_kp", 0.65).value)
        self.min_angular_z = float(self.declare_parameter("min_angular_z", 0.08).value)
        self.max_angular_z = float(self.declare_parameter("max_angular_z", 0.45).value)
        self.angular_sign = float(self.declare_parameter("angular_sign", 1.0).value)
        self.min_command_speed = float(self.declare_parameter("min_command_speed", 0.02).value)
        self.debug_log_period = float(self.declare_parameter("debug_log_period", 1.0).value)

        self.latest_path: Optional[Path] = None
        self.latest_path_time = self.get_clock().now()
        self.aligning = False
        self.last_debug_time = self.get_clock().now()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_sub = self.create_subscription(Path, self.path_topic, self.path_callback, 10)
        self.cmd_sub = self.create_subscription(
            Twist, self.input_cmd_vel_topic, self.cmd_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, self.output_cmd_vel_topic, 10)
        self.add_on_set_parameters_callback(self.parameter_callback)

        self.get_logger().info(
            "nav_heading_gate: %s + %s -> %s, heading frame=%s"
            % (
                self.input_cmd_vel_topic,
                self.path_topic,
                self.output_cmd_vel_topic,
                self.base_frame,
            ))

    def parameter_callback(self, params) -> SetParametersResult:
        float_params = {
            "lookahead_distance",
            "path_timeout",
            "align_enter_angle",
            "align_exit_angle",
            "track_deadband",
            "angular_kp",
            "track_angular_kp",
            "min_angular_z",
            "max_angular_z",
            "angular_sign",
            "min_command_speed",
            "debug_log_period",
        }
        string_params = {"base_frame"}
        for param in params:
            if param.name in float_params:
                setattr(self, param.name, float(param.value))
            elif param.name in string_params:
                setattr(self, param.name, str(param.value))
        return SetParametersResult(successful=True)

    def path_callback(self, msg: Path) -> None:
        self.latest_path = msg
        self.latest_path_time = self.get_clock().now()

    def rotate_point(self, x: float, y: float, z: float, quat) -> tuple[float, float, float]:
        qx = quat.x
        qy = quat.y
        qz = quat.z
        qw = quat.w

        tx = 2.0 * (qy * z - qz * y)
        ty = 2.0 * (qz * x - qx * z)
        tz = 2.0 * (qx * y - qy * x)

        rx = x + qw * tx + (qy * tz - qz * ty)
        ry = y + qw * ty + (qz * tx - qx * tz)
        rz = z + qw * tz + (qx * ty - qy * tx)
        return rx, ry, rz

    def transform_point_to_base(self, point, source_frame: str, stamp: TimeMsg):
        if not source_frame or source_frame == self.base_frame:
            return point.x, point.y, point.z

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                source_frame,
                Time.from_msg(stamp) if stamp.sec or stamp.nanosec else Time(),
                timeout=Duration(seconds=0.02),
            )
        except TransformException:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.base_frame,
                    source_frame,
                    Time(),
                    timeout=Duration(seconds=0.02),
                )
            except TransformException as exc:
                self.get_logger().debug(
                    "heading_gate cannot transform %s -> %s: %s"
                    % (source_frame, self.base_frame, exc))
                return None

        rotated = self.rotate_point(point.x, point.y, point.z, transform.transform.rotation)
        return (
            rotated[0] + transform.transform.translation.x,
            rotated[1] + transform.transform.translation.y,
            rotated[2] + transform.transform.translation.z,
        )

    def get_path_heading_error(self) -> Optional[float]:
        if self.latest_path is None or not self.latest_path.poses:
            return None

        age = (self.get_clock().now() - self.latest_path_time).nanoseconds * 1e-9
        if age > self.path_timeout:
            return None

        target = None
        fallback = None
        for pose_stamped in self.latest_path.poses:
            point = pose_stamped.pose.position
            source_frame = pose_stamped.header.frame_id or self.latest_path.header.frame_id
            source_stamp = pose_stamped.header.stamp or self.latest_path.header.stamp
            transformed = self.transform_point_to_base(point, source_frame, source_stamp)
            if transformed is None:
                return None
            fallback = transformed
            if math.hypot(transformed[0], transformed[1]) >= self.lookahead_distance:
                target = transformed
                break

        if target is None:
            target = fallback

        if target is None or math.hypot(target[0], target[1]) < 1e-4:
            return None

        return math.atan2(target[1], target[0])

    def angular_command(self, heading_error: float, kp: float) -> float:
        cmd = self.angular_sign * kp * heading_error
        cmd = clamp(cmd, -self.max_angular_z, self.max_angular_z)
        if abs(cmd) < self.min_angular_z:
            cmd = math.copysign(self.min_angular_z, cmd)
        return cmd

    def maybe_log(self, heading_error: Optional[float], in_cmd: Twist, out_cmd: Twist) -> None:
        now = self.get_clock().now()
        if (now - self.last_debug_time).nanoseconds * 1e-9 < self.debug_log_period:
            return
        self.last_debug_time = now
        if heading_error is None:
            self.get_logger().info("heading_gate pass-through: no fresh local path")
            return
        self.get_logger().info(
            "heading_gate err=%.3f aligning=%s in=(%.3f, %.3f, %.3f) out=(%.3f, %.3f, %.3f)"
            % (
                heading_error,
                self.aligning,
                in_cmd.linear.x,
                in_cmd.linear.y,
                in_cmd.angular.z,
                out_cmd.linear.x,
                out_cmd.linear.y,
                out_cmd.angular.z,
            ))

    def cmd_callback(self, msg: Twist) -> None:
        out = Twist()
        heading_error = self.get_path_heading_error()
        linear_speed = math.hypot(msg.linear.x, msg.linear.y)

        if heading_error is None or linear_speed < self.min_command_speed:
            out = msg
            self.cmd_pub.publish(out)
            self.maybe_log(heading_error, msg, out)
            return

        abs_error = abs(heading_error)
        if self.aligning:
            if abs_error < self.align_exit_angle:
                self.aligning = False
        elif abs_error > self.align_enter_angle:
            self.aligning = True

        if self.aligning:
            out.angular.z = self.angular_command(heading_error, self.angular_kp)
        else:
            out = msg
            if abs_error > self.track_deadband:
                out.angular.z = self.angular_command(heading_error, self.track_angular_kp)
            else:
                out.angular.z = 0.0

        self.cmd_pub.publish(out)
        self.maybe_log(heading_error, msg, out)


def main() -> None:
    rclpy.init()
    node = NavHeadingGate()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
