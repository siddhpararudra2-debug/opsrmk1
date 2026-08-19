#!/usr/bin/env python3
"""Bridge CommandDrive / CommandCorner from rover.py to Gazebo ros2_control topics,
and bridge Gazebo /joint_states back to /drive_state and /corner_state for closed-loop odometry.

Hardware CommandDrive uses opposite signs on the right-side motors (mounting).
Gazebo joint axes expect the same rotational sense for forward motion on all
wheels, so right-side velocities are negated again here.
Corner commands use the motor frame from rover.py (z down); Gazebo steering
joints use the opposite sign convention.
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from osr_interfaces.msg import CommandCorner, CommandDrive


class GazeboCommandAdapter(Node):
    # Matches wheel_controller joints order in controller_velocity.yaml
    WHEEL_JOINT_ORDER = (
        'middle_wheel_joint_right',
        'middle_wheel_joint_left',
        'front_wheel_joint_right',
        'front_wheel_joint_left',
        'rear_wheel_joint_right',
        'rear_wheel_joint_left',
    )
    SERVO_JOINT_NAMES = (
        'front_wheel_joint_R',
        'front_wheel_joint_L',
        'rear_wheel_joint_R',
        'rear_wheel_joint_L',
    )

    # Mapping Gazebo joints to ROS OSR hardware names and sign multipliers
    GAZEBO_DRIVE_MAP = {
        'middle_wheel_joint_left': ('drive_left_middle', 1.0),
        'middle_wheel_joint_right': ('drive_right_middle', -1.0),
        'front_wheel_joint_left': ('drive_left_front', 1.0),
        'front_wheel_joint_right': ('drive_right_front', -1.0),
        'rear_wheel_joint_left': ('drive_left_back', 1.0),
        'rear_wheel_joint_right': ('drive_right_back', -1.0),
    }

    GAZEBO_CORNER_MAP = {
        'front_wheel_joint_L': ('corner_left_front', -1.0),
        'front_wheel_joint_R': ('corner_right_front', -1.0),
        'rear_wheel_joint_L': ('corner_left_back', -1.0),
        'rear_wheel_joint_R': ('corner_right_back', -1.0),
    }

    def __init__(self):
        super().__init__('gazebo_command_adapter')
        self.declare_parameter('trajectory_time_from_start', 0.2)

        # Publishers to Gazebo controllers
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, '/wheel_controller/commands', 1)
        self.servo_pub = self.create_publisher(
            JointTrajectory, '/servo_controller/joint_trajectory', 1)

        # Publishers back to rover node for closed-loop odometry
        self.drive_state_pub = self.create_publisher(JointState, '/drive_state', 1)
        self.corner_state_pub = self.create_publisher(JointState, '/corner_state', 1)

        # Subscriptions from rover node
        self.create_subscription(CommandDrive, '/cmd_drive', self.drive_cb, 1)
        self.create_subscription(CommandCorner, '/cmd_corner', self.corner_cb, 1)

        # Subscription from Gazebo joint state broadcaster
        self.create_subscription(JointState, '/joint_states', self.joint_state_cb, 1)

        self.get_logger().info(
            'Bridging /cmd_drive and /cmd_corner to Gazebo and /joint_states to rover odometry')

    def drive_cb(self, msg: CommandDrive):
        # Undo hardware right-side sign convention for Gazebo joint axes
        out = Float64MultiArray()
        out.data = [
            -msg.right_middle_vel,
            msg.left_middle_vel,
            -msg.right_front_vel,
            msg.left_front_vel,
            -msg.right_back_vel,
            msg.left_back_vel,
        ]
        self.wheel_pub.publish(out)

    def corner_cb(self, msg: CommandCorner):
        traj = JointTrajectory()
        traj.joint_names = list(self.SERVO_JOINT_NAMES)
        point = JointTrajectoryPoint()
        # Invert motor-frame (z-down) angles into Gazebo joint frames
        point.positions = [
            -msg.right_front_pos,
            -msg.left_front_pos,
            -msg.right_back_pos,
            -msg.left_back_pos,
        ]
        point.velocities = [0.0, 0.0, 0.0, 0.0]
        dt = self.get_parameter('trajectory_time_from_start').get_parameter_value().double_value
        point.time_from_start.sec = int(dt)
        point.time_from_start.nanosec = int((dt % 1.0) * 1e9)
        traj.points = [point]
        self.servo_pub.publish(traj)

    def joint_state_cb(self, msg: JointState):
        """Bridge Gazebo /joint_states back to /drive_state and /corner_state"""
        name_to_idx = {name: i for i, name in enumerate(msg.name)}

        # Process drive wheel states
        drive_state = JointState()
        drive_state.header = msg.header
        for gz_name, (ros_name, sign) in self.GAZEBO_DRIVE_MAP.items():
            if gz_name in name_to_idx:
                idx = name_to_idx[gz_name]
                drive_state.name.append(ros_name)
                pos = msg.position[idx] * sign if idx < len(msg.position) else 0.0
                vel = msg.velocity[idx] * sign if idx < len(msg.velocity) else 0.0
                drive_state.position.append(pos)
                drive_state.velocity.append(vel)
                drive_state.effort.append(0.0)

        if drive_state.name:
            self.drive_state_pub.publish(drive_state)

        # Process corner servo states
        corner_state = JointState()
        corner_state.header = msg.header
        for gz_name, (ros_name, sign) in self.GAZEBO_CORNER_MAP.items():
            if gz_name in name_to_idx:
                idx = name_to_idx[gz_name]
                corner_state.name.append(ros_name)
                pos = msg.position[idx] * sign if idx < len(msg.position) else 0.0
                vel = msg.velocity[idx] * sign if idx < len(msg.velocity) else 0.0
                corner_state.position.append(pos)
                corner_state.velocity.append(vel)
                corner_state.effort.append(0.0)

        if corner_state.name:
            self.corner_state_pub.publish(corner_state)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboCommandAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
