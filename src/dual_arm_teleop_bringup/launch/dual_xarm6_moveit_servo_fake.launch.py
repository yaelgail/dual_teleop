#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2021, UFACTORY, Inc.
# All rights reserved.
#
# Author: Vinman <vinman.wen@ufactory.cc> <vinman.cub@gmail.com>
# Adapted for dual-arm teleoperation with MoveIt Servo (fake hardware)

"""
dual_xarm6_moveit_servo_fake.launch.py

Starts both xarm6 arms in fake (visualisation) mode with MoveIt Servo enabled,
so the teleop node can move both arms in real time via TwistStamped messages.

What this file launches:
  1. Fake ros2_control hardware for both arms (no real robot needed)
  2. joint_state_broadcaster + L/R trajectory controllers
  3. robot_state_publisher (publishes URDF transforms)
  4. Static TFs:  L_link_base -> world (at 0 0 0)
                  R_link_base -> world (at 0 1 0)
  5. move_group  (MoveIt planning server – needed for IK inside Servo)
  6. Two MoveIt Servo nodes (standalone executables, not composable):
       namespace /L_xarm, name servo_server
         -> subscribes to /L_xarm/servo_server/delta_twist_cmds  (left arm)
       namespace /R_xarm, name servo_server
         -> subscribes to /R_xarm/servo_server/delta_twist_cmds  (right arm)
  7. RViz for visualisation

Usage:
  ros2 launch xarm_moveit_servo dual_xarm6_moveit_servo_fake.launch.py
  ros2 launch xarm_moveit_servo dual_xarm6_moveit_servo_fake.launch.py add_gripper:=true
"""

import os
import yaml
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from uf_ros_lib.moveit_configs_builder import DualMoveItConfigsBuilder
from uf_ros_lib.uf_robot_utils import load_yaml, generate_dual_ros2_control_params_temp_file


def launch_setup(context, *args, **kwargs):
    # -------------------------------------------------------------------------
    # Parameters – you can override these on the command line, e.g.:
    #   ros2 launch ... add_gripper:=true
    # -------------------------------------------------------------------------
    add_gripper = LaunchConfiguration('add_gripper', default=False)
    add_gripper_val = add_gripper.perform(context) in ('True', 'true')

    # Fixed values for dual xarm6 (change here if using a different robot)
    prefix_1 = 'L_'   # left arm prefix used in URDF link names
    prefix_2 = 'R_'   # right arm prefix
    robot_type = 'xarm'
    ros2_control_plugin = 'uf_robot_hardware/UFRobotFakeSystemHardware'
    controllers_name = 'fake_controllers'

    # -------------------------------------------------------------------------
    # Step 1: Generate the ros2_control YAML that configures both controllers
    # -------------------------------------------------------------------------
    ros2_control_params = generate_dual_ros2_control_params_temp_file(
        os.path.join(
            get_package_share_directory('xarm_controller'),
            'config', 'xarm6_controllers.yaml',
        ),
        os.path.join(
            get_package_share_directory('xarm_controller'),
            'config', 'xarm6_controllers.yaml',
        ),
        prefix_1=prefix_1,
        prefix_2=prefix_2,
        add_gripper_1=add_gripper_val,
        add_gripper_2=add_gripper_val,
        add_bio_gripper_1=False,
        add_bio_gripper_2=False,
        ros_namespace='',
        robot_type_1=robot_type,
        robot_type_2=robot_type,
    )

    # -------------------------------------------------------------------------
    # Step 2: Build the dual-arm MoveIt configuration
    # This contains URDF, SRDF, kinematics, joint limits, planning pipelines.
    # -------------------------------------------------------------------------
    moveit_config = DualMoveItConfigsBuilder(
        context=context,
        controllers_name=controllers_name,
        dof_1='6',
        dof_2='6',
        robot_type_1=robot_type,
        robot_type_2=robot_type,
        prefix_1=prefix_1,
        prefix_2=prefix_2,
        hw_ns='xarm',
        limited=True,
        effort_control=False,
        velocity_control=False,
        ros2_control_plugin=ros2_control_plugin,
        ros2_control_params=ros2_control_params,
        add_gripper_1=add_gripper_val,
        add_gripper_2=add_gripper_val,
    ).to_moveit_configs()

    # Flatten config into a plain dict usable as node parameters.
    # Includes robot_description (URDF), SRDF, kinematics, joint limits, etc.
    robot_description_parameters = {}
    robot_description_parameters.update(moveit_config.robot_description)
    robot_description_parameters.update(moveit_config.robot_description_semantic)
    robot_description_parameters.update(moveit_config.robot_description_kinematics)
    robot_description_parameters.update(moveit_config.joint_limits)
    robot_description_parameters.update(moveit_config.planning_pipelines)

    # -------------------------------------------------------------------------
    # Step 3: Build MoveIt Servo config for each arm.
    #
    # Each servo node needs:
    #   move_group_name       – which planning group it controls  (e.g. L_xarm6)
    #   planning_frame        – base frame for commands           (e.g. L_link_base)
    #   ee_frame_name         – end-effector link                 (e.g. L_link_eef)
    #   command_out_topic     – where to send joint trajectories
    #   joint_topic           – where to read current joint state
    #
    # We run each servo as a standalone Node (not composable) so the namespace
    # is applied reliably:
    #   Node(namespace='/L_xarm', name='servo_server')
    #   -> ~/delta_twist_cmds  resolves to /L_xarm/servo_server/delta_twist_cmds
    #   which is exactly what teleop_node.py publishes to.
    # -------------------------------------------------------------------------
    def make_servo_yaml(prefix):
        """Return a servo config dict customised for one arm."""
        s = load_yaml('xarm_moveit_servo', 'config/xarm_moveit_servo_config.yaml')
        s['move_group_name'] = '{}xarm6'.format(prefix)            # e.g. L_xarm6
        s['planning_frame'] = '{}link_base'.format(prefix)          # e.g. L_link_base
        s['robot_link_command_frame'] = '{}link_base'.format(prefix)
        s['ee_frame_name'] = '{}link_eef'.format(prefix)            # e.g. L_link_eef
        # Absolute topic: the trajectory controller that drives this arm's joints
        s['command_out_topic'] = '/{}xarm6_traj_controller/joint_trajectory'.format(prefix)
        # Absolute topic: not affected by node namespace
        s['joint_topic'] = '/joint_states'
        return {'moveit_servo': s}

    servo_params_L = make_servo_yaml(prefix_1)
    servo_params_R = make_servo_yaml(prefix_2)

    # -------------------------------------------------------------------------
    # Step 4: Two standalone MoveIt Servo nodes (one per arm).
    #
    # Using servo_node_main (regular executable) instead of a composable node
    # because composable node containers in Humble do not reliably apply the
    # container's namespace to the loaded nodes.
    #
    # With namespace='/L_xarm' and name='servo_server':
    #   ~/delta_twist_cmds  ->  /L_xarm/servo_server/delta_twist_cmds  ✓
    # -------------------------------------------------------------------------
    left_servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_server',
        namespace='/L_xarm',
        output='screen',
        parameters=[servo_params_L, robot_description_parameters],
    )

    right_servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_server',
        namespace='/R_xarm',
        output='screen',
        parameters=[servo_params_R, robot_description_parameters],
    )

    # -------------------------------------------------------------------------
    # Step 5: Infrastructure nodes
    # -------------------------------------------------------------------------

    # Fake hardware + controller manager (runs both arms)
    ros2_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('xarm_controller'),
                'launch', '_dual_ros2_control.launch.py',
            ])
        ),
        launch_arguments={
            'robot_description': yaml.dump(moveit_config.robot_description),
            'ros2_control_params': ros2_control_params,
        }.items(),
    )

    # joint_state_broadcaster publishes /joint_states from the fake hardware
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )

    # Arm trajectory controllers – receive JointTrajectory from servo
    L_traj_controller = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['L_xarm6_traj_controller', '--controller-manager', '/controller_manager'],
    )
    R_traj_controller = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['R_xarm6_traj_controller', '--controller-manager', '/controller_manager'],
    )

    # Optional gripper controllers (only added when add_gripper:=true)
    extra_controllers = []
    if add_gripper_val:
        extra_controllers.append(Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['L_xarm_gripper_traj_controller', '--controller-manager', '/controller_manager'],
        ))
        extra_controllers.append(Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['R_xarm_gripper_traj_controller', '--controller-manager', '/controller_manager'],
        ))

    # Publishes TF transforms (link poses) from joint_states + URDF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[moveit_config.robot_description],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    # Static TF: each arm's base frame position relative to world.
    # Left arm is at the world origin; right arm is 1 m to the side.
    static_tf_L = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='L_static_transform_publisher',
        output='screen',
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'world', 'L_link_base'],
    )
    static_tf_R = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='R_static_transform_publisher',
        output='screen',
        arguments=['0.0', '1.0', '0.0', '0.0', '0.0', '0.0', 'world', 'R_link_base'],
    )

    # MoveIt move_group server (provides IK and collision checking used by Servo)
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict()],
    )

    # RViz for visualisation
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare('xarm_moveit_config'),
        'rviz', 'dual_moveit.rviz',
    ])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[robot_description_parameters],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    # -------------------------------------------------------------------------
    # Step 6: Startup ordering
    #
    # The servo nodes must start AFTER the trajectory controllers are ready,
    # otherwise they will log warnings about missing controllers.
    # The spawner node exits when the controller is successfully started,
    # so we use OnProcessExit to trigger each servo node at the right time.
    # -------------------------------------------------------------------------
    return [
        # Start left servo once L_xarm6_traj_controller spawner exits
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=L_traj_controller,
                on_exit=[left_servo_node],
            )
        ),
        # Start right servo once R_xarm6_traj_controller spawner exits
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=R_traj_controller,
                on_exit=[right_servo_node],
            )
        ),
        ros2_control_launch,
        robot_state_publisher,
        static_tf_L,
        static_tf_R,
        joint_state_broadcaster,
        L_traj_controller,
        R_traj_controller,
        move_group_node,
        rviz_node,
    ] + extra_controllers


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
