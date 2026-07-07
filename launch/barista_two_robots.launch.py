import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('barista_robot_description')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg, 'xacro', 'barista_robot_model.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'empty.sdf')
    rviz_file = os.path.join(pkg, 'rviz', 'barista_two_robots.rviz')

    # ── Helper: everything needed for ONE robot ──────────────────────────────
    def spawn_robot(name, color, x, y, yaw):
        """Return a GroupAction that brings up one namespaced robot."""

        robot_desc = ParameterValue(
            Command([
                'xacro ', xacro_file,
                ' include_laser:=true',
                f' robot_name:={name}',
                f' robot_color:={color}',
            ]),
            value_type=str,
        )

        return GroupAction([
            PushRosNamespace(name),

            # Publish URDF to /{name}/robot_description with prefixed frames
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'robot_description': robot_desc,
                    'frame_prefix': f'{name}/',
                }],
            ),

            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),

            # Spawn into Gazebo (reads URDF from /{name}/robot_description)
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-name', name,
                    '-topic', f'/{name}/robot_description',
                    '-x', str(x),
                    '-y', str(y),
                    '-z', '0.15',
                    '-Y', str(yaw),
                ],
            ),

            # Per-robot bridge: cmd_vel (ROS→GZ), odom + scan (GZ→ROS)
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                output='screen',
                arguments=[
                    f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    f'/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                ],
                parameters=[{'use_sim_time': True}],
            ),
        ])

    # ── Gazebo (one instance) ────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [world_file, ' -r -v 1']}.items(),
    )

    # ── Shared bridge: clock + TF ────────────────────────────────────────────
    shared_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='shared_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        parameters=[{'use_sim_time': True}],
    )

    # ── Connect both TF trees to a common "world" frame for RViz ─────────
    # Offsets match spawn positions so robots appear in the correct spots.
    world_to_rick = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_rick_odom',
        arguments=['0', '-0.5', '0', '0', '0', '0', 'world', 'rick/odom'],
        parameters=[{'use_sim_time': True}],
    )
    world_to_morty = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_morty_odom',
        arguments=['0', '0.5', '0', '0', '0', '0', 'world', 'morty/odom'],
        parameters=[{'use_sim_time': True}],
    )

    # ── RViz (one instance) ──────────────────────────────────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
    )

    # ── Assemble ─────────────────────────────────────────────────────────────
    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, '..')),
        gazebo,
        shared_bridge,
        world_to_rick,
        world_to_morty,
        spawn_robot('rick',  'red',  x=0.0, y=-0.5, yaw=0.0),
        spawn_robot('morty', 'blue', x=0.0, y=0.5,  yaw=0.0),
        rviz,
    ])