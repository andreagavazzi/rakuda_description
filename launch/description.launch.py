from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = FindPackageShare('rakuda_description')

    # Args
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='If true, starts rviz with a pre-configured display.')
    demo_arg = DeclareLaunchArgument(
        'demo', default_value='false',
        description='If true, starts joint_state_publisher_gui for manual joint control.')
    mock_arg = DeclareLaunchArgument(
        'use_mock_hardware', default_value='false',
        description='If true, ros2_control uses mock_components/GenericSystem '
                    'instead of the Dynamixel hardware.')

    use_rviz = LaunchConfiguration('rviz')
    demo = LaunchConfiguration('demo')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    # Robot description (xacro -> urdf). Single source for the whole stack:
    # on Jazzy ros2_control_node reads it from the /robot_description topic.
    xacro_file = PathJoinSubstitution([description_share, 'urdf', 'rakuda.urdf.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_mock_hardware:=', use_mock_hardware]),
        value_type=str)

    rviz_config_file = PathJoinSubstitution([description_share, 'rviz', 'display.rviz'])

    # Nodes
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='log'
    )

    # Only in demo mode: publish /joint_states via GUI sliders
    joint_state_publisher_gui_node = Node(
        condition=IfCondition(demo),
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='log'
    )

    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='log'
    )

    return LaunchDescription([
        rviz_arg,
        demo_arg,
        mock_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ])
