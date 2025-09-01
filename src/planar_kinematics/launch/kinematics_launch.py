from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Declare parameters for θ1, θ2, θ3
    theta1_arg = DeclareLaunchArgument('theta1', default_value='0.0')
    theta2_arg = DeclareLaunchArgument('theta2', default_value='0.0')
    theta3_arg = DeclareLaunchArgument('theta3', default_value='0.0')

    forward_node = Node(
        package='planar_kinematics',
        executable='forward_kinematics_node',
        name='forward_kinematics',
        parameters=[{
            'theta1': LaunchConfiguration('theta1'),
            'theta2': LaunchConfiguration('theta2'),
            'theta3': LaunchConfiguration('theta3'),
        }]
    )

    inverse_node = Node(
        package='planar_kinematics',
        executable='inverse_kinematics_node',
        name='inverse_kinematics'
    )

    return LaunchDescription([
        theta1_arg,
        theta2_arg,
        theta3_arg,
        forward_node,
        inverse_node
    ])
