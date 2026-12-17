from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    defaults = {
        'auto_login': True,
        'light_topic': False,
        'tcp_period_ms': 50,
    }
    params = {key: ParameterValue(LaunchConfiguration(key), value_type=type(value))
              for key, value in defaults.items()}
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=str(value))
          for key, value in defaults.items()],
        # Declare the 'ip' argument
        DeclareLaunchArgument('ip', default_value='10.5.5.100', description='IP address'),

        # Print the IP to the log for debugging
        LogInfo(
            msg=["The IP address is: ", LaunchConfiguration('ip')]  # Correct substitution usage
        ),

        # Launch the 'jaka_driver' node with the provided 'ip' parameter
        Node(
            package='jaka_driver',
            executable='jaka_driver',  # the executable to run
            name='jaka_driver',
            output='screen',
            parameters=[{'ip': LaunchConfiguration('ip'), **params}],  # pass the 'ip' parameter
        ),
    ])
