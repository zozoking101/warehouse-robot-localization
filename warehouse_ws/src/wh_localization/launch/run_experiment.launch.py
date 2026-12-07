
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as PV


def generate_launch_description():

    defaults = [
        ('run_name', 'baseline'),
        ('seed', '0'),
        ('gyro_bias', '0.02'),
        ('use_landmarks', 'true'),
        ('use_gyro', 'true'),
        ('patrol', 'true'),
        ('robot_frame', 'waffle'),
        ('laps', '3'),
        ('stamped', 'true')
    ]

    args = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in defaults
    ]

    sim = {'use_sim_time': True}

    # Bridge obstacle velocity commands and the Waffle ground-truth pose.
    bridge = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',

            '/obs1/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/obs2/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',

            '/model/waffle/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
        ],
        output='screen'
    )

    seed = PV(LC('seed'), value_type=int)

    output_path = PV(
        [
            'results/',
            LC('run_name'),
            '_s',
            LC('seed'),
            '.csv'
        ],
        value_type=str
    )

    nodes = [

        Node(
            package='wh_localization',
            executable='obstacle_patrol',
            parameters=[sim],
            condition=IfCondition(LC('patrol'))
        ),

        Node(
            package='wh_localization',
            executable='corrupt_odom',
            parameters=[
                sim,
                {'seed': seed}
            ]
        ),

        Node(
            package='wh_localization',
            executable='corrupt_imu',
            parameters=[
                sim,
                {
                    'seed': seed,
                    'gyro_bias_z': PV(
                        LC('gyro_bias'),
                        value_type=float
                    )
                }
            ]
        ),

        Node(
            package='wh_localization',
            executable='ekf_node',
            parameters=[
                sim,
                {
                    'use_landmarks': PV(
                        LC('use_landmarks'),
                        value_type=bool
                    ),
                    'use_gyro': PV(
                        LC('use_gyro'),
                        value_type=bool
                    )
                }
            ]
        ),

        Node(
            package='wh_localization',
            executable='evaluator',
            parameters=[
                sim,
                {
                    'robot_frame': LC('robot_frame'),
                    'out': output_path
                }
            ]
        ),

        Node(
            package='wh_localization',
            executable='waypoint_driver',
            parameters=[
                sim,
                {
                    'robot_frame': LC('robot_frame'),
                    'laps': PV(LC('laps'), value_type=int),
                    'stamped': PV(LC('stamped'), value_type=bool)
                }
            ]
        )
    ]

    return LaunchDescription(args + [bridge] + nodes)
