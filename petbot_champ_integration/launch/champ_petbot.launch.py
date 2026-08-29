from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    integration_share = FindPackageShare(
        "petbot_champ_integration"
    )

    robot_urdf = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([
                integration_share,
                "urdf",
                "petbot_champ.urdf.xacro"
            ])
        ]),
        value_type=str
    )

    return LaunchDescription([
        Node(
            package="champ_base",
            executable="quadruped_controller_node",
            name="champ_controller",
            output="screen",
            parameters=[
                {
                    "use_sim_time": False,
                    "gazebo": True,
                    "publish_joint_states": False,
                    "publish_joint_control": True,
                    "publish_foot_contacts": False,
                    "joint_controller_topic":
                        "/petbot_champ/joint_trajectory",
                    "urdf": robot_urdf
                },
                PathJoinSubstitution([
                    integration_share,
                    "config",
                    "joints.yaml"
                ]),
                PathJoinSubstitution([
                    integration_share,
                    "config",
                    "links.yaml"
                ]),
                PathJoinSubstitution([
                    integration_share,
                    "config",
                    "gait.yaml"
                ])
            ],
            remappings=[
                ("/cmd_vel/smooth", "/cmd_vel")
            ]
        ),
        Node(
            package="petbot_champ_integration",
            executable="champ_trajectory_bridge",
            output="screen",
            parameters=[{
                "input_topic": "/petbot_champ/joint_trajectory"
            }]
        )
    ])
