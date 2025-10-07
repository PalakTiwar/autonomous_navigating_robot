import launch
from launch.actions import (
    ExecuteProcess,
    DeclareLaunchArgument,
    RegisterEventHandler,
    SetEnvironmentVariable,
    LogInfo, # Added for logging the EKF start
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    NotSubstitution,
    AndSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_ros
import os
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    pkg_share = launch_ros.substitutions.FindPackageShare(
        package="sam_bot_nav2_gz"
    ).find("sam_bot_nav2_gz")
    default_model_path = os.path.join(
        pkg_share, "src/description/sam_bot_description.urdf"
    )
    default_rviz_config_path = os.path.join(pkg_share, "rviz/urdf_config.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_localization = LaunchConfiguration("use_localization")
    use_rviz = LaunchConfiguration("use_rviz")
    log_level = LaunchConfiguration("log_level")
    gz_verbosity = LaunchConfiguration("gz_verbosity")
    run_headless = LaunchConfiguration("run_headless")
    world_file_name = LaunchConfiguration("world_file")
    gz_models_path = ":".join([pkg_share, os.path.join(pkg_share, "models")])
    world_path = PathJoinSubstitution([pkg_share, "world", world_file_name])

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": Command(["xacro ", LaunchConfiguration("model")])}
        ],
    )

    rviz_node = Node(
        condition=IfCondition(AndSubstitution(NotSubstitution(run_headless), use_rviz)),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rvizconfig")],
    )

    # Localize using odometry and IMU data.
    # NOTE: This node is DEFINED here but LAUNCHED later via an event handler
    # to ensure the diff_drive_base_controller is active first.
    robot_localization_node = Node(
        condition=launch.conditions.IfCondition(use_localization),
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(pkg_share, "config/ekf.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    # Gazebo/Ignition execution setup (remains unchanged)
    gz_env = {'GZ_SIM_SYSTEM_PLUGIN_PATH':
              ':'.join([os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', default=''),
                        os.environ.get('LD_LIBRARY_PATH', default='')]),
              'IGN_GAZEBO_SYSTEM_PLUGIN_PATH':
                        ':'.join([os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', default=''),
                                  os.environ.get('LD_LIBRARY_PATH', default='')])}
    gazebo = [
        ExecuteProcess(
            condition=launch.conditions.IfCondition(run_headless),
            cmd=['ruby', FindExecutable(name="ign"), 'gazebo',  '-r', '-v', gz_verbosity, '-s', '--headless-rendering', world_path],
            output='screen',
            additional_env=gz_env, # type: ignore
            shell=False,
        ),
        ExecuteProcess(
            condition=launch.conditions.UnlessCondition(run_headless),
            cmd=['ruby', FindExecutable(name="ign"), 'gazebo',  '-r', '-v', gz_verbosity, world_path],
            output='screen',
            additional_env=gz_env, # type: ignore
            shell=False,
        )
    ]

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-name", "sam_bot",
            "-topic", "robot_description",
            "-z", "1.0",
            "-x", "-2.0",
            "--ros-args", "--log-level", log_level,
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan",
            "/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
            "/sky_cam@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/robot_cam@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        ],
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    load_joint_state_controller = ExecuteProcess(
        name="activate_joint_state_broadcaster",
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active", "joint_state_broadcaster",
        ],
        shell=False,
        output="screen",
    )

    load_joint_trajectory_controller = ExecuteProcess(
        name="activate_diff_drive_base_controller",
        cmd=[
            "ros2", "control", "load_controller",
            "--set-state", "active", "diff_drive_base_controller",
        ],
        shell=False,
        output="screen",
    )

    relay_odom = Node(
        name="relay_odom",
        package="topic_tools",
        executable="relay",
        parameters=[
            {
                "input_topic": "/diff_drive_base_controller/odom",
                "output_topic": "/odom",
            }
        ],
        output="screen",
    )

    relay_cmd_vel = Node(
        name="relay_cmd_vel",
        package="topic_tools",
        executable="relay",
        parameters=[
            {
                "input_topic": "/cmd_vel",
                "output_topic": "/diff_drive_base_controller/cmd_vel_unstamped",
            }
        ],
        output="screen",
    )
    
    # ----------------------------------------------------------------------
    # EVENT HANDLERS FOR SEQUENTIAL STARTUP (THE FIX)
    # ----------------------------------------------------------------------

    # 1. Spawn entity finishes -> Load joint state controller
    handler_1 = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_controller],
        )
    )

    # 2. Joint state controller finishes -> Load diff drive controller
    handler_2 = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_state_controller,
            on_exit=[load_joint_trajectory_controller],
        )
    )
    
    # 3. Diff drive controller finishes -> START EKF NODE
    # This ensures the /odom topic is active before the EKF starts requesting TF transforms.
    handler_3 = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_joint_trajectory_controller,
            on_exit=[
                LogInfo(msg='Controller loaded. Starting EKF for odom->base_footprint TF.'),
                robot_localization_node # <-- LAUNCH EKF HERE
            ],
        )
    )
    
    # ----------------------------------------------------------------------

    return launch.LaunchDescription(
        [
            SetEnvironmentVariable(
                name="IGN_GAZEBO_RESOURCE_PATH",
                value=gz_models_path,
            ),
            # Arguments
            DeclareLaunchArgument(name="model", default_value=default_model_path, description="Absolute path to robot urdf file"),
            DeclareLaunchArgument(name="use_rviz", default_value="True", description="Start RViz"),
            DeclareLaunchArgument(name="run_headless", default_value="False", description="Start GZ in hedless mode and don't start RViz (overrides use_rviz)"),
            DeclareLaunchArgument(name="world_file", default_value="empty.sdf"),
            DeclareLaunchArgument(name="rvizconfig", default_value=default_rviz_config_path, description="Absolute path to rviz config file"),
            DeclareLaunchArgument(name="use_sim_time", default_value="True", description="Flag to enable use_sim_time"),
            DeclareLaunchArgument(name="use_localization", default_value="True", description="Use EKF to estimagte odom->base_link transform from IMU + wheel odometry"),
            DeclareLaunchArgument("gz_verbosity", default_value="3", description="Verbosity level for Ignition Gazebo (0~4)."),
            DeclareLaunchArgument("gz_args", default_value="", description="Extra args for Gazebo (ie. '-s' for running headless)"),
            DeclareLaunchArgument(name="log_level", default_value="warn", description="The level of logging that is applied to all ROS 2 nodes launched by this script."),
            
            # Independent Nodes (Start Immediately)
            bridge, # Includes the fix: use_sim_time
            robot_state_publisher_node,
            spawn_entity,
            rviz_node,
            relay_odom,
            relay_cmd_vel,
            
            # Event Handlers (Define the startup sequence)
            handler_1,
            handler_2,
            handler_3, # New handler that starts EKF
            
            # Gazebo Process
        ] + gazebo
    )
