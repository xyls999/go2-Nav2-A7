from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node, SetRemap
import os


def generate_launch_description():
    core_dir = get_package_share_directory("go2_core")
    description_dir = get_package_share_directory("go2_description")
    navigation_dir = get_package_share_directory("go2_navigation")
    perception_dir = get_package_share_directory("go2_perception")
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    map_arg = DeclareLaunchArgument(
        "map", default_value="/home/unitree/lhy-new/maps/map_2.yaml"
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            navigation_dir, "config", "nav2_params_lhy_new.yaml"
        ),
    )
    autostart_arg = DeclareLaunchArgument("autostart", default_value="true")
    sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")

    go2_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(core_dir, "launch", "go2_base.launch.py")
        ),
        launch_arguments={"video_enable": "false", "tcp_enable": "false"}.items(),
    )
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_dir, "launch", "go2_pointcloud_process.launch.py")
        )
    )
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "autostart": LaunchConfiguration("autostart"),
            "map_subscribe_transient_local": "true",
            # Do not let a planning failure turn the robot by an unrelated
            # fixed 90 degrees. DWB still rotates to the requested goal yaw.
            "default_bt_xml_filename": os.path.join(
                navigation_dir, "config", "navigate_w_replanning_no_spin.xml"
            ),
        }.items(),
    )
    safe_navigation = GroupAction(
        [
            SetRemap(src="/cmd_vel", dst="/cmd_vel_nav"),
            navigation,
        ]
    )
    cmd_vel_safety_filter = Node(
        package="go2_core",
        executable="cmd_vel_safety_filter.py",
        name="cmd_vel_safety_filter",
        output="screen",
    )
    amcl_pose_recorder = Node(
        package="go2_core",
        executable="amcl_pose_recorder.py",
        name="amcl_pose_recorder",
        output="screen",
        parameters=[{
            "output_file": "/home/unitree/lhy-new/state/last_amcl_pose.json"
        }],
    )
    local_static_map_clearer = Node(
        package="go2_core",
        executable="local_static_map_clearer.py",
        name="local_static_map_clearer",
        output="screen",
    )
    scan_map_guard = ExecuteProcess(
        cmd=[
            "python3", "/home/unitree/lhy-new/scripts/refine_initial_pose.py",
            "--loop", "--interval", "3.0",
        ],
        name="scan_map_guard",
        output="screen",
    )
    # Publish the robot model and fixed sensor/leg frames for RViz.  Nav2 only
    # needs base_link, but RViz needs /robot_description plus the static TFs.
    urdf_path = os.path.join(description_dir, "urdf", "go2_description.urdf")
    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description,
             "use_sim_time": LaunchConfiguration("use_sim_time")}
        ],
    )
    visual_joint_state = ExecuteProcess(
        cmd=[
            "python3", "/home/unitree/lhy-new/scripts/go2_visual_joint_state.py",
        ],
        name="go2_visual_joint_state",
        output="screen",
    )

    return LaunchDescription(
        [
            map_arg,
            params_arg,
            autostart_arg,
            sim_time_arg,
            go2_base,
            perception,
            localization,
            safe_navigation,
            cmd_vel_safety_filter,
            amcl_pose_recorder,
            local_static_map_clearer,
            scan_map_guard,
            robot_state_publisher,
            visual_joint_state,
        ]
    )
