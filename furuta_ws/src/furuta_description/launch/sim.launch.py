import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, ExecuteProcess
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg = get_package_share_directory("furuta_description")
    xacro = os.path.join(pkg, "urdf", "furuta.urdf.xacro")
    desc = Command([FindExecutable(name="xacro"), " ", xacro])
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items())
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": desc, "use_sim_time": True}])
    spawn = Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "furuta", "-z", "0.0", "-y", "0.0",
                 "-R", "0", "-P", "0", "-Y", "0"], output="screen")
    clock = Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    jsb = Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"])
    eff = Node(package="controller_manager", executable="spawner", arguments=["effort_controller"])
    ctl = Node(package="furuta_description", executable="furuta_controller.py", output="screen", parameters=[{"use_sim_time": True}])
    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value="-r -s empty.sdf", description="-r run, -s headless server"),
        gz, rsp, clock, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[eff, ctl])),
    ])
