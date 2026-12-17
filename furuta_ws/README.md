# Furuta pendulum: ROS 2 Jazzy + Gazebo Harmonic (design v4)

Tested headless on ROS 2 Jazzy (RoboStack, conda) with Gazebo Harmonic (gz sim 8): robot spawns, joint_state_broadcaster and
effort_controller activate, the controller node swings the pendulum up (caught at 4.48 s Gazebo time) and holds it to 64 s.

    sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
    cd furuta_ws && colcon build && source install/setup.bash
    ros2 launch furuta_description sim.launch.py                          # headless
    ros2 launch furuta_description sim.launch.py gz_args:="-r empty.sdf"  # with GUI

furuta_controller.py writes furuta_gz_log.csv (t, theta, phi, tau, balancing) in the launch directory.
Notes: the sim has no sensor noise or encoder quantisation, and the start is exactly at rest hanging (the first nudge is numerical).
RoboStack solved mismatched abseil versions (ros_gz_bridge vs gz_ros2_control); on apt this does not arise.
The plain URDF (furuta_urdf/furuta.urdf) loads in MuJoCo/other tools.
