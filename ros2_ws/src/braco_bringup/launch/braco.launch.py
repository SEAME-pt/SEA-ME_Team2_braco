# Copyright 2026 SEA:ME Team 2
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The braco system in one ROS 2 launch, on the real arm or in simulation.

    sim:=false  arm_driver, temperature_monitor, joystick_teleop and camera (the default), and
                ros2_control (robot_state_publisher + ros2_control_node) with the braco_hardware
                plugin, which talks to arm_driver, and arm_controller on it (no
                joint_state_broadcaster: arm_driver publishes /joint_states, #97). ros2_control
                starts once arm_driver is active: it needs /joint_states. This is
                what the `real` container runs (make up), started by arm_routine.sh, which
                also starts the web page. The arm is not zeroed or parked on start/stop.
                arm_driver is not respawned: when it exits the whole launch shuts down, so
                arm_routine.sh ends and the container stops (a driver fault is always seen).
                arm_driver is a lifecycle node, configured and activated here (#95). A failed
                configure, an error back to unconfigured or finalized end its process, so the
                launch shuts down too; deactivate (a STOP) and cleanup do not.
    sim:=true   the simulated arm (PC only), what the `sim` container runs: Gazebo with the
                braco_description model and the ros2_control controllers planned for the
                real arm (braco_simulation's gazebo.launch.py). When Gazebo exits the launch
                shuts down, like with arm_driver. gui:=true opens the Gazebo window.
                moveit:=true adds move_group on it; rviz:=true also opens RViz.

Tuning parameters of the nodes live in config/braco.yaml. The wiring (port, baud, lcd_bus,
device, camera) comes from the launch arguments, which the compose file fills from docker/.env.
Also usable by hand in the dev container: ros2 launch braco_bringup braco.launch.py
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            RegisterEventHandler, Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import ShutdownProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, Command, FindExecutable, LaunchConfiguration,
                                  NotSubstitution, PathJoinSubstitution)
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    port = LaunchConfiguration('port')
    baud = LaunchConfiguration('baud')
    lcd_bus = LaunchConfiguration('lcd_bus')
    device = LaunchConfiguration('device')
    camera = LaunchConfiguration('camera')
    config = PathJoinSubstitution([FindPackageShare('braco_bringup'), 'config', 'braco.yaml'])
    real = UnlessCondition(sim)
    moveit = LaunchConfiguration('moveit')
    # Not an exec_depend: braco_simulation needs Gazebo, which only the PC image has. The
    # package is looked up only when sim:=true, so the Jetson never needs it.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('braco_simulation'), 'launch', 'gazebo.launch.py'])),
        launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
        condition=IfCondition(AndSubstitution(sim, NotSubstitution(moveit))))

    # Not an exec_depend either: MoveIt only exists in the PC image
    moveit_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('braco_moveit_config'), 'launch', 'sim.launch.py'])),
        launch_arguments={'gui': LaunchConfiguration('gui'),
                          'rviz': LaunchConfiguration('rviz')}.items(),
        condition=IfCondition(AndSubstitution(sim, moveit)))

    # The only process that opens the serial port. Not respawned: a fault must be seen.
    arm_driver = LifecycleNode(package='braco_driver', executable='arm_driver', name='arm_driver',
                               namespace='', output='screen', condition=real, autostart=True,
                               parameters=[config, {'port': port,
                                                    'baud': ParameterValue(baud, value_type=int)}])

    # Ends the arm_driver process; its exit handler then shuts the launch down. A Shutdown here
    # too would run twice, and launch_ros fails on the second one.
    def shutdown_on(start_state, goal_state, reason):
        stop = EmitEvent(event=ShutdownProcess(process_matcher=matches_action(arm_driver)))
        return RegisterEventHandler(
            OnStateTransition(target_lifecycle_node=arm_driver, start_state=start_state,
                              goal_state=goal_state, entities=[LogInfo(msg=reason), stop]),
            condition=real)
    # The real arm on the lab bench (braco_workcell, the model MoveIt plans with), with the
    # braco_hardware plugin under ros2_control (ADR-0004). The tables are fixed links: TF only
    model = PathJoinSubstitution(
        [FindPackageShare('braco_workcell'), 'urdf', 'workcell.urdf.xacro'])
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model, ' real_arm:=true']), value_type=str)
    # Controller types and update_rate for ros2_control_node; arm_controller's joints for the
    # spawner
    controllers = PathJoinSubstitution(
        [FindPackageShare('braco_description'), 'config', 'controllers.yaml'])
    # Loaded after controllers.yaml: ros2_control's command limiter off (#157) and the velocity
    # command on the real arm
    controllers_real = PathJoinSubstitution(
        [FindPackageShare('braco_description'), 'config', 'controllers_real.yaml'])
    ros2_control_node = Node(package='controller_manager', executable='ros2_control_node',
                             output='screen', parameters=[controllers, controllers_real])
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['arm_controller', '--param-file', controllers,
                              '--param-file', controllers_real])
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true: simulated arm, false: real arm'),
        DeclareLaunchArgument('port', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('baud', default_value='1000000'),
        DeclareLaunchArgument('lcd_bus', default_value='/dev/i2c-0'),
        DeclareLaunchArgument('device', default_value='/dev/input/js0'),
        DeclareLaunchArgument('camera', default_value='/dev/video0',
                              description='video device of the eye-in-hand camera'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='sim:=true only: true opens the Gazebo window'),
        DeclareLaunchArgument('moveit', default_value='false',
                              description='sim:=true only: true adds move_group'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='moveit:=true only: true opens RViz'),
        arm_driver,
        # Without the driver nothing else is useful: end the launch instead of idling
        RegisterEventHandler(
            OnProcessExit(target_action=arm_driver,
                          on_exit=[Shutdown(reason='arm_driver exited')]),
            condition=real),
        # Alive but unusable is a fault too (not cleanup: cleaningup -> unconfigured)
        shutdown_on('configuring', 'unconfigured', 'arm_driver could not configure'),
        shutdown_on('errorprocessing', 'unconfigured', 'arm_driver failed a transition'),
        shutdown_on(None, 'finalized', 'arm_driver finalized'),
        Node(package='braco_driver', executable='temperature_monitor',
             name='temperature_monitor', output='screen', respawn=True, condition=real,
             parameters=[config, {'lcd_bus': lcd_bus}]),
        # The URDF on /robot_description, for ros2_control_node
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='screen', condition=real,
             parameters=[{'robot_description': robot_description}]),
        # Only once arm_driver is active, so /joint_states is already there: BracoSystem waits 2 s
        # for it and nothing retries after that. Started together, the Jetson lost that race
        # (2026-12-16: the wait ended 0.14 s after arm_driver was active) and arm_controller stayed
        # off until a restart. Once: a deactivate and activate by hand must not start them again.
        RegisterEventHandler(
            OnStateTransition(target_lifecycle_node=arm_driver, start_state='activating',
                              goal_state='active', handle_once=True,
                              entities=[ros2_control_node, spawner]),
            condition=real),
        Node(package='braco_teleop', executable='joystick_teleop', name='joystick_teleop',
             output='screen', respawn=True, condition=real,
             parameters=[config, {'device': device}]),
        # Never needed by the arm: without a camera it waits for one
        Node(package='braco_camera', executable='camera', name='camera',
             output='screen', respawn=True, condition=real,
             parameters=[config, {'device': camera}]),
        gazebo,
        moveit_sim,
    ])
