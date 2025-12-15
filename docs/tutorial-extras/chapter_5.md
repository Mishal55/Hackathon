

## Learning Objectives

By the end of this chapter, you will be able to:
- Understand the purpose and structure of ROS 2 launch files
- Use launch files to start multiple nodes and configure robot systems
- Integrate controllers with URDF models for robot control
- Launch and simulate humanoid robots in Gazebo with proper controller configuration
- Troubleshoot common launch file and controller integration issues

---

## 1. What are ROS 2 Launch Files?

### Why Launch Files Are Needed

In real-world robotics applications, you rarely work with just one node. A typical robot system might require:
- **Sensor drivers** (cameras, LiDAR, IMU)
- **Controller nodes** (joint controllers, motion planners)
- **State publishers** (robot_state_publisher, joint_state_publisher)
- **Simulation environments** (Gazebo, RViz)
- **Navigation stacks** (localization, path planning)

Starting each node manually with `ros2 run` would be time-consuming and error-prone. **Launch files** solve this problem by allowing you to:

1. **Start multiple nodes simultaneously** with a single command
2. **Configure parameters** for each node (topics, frequencies, file paths)
3. **Set up node dependencies** and execution order
4. **Manage namespaces** for multi-robot systems
5. **Include other launch files** for modular system design

### How Launch Files Work

ROS 2 launch files are written in **Python** (preferred), **XML**, or **YAML**. They use the `launch` API to describe the system architecture. When you execute a launch file with:

```bash
ros2 launch my_package my_launch_file.launch.py
```

The ROS 2 launch system:
1. Parses the launch file
2. Resolves all parameters and file paths
3. Starts nodes in the specified order
4. Monitors node health and can restart failed nodes

### Basic Launch File Structure

Here's the anatomy of a simple Python launch file:

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_package',
            executable='my_node',
            name='custom_node_name',
            parameters=[{'param1': value1}],
            output='screen'
        ),
    ])
```

**Key components:**
- `LaunchDescription`: Container for all launch actions
- `Node`: Defines a ROS 2 node to launch
- `generate_launch_description()`: Required function that returns the launch configuration

---

## 2. Controllers in ROS 2

Controllers are the bridge between your high-level commands and the robot's actuators. They take desired positions, velocities, or efforts and compute the appropriate control signals for motors and joints.

### The ros2_control Framework

ROS 2 uses the **ros2_control** framework, which provides:
- **Hardware interfaces** (abstraction layer for different actuators)
- **Controller plugins** (PID controllers, trajectory controllers)
- **Controller manager** (loads, unloads, and switches controllers at runtime)

```mermaid
graph TD
    A[High-Level Command] --> B[Controller Manager]
    B --> C[Joint State Controller]
    B --> D[Position Controller]
    B --> E[Velocity Controller]
    C --> F[Hardware Interface]
    D --> F
    E --> F
    F --> G[Robot Actuators]
    G --> H[Sensors]
    H --> C
```

### Common Controller Types

#### 1. Joint State Controller

**Purpose:** Publishes the current state of all joints (position, velocity, effort) to the `/joint_states` topic.

**Use case:** Essential for visualization in RViz and for state feedback to other controllers.

```yaml
joint_state_broadcaster:
  type: joint_state_broadcaster/JointStateBroadcaster
```

**Configuration:**
- No specific parameters needed
- Automatically publishes all joint states from hardware interface

#### 2. Position Controller

**Purpose:** Controls joints to reach specific position setpoints using PID control.

**Use case:** Arm manipulation, pointing tasks, holding fixed poses.

```yaml
arm_position_controller:
  type: position_controllers/JointGroupPositionController
  joints:
    - shoulder_pan_joint
    - shoulder_lift_joint
    - elbow_joint
    - wrist_joint
```

**Key parameters:**
- `joints`: List of joint names to control
- `command_interfaces`: Typically "position"
- PID gains (if using PID controller variant)

#### 3. Velocity Controller

**Purpose:** Controls joint velocities, useful for continuous motion and trajectory tracking.

**Use case:** Mobile robot wheels, conveyor systems, smooth trajectories.

```yaml
wheel_velocity_controller:
  type: velocity_controllers/JointGroupVelocityController
  joints:
    - left_wheel_joint
    - right_wheel_joint
```

**Key parameters:**
- `joints`: Joint names
- `command_interfaces`: "velocity"
- Max velocity limits

### How Controllers Connect to URDF Joints

Controllers need to know which joints they can command. This connection happens through the **hardware interface** definition in your URDF/XACRO file:

```xml
<ros2_control name="HumanoidRobot" type="system">
  <hardware>
    <plugin>gazebo_ros2_control/GazeboSystem</plugin>
  </hardware>
  
  <joint name="right_shoulder_pitch">
    <command_interface name="position">
      <param name="min">-1.57</param>
      <param name="max">1.57</param>
    </command_interface>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  
  <joint name="right_shoulder_roll">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

**Key elements:**
- `<ros2_control>`: Defines a control system
- `<hardware><plugin>`: Specifies the hardware interface (real robot or Gazebo)
- `<joint>`: Each controlled joint with its interfaces
- `command_interface`: What you can control (position, velocity, effort)
- `state_interface`: What you can read back (position, velocity, effort)

---

## 3. Launch File Examples

### Example 1: Basic Launch File with Robot State Publisher

This launch file loads a URDF and publishes transforms:

```python
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get URDF file path
    pkg_path = get_package_share_directory('my_humanoid')
    urdf_file = os.path.join(pkg_path, 'urdf', 'humanoid.urdf.xacro')
    
    # Process XACRO to URDF
    robot_description = Command(['xacro ', urdf_file])
    
    # Robot State Publisher Node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )
    
    # Joint State Publisher (for manual control)
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen'
    )
    
    # RViz for visualization
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg_path, 'config', 'view.rviz')]
    )
    
    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz
    ])
```

**What this does:**
1. Loads URDF/XACRO file and converts it to URDF
2. Starts `robot_state_publisher` to publish TF transforms
3. Starts `joint_state_publisher_gui` for manual joint control
4. Opens RViz with a custom configuration

**To run:**
```bash
ros2 launch my_humanoid display.launch.py
```

### Example 2: Humanoid URDF + Controllers in Gazebo

This comprehensive launch file starts a humanoid simulation with full controller support:

```python
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    # Declare arguments
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty.world',
        description='Gazebo world file'
    )
    
    # Get package paths
    pkg_humanoid = FindPackageShare('my_humanoid')
    pkg_gazebo_ros = FindPackageShare('gazebo_ros')
    
    # Robot description
    urdf_file = PathJoinSubstitution([pkg_humanoid, 'urdf', 'humanoid.urdf.xacro'])
    robot_description = Command([
        FindExecutable(name='xacro'), ' ',
        urdf_file, ' ',
        'use_gazebo:=true'
    ])
    
    # Controller configuration
    controller_config = PathJoinSubstitution([
        pkg_humanoid, 'config', 'controllers.yaml'
    ])
    
    # Nodes
    
    # 1. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )
    
    # 2. Gazebo Server
    gazebo_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_gazebo_ros, 'launch', 'gzserver.launch.py'])
        ]),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'true'
        }.items()
    )
    
    # 3. Gazebo Client (GUI)
    gazebo_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_gazebo_ros, 'launch', 'gzclient.launch.py'])
        ])
    )
    
    # 4. Spawn Robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_humanoid',
        output='screen',
        arguments=[
            '-entity', 'humanoid_robot',
            '-topic', 'robot_description',
            '-x', '0', '-y', '0', '-z', '0.5'
        ]
    )
    
    # 5. Controller Manager
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            controller_config
        ],
        output='screen'
    )
    
    # 6. Joint State Broadcaster (spawned after controller manager)
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )
    
    # 7. Arm Position Controller
    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_position_controller'],
        output='screen'
    )
    
    # 8. Leg Position Controller
    leg_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['leg_position_controller'],
        output='screen'
    )
    
    # 9. Head Controller
    head_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['head_position_controller'],
        output='screen'
    )
    
    # Event handlers for sequential startup
    # Spawn controllers after controller manager is ready
    spawn_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner]
        )
    )
    
    spawn_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner]
        )
    )
    
    spawn_leg_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[leg_controller_spawner]
        )
    )
    
    spawn_head_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=leg_controller_spawner,
            on_exit=[head_controller_spawner]
        )
    )
    
    return LaunchDescription([
        world_arg,
        robot_state_publisher,
        gazebo_server,
        gazebo_client,
        spawn_robot,
        controller_manager,
        spawn_joint_state_broadcaster,
        spawn_arm_controller,
        spawn_leg_controller,
        spawn_head_controller
    ])
```

**Key features:**
- **Sequential startup**: Uses `RegisterEventHandler` and `OnProcessExit` to ensure controllers load after the robot spawns
- **Modular controller spawning**: Each body part has its own controller
- **Parameterization**: Supports custom world files via launch arguments
- **Sim time**: All nodes use `use_sim_time:=True` for synchronized simulation

**Controller configuration file (controllers.yaml):**

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100  # Hz
    
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    
    arm_position_controller:
      type: position_controllers/JointGroupPositionController
    
    leg_position_controller:
      type: position_controllers/JointGroupPositionController
    
    head_position_controller:
      type: position_controllers/JointGroupPositionController

arm_position_controller:
  ros__parameters:
    joints:
      - right_shoulder_pitch
      - right_shoulder_roll
      - right_elbow
      - left_shoulder_pitch
      - left_shoulder_roll
      - left_elbow
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

leg_position_controller:
  ros__parameters:
    joints:
      - right_hip_pitch
      - right_hip_roll
      - right_knee
      - right_ankle
      - left_hip_pitch
      - left_hip_roll
      - left_knee
      - left_ankle
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

head_position_controller:
  ros__parameters:
    joints:
      - neck_yaw
      - neck_pitch
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
```

---

## 4. Real-World Example: Complete Humanoid Launch

Let's walk through launching a complete humanoid robot system with sensors, controllers, and visualization.

### System Architecture

```mermaid
graph TB
    subgraph "Launch System"
        A[humanoid_simulation.launch.py]
    end
    
    subgraph "Core Nodes"
        B[Robot State Publisher]
        C[Controller Manager]
        D[Gazebo]
    end
    
    subgraph "Controllers"
        E[Joint State Broadcaster]
        F[Arm Controllers]
        G[Leg Controllers]
        H[Head Controller]
        I[Torso Controller]
    end
    
    subgraph "Sensors"
        J[Camera Plugin]
        K[IMU Plugin]
        L[Force Sensors]
    end
    
    subgraph "Visualization"
        M[RViz2]
    end
    
    A --> B
    A --> C
    A --> D
    A --> M
    
    B --> E
    C --> E
    C --> F
    C --> G
    C --> H
    C --> I
    
    D --> J
    D --> K
    D --> L
    
    J --> M
    K --> M
    E --> M
```

### Step-by-Step Launch Process

#### Step 1: Prepare URDF with Sensors and ros2_control

Add sensor plugins to your URDF:

```xml
<!-- Camera Sensor -->
<gazebo reference="head_link">
  <sensor name="head_camera" type="camera">
    <update_rate>30.0</update_rate>
    <camera>
      <horizontal_fov>1.3962634</horizontal_fov>
      <image>
        <width>640</width>
        <height>480</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.02</near>
        <far>300</far>
      </clip>
    </camera>
    <plugin name="camera_controller" filename="libgazebo_ros_camera.so">
      <ros>
        <namespace>/humanoid</namespace>
        <remapping>~/image_raw:=camera/image_raw</remapping>
        <remapping>~/camera_info:=camera/camera_info</remapping>
      </ros>
      <frame_name>head_camera_optical_frame</frame_name>
    </plugin>
  </sensor>
</gazebo>

<!-- IMU Sensor -->
<gazebo reference="torso_link">
  <sensor name="imu_sensor" type="imu">
    <always_on>true</always_on>
    <update_rate>100</update_rate>
    <plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so">
      <ros>
        <namespace>/humanoid</namespace>
        <remapping>~/out:=imu/data</remapping>
      </ros>
      <frame_name>torso_imu_frame</frame_name>
    </plugin>
  </sensor>
</gazebo>

<!-- Force/Torque Sensor (feet) -->
<gazebo reference="left_foot_link">
  <sensor name="left_foot_ft" type="force_torque">
    <update_rate>100</update_rate>
    <plugin name="ft_sensor_plugin" filename="libgazebo_ros_ft_sensor.so">
      <ros>
        <namespace>/humanoid</namespace>
        <remapping>~/out:=left_foot/wrench</remapping>
      </ros>
    </plugin>
  </sensor>
</gazebo>
```

#### Step 2: Configure Controllers for All Body Parts

Create `config/humanoid_controllers.yaml`:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    
    left_arm_controller:
      type: position_controllers/JointGroupPositionController
    
    right_arm_controller:
      type: position_controllers/JointGroupPositionController
    
    left_leg_controller:
      type: position_controllers/JointGroupPositionController
    
    right_leg_controller:
      type: position_controllers/JointGroupPositionController
    
    torso_controller:
      type: position_controllers/JointGroupPositionController
    
    head_controller:
      type: position_controllers/JointGroupPositionController

# Individual controller configurations
left_arm_controller:
  ros__parameters:
    joints:
      - left_shoulder_pitch
      - left_shoulder_roll
      - left_shoulder_yaw
      - left_elbow
      - left_wrist_pitch
      - left_wrist_roll
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

right_arm_controller:
  ros__parameters:
    joints:
      - right_shoulder_pitch
      - right_shoulder_roll
      - right_shoulder_yaw
      - right_elbow
      - right_wrist_pitch
      - right_wrist_roll
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

left_leg_controller:
  ros__parameters:
    joints:
      - left_hip_yaw
      - left_hip_roll
      - left_hip_pitch
      - left_knee
      - left_ankle_pitch
      - left_ankle_roll
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
      - effort

right_leg_controller:
  ros__parameters:
    joints:
      - right_hip_yaw
      - right_hip_roll
      - right_hip_pitch
      - right_knee
      - right_ankle_pitch
      - right_ankle_roll
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
      - effort

torso_controller:
  ros__parameters:
    joints:
      - torso_yaw
      - torso_pitch
      - torso_roll
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity

head_controller:
  ros__parameters:
    joints:
      - neck_yaw
      - neck_pitch
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
```

#### Step 3: Launch the Complete System

Run the master launch file:

```bash
ros2 launch my_humanoid humanoid_gazebo.launch.py world:=humanoid_playground.world
```

#### Step 4: Verify System Status

Check that all controllers loaded successfully:

```bash
ros2 control list_controllers
```

Expected output:
```
joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
left_arm_controller[position_controllers/JointGroupPositionController] active
right_arm_controller[position_controllers/JointGroupPositionController] active
left_leg_controller[position_controllers/JointGroupPositionController] active
right_leg_controller[position_controllers/JointGroupPositionController] active
torso_controller[position_controllers/JointGroupPositionController] active
head_controller[position_controllers/JointGroupPositionController] active
```

#### Step 5: Send Commands to Controllers

Test arm movement:

```bash
ros2 topic pub /left_arm_controller/commands std_msgs/msg/Float64MultiArray "data: [0.5, 0.3, 0.0, 1.57, 0.0, 0.0]"
```

Test leg movement for walking pose:

```bash
ros2 topic pub /right_leg_controller/commands std_msgs/msg/Float64MultiArray "data: [0.0, 0.0, 0.3, 0.6, -0.3, 0.0]"
```

#### Step 6: Monitor Sensor Data

View camera feed:
```bash
ros2 run rqt_image_view rqt_image_view /humanoid/camera/image_raw
```

View IMU data:
```bash
ros2 topic echo /humanoid/imu/data
```

View force sensors:
```bash
ros2 topic echo /humanoid/left_foot/wrench
ros2 topic echo /humanoid/right_foot/wrench
```

### Troubleshooting Common Issues

| Issue | Possible Cause | Solution |
|-------|---------------|----------|
| Controllers not loading | Controller manager not started | Check if `ros2_control_node` is running |
| "Joint not found" error | URDF joint names don't match config | Verify joint names in URDF and controllers.yaml |
| Robot falls immediately | No controllers active or wrong PID | Activate controllers and tune PID gains |
| Sensors not publishing | Plugin not loaded in URDF | Check Gazebo tags and plugin names |
| Simulation running slow | Too high update rate | Reduce controller update_rate to 50-100 Hz |

---

## Summary

In this chapter, you learned how to:

1. **Understand launch files**: ROS 2 launch files orchestrate complex robot systems by starting multiple nodes, configuring parameters, and managing dependencies.

2. **Work with controllers**: The ros2_control framework provides standardized interfaces for joint control through controllers like Joint State Broadcaster, Position Controller, and Velocity Controller.

3. **Connect controllers to URDF**: The `<ros2_control>` tag in URDF/XACRO files defines which joints can be controlled and what command/state interfaces they expose.

4. **Create comprehensive launch files**: Python launch files can include other launch files, spawn robots in Gazebo, load controllers sequentially, and configure sensor plugins.

5. **Simulate humanoid robots**: A complete humanoid system requires coordinated launching of the robot model, controllers for each body part, sensor plugins, and visualization tools.

**Key takeaways:**
- Launch files reduce system complexity and improve reproducibility
- Controllers bridge high-level commands to low-level actuator control
- Sequential startup (using event handlers) prevents race conditions
- Sensor plugins in Gazebo provide realistic data for testing algorithms
- Proper controller configuration is essential for stable robot operation

---

## Practice Quiz

Test your understanding with these questions:

### Question 1
What is the primary purpose of a ROS 2 launch file?

A) To compile ROS 2 packages  
B) To start multiple nodes and configure parameters simultaneously  
C) To create URDF models  
D) To monitor network traffic  

<details>
<summary>Show Answer</summary>

**Answer: B**

Launch files allow you to start multiple nodes with proper configuration in a single command, managing dependencies and execution order. They don't compile code (that's colcon), create URDFs (that's manual design), or monitor network (that's other tools).
</details>

### Question 2
Which controller type would you use to make a humanoid robot's arm reach a specific position and hold it there?

A) Joint State Broadcaster  
B) Velocity Controller  
C) Position Controller  
D) Effort Controller  

<details>
<summary>Show Answer</summary>

**Answer: C**

Position Controllers are designed to move joints to specific positions and maintain them using PID control. Joint State Broadcaster only publishes states, Velocity Controller controls speed (not position holding), and Effort Controller controls torque/force directly.
</details>

### Question 3
In a URDF file, what does the `<command_interface name="position">` tag specify inside a `<ros2_control>` block?

A) The current position of the joint  
B) The type of control input the joint can accept  
C) The maximum position limit  
D) The sensor reading interface  

<details>
<summary>Show Answer</summary>

**Answer: B**

The `command_interface` defines what type of commands you can send to the joint (position, velocity, or effort). It's not about reading current state (that's `state_interface`), setting limits (that's done elsewhere), or sensor configuration.
</details>

---

## Next Steps

In the next chapter, you'll learn about **trajectory planning and execution** for coordinated multi-joint movements, enabling your humanoid robot to perform complex tasks like walking, reaching, and manipulation with smooth, efficient motion.

**Recommended exercises:**
1. Create a launch file for your own robot design from previous chapters
2. Add a camera sensor to your robot's head and visualize the feed in RViz
3. Implement a simple joint position controller that cycles through different poses
4. Experiment with different controller update rates and observe the impact on simulation stability