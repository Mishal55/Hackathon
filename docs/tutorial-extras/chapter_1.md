

## Learning Objectives

By the end of this chapter, you will be able to:

- Understand ROS 2 architecture and middleware
- Learn about nodes, topics, services, and parameters
- Apply ROS 2 concepts to humanoid robotics applications

---

## What is ROS 2?

**ROS 2 (Robot Operating System 2)** is an open-source middleware framework designed for building complex robotic systems. Despite its name, ROS 2 is not an operating system but rather a collection of software libraries, tools, and conventions that enable different components of a robot to communicate and work together seamlessly.

### The Robotic Nervous System

ROS 2 is often called the "robotic nervous system" because it performs a function analogous to the human nervous system:

- **Sensory Input**: Just as your nervous system receives signals from eyes, ears, and skin, ROS 2 collects data from cameras, LiDAR, IMUs, and other sensors
- **Processing**: Like the brain processes sensory information, ROS 2 nodes perform computation, decision-making, and planning
- **Motor Control**: Just as your nervous system sends signals to muscles, ROS 2 transmits commands to motors and actuators
- **Coordination**: The nervous system coordinates complex movements; ROS 2 synchronizes multiple robot components in real-time

In a humanoid robot, ROS 2 enables the head cameras to communicate with vision processing nodes, the planning system to calculate walking trajectories, and the motor controllers to execute precise joint movements—all happening simultaneously and in coordination.

---

## ROS 2 vs ROS 1

While ROS 1 was revolutionary for robotics research, ROS 2 addresses critical limitations for production robotics:

| Feature | ROS 1 | ROS 2 |
|---------|-------|-------|
| **Architecture** | Master-based (roscore required) | Decentralized (no master node) |
| **Middleware** | Custom TCP/UDP | DDS (Data Distribution Service) |
| **Real-time Support** | Limited, non-deterministic | Built-in real-time capabilities |
| **Security** | No built-in security | SROS2 with encryption & authentication |
| **Multi-robot** | Complex workarounds required | Native support |
| **Operating Systems** | Linux-centric | Linux, Windows, macOS, RTOS |
| **Python** | Python 2 (deprecated) | Python 3 |
| **Network** | Single network only | Multiple networks, QoS policies |
| **Lifecycle** | Basic node management | Managed lifecycle states |

**Why ROS 2 Matters for Humanoid Robotics:**

- **Reliability**: No single point of failure means the robot continues operating if one component fails
- **Real-time Performance**: Critical for balance control and collision avoidance
- **Security**: Essential for robots operating in public spaces
- **Determinism**: Predictable timing for safety-critical operations

---

## Core Components of ROS 2

### Nodes

A **node** is the fundamental computational unit in ROS 2. Each node is an independent process responsible for a specific task.

**In a humanoid robot, you might have:**

- `camera_node`: Captures images from head-mounted cameras
- `face_detection_node`: Identifies faces in camera feed
- `balance_controller_node`: Maintains upright posture
- `arm_trajectory_node`: Plans arm movements
- `speech_recognition_node`: Converts audio to text

**Node characteristics:**

- Each node has a unique name (e.g., `/perception/camera_left`)
- Nodes can be started, stopped, and restarted independently
- Nodes communicate through topics, services, and actions
- Multiple nodes can run in a single process (composable nodes) for efficiency

### Topics

**Topics** implement asynchronous, many-to-many communication using the publish-subscribe pattern.

**How topics work:**

```
[Publisher Node 1] ----\
                        \
[Publisher Node 2] -------> [/sensor/imu] ------> [Subscriber Node 1]
                        /                    \
[Publisher Node 3] ----/                      \--> [Subscriber Node 2]
```

**Key properties:**

- **Asynchronous**: Publishers don't wait for subscribers
- **Decoupled**: Publishers don't know about subscribers and vice versa
- **Typed**: Each topic carries messages of a specific type (e.g., `sensor_msgs/Image`)
- **Named**: Topics have hierarchical names (e.g., `/robot/sensors/camera/left/image_raw`)

**Example in humanoid robotics:**

- Topic: `/humanoid/joint_states`
- Message Type: `sensor_msgs/JointState`
- Publishers: Motor controller nodes
- Subscribers: Visualization tools, monitoring systems, motion planners

### Services

**Services** provide synchronous, request-reply communication for operations that need immediate responses.

**How services work:**

```
[Service Client]                    [Service Server]
      |                                    |
      |--------- Request ---------------->|
      |                                    |
      |                              [Processing]
      |                                    |
      |<-------- Response ----------------|
      |                                    |
```

**Key properties:**

- **Synchronous**: Client waits for server response
- **One-to-one**: Single client communicates with single server
- **Request-response**: Defined request and response message types
- **Blocking**: Client execution pauses until response received

**Example in humanoid robotics:**

- Service: `/humanoid/grasp_object`
- Request: Target object pose
- Response: Success/failure and grasp quality score
- Use case: Motion planner requests grasp pose from perception system

### Parameters

**Parameters** are configuration values that can be set and retrieved at runtime without modifying code.

**Common parameters for humanoid robots:**

- `joint_limits`: Maximum/minimum angles for each joint
- `pid_gains`: PID controller parameters for motor control
- `sensor_calibration`: Camera intrinsics, IMU biases
- `walking_speed_max`: Maximum safe walking velocity
- `safety_mode`: Enable/disable certain behaviors

**Parameter characteristics:**

- Can be set via command line, launch files, or programmatically
- Can be dynamically updated while nodes are running
- Support various types: integers, floats, strings, boolean, arrays
- Can have validation callbacks to ensure safe values

---

## DDS Middleware and Communication

### What is DDS?

**DDS (Data Distribution Service)** is an industry-standard middleware that ROS 2 uses for communication. Think of DDS as the postal system that delivers messages between nodes.

**DDS provides:**

- **Discovery**: Nodes automatically find each other on the network
- **Serialization**: Converts data structures to byte streams for transmission
- **Transport**: Handles actual message delivery over UDP/TCP
- **QoS**: Configurable quality-of-service policies

**Available DDS implementations:**

- **Fast DDS** (default): High performance, feature-rich
- **Cyclone DDS**: Lightweight, excellent for embedded systems
- **Connext DDS**: Commercial, enterprise-grade features

### Quality of Service (QoS)

**QoS policies** let you tune communication behavior for different requirements. This is crucial for humanoid robots where some data is critical (joint commands) and other data is best-effort (debug logs).

**Key QoS policies:**

| Policy | Options | Use Case |
|--------|---------|----------|
| **Reliability** | Reliable, Best Effort | Commands: Reliable; Sensor streams: Best Effort |
| **Durability** | Transient Local, Volatile | Configuration: Transient; Real-time data: Volatile |
| **History** | Keep Last N, Keep All | Latest sensor reading: Keep Last 1 |
| **Deadline** | Duration | Detect communication failures |
| **Lifespan** | Duration | Discard stale messages |
| **Liveliness** | Automatic, Manual | Monitor node health |

**Example QoS configuration:**

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# For critical motor commands
command_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,  # Ensure delivery
    history=HistoryPolicy.KEEP_LAST,
    depth=1,  # Only latest command matters
    durability=DurabilityPolicy.VOLATILE  # Don't store old commands
)

# For sensor data streaming
sensor_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,  # Speed over reliability
    history=HistoryPolicy.KEEP_LAST,
    depth=10,  # Buffer some messages
    durability=DurabilityPolicy.VOLATILE
)
```

---

## Real-World Example: Humanoid Robot Arm Control

Let's build a practical example showing how ROS 2 controls a humanoid robot's arm through coordinated nodes.

### System Architecture

```
[Trajectory Planner Node]
         |
         | publishes to
         |
         v
   [/arm/joint_commands] topic
         |
         | subscribes from
         |
         v
[Arm Controller Node] --> Controls physical motors
         |
         | publishes to
         |
         v
   [/arm/joint_states] topic
         |
         | subscribes from
         |
         v
[Monitoring Node] --> Displays current position
```

### Code Example 1: Publisher Node (Trajectory Planner)

This node generates smooth trajectories and publishes joint angle commands:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math

class ArmTrajectoryPlanner(Node):
    """
    Generates smooth joint trajectories for humanoid arm.
    Publishes target positions for shoulder, elbow, and wrist joints.
    """
    
    def __init__(self):
        super().__init__('arm_trajectory_planner')
        
        # Configure QoS for reliable command delivery
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1  # Only latest command matters
        )
        
        # Create publisher for joint commands
        self.publisher = self.create_publisher(
            JointState,
            '/arm/joint_commands',
            qos_profile
        )
        
        # Declare parameters for trajectory control
        self.declare_parameter('publish_frequency', 50.0)  # Hz
        self.declare_parameter('amplitude', 0.5)  # radians
        self.declare_parameter('frequency', 0.5)  # Hz
        
        # Get parameter values
        freq = self.get_parameter('publish_frequency').value
        self.amplitude = self.get_parameter('amplitude').value
        self.traj_freq = self.get_parameter('frequency').value
        
        # Create timer to publish at specified frequency
        self.timer = self.create_timer(1.0 / freq, self.publish_trajectory)
        
        # Internal state
        self.time = 0.0
        self.dt = 1.0 / freq
        
        self.get_logger().info(
            f'Arm trajectory planner initialized: {freq} Hz, '
            f'amplitude={self.amplitude} rad'
        )
    
    def publish_trajectory(self):
        """
        Generate and publish sinusoidal joint trajectory.
        Creates smooth, continuous motion for demonstration.
        """
        msg = JointState()
        
        # Timestamp the message
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        
        # Define joint names (matches URDF model)
        msg.name = [
            'shoulder_pitch',
            'shoulder_roll',
            'elbow_pitch',
            'wrist_roll'
        ]
        
        # Generate smooth sinusoidal trajectories
        # Phase-shifted for natural arm motion
        omega = 2 * math.pi * self.traj_freq
        msg.position = [
            self.amplitude * math.sin(omega * self.time),           # Shoulder pitch
            self.amplitude * 0.5 * math.cos(omega * self.time),    # Shoulder roll
            self.amplitude * 1.5 * math.sin(omega * self.time + math.pi/4),  # Elbow
            self.amplitude * 0.3 * math.sin(omega * self.time * 2)  # Wrist (faster)
        ]
        
        # Calculate velocities (derivative of position)
        msg.velocity = [
            self.amplitude * omega * math.cos(omega * self.time),
            -self.amplitude * 0.5 * omega * math.sin(omega * self.time),
            self.amplitude * 1.5 * omega * math.cos(omega * self.time + math.pi/4),
            self.amplitude * 0.6 * omega * math.cos(omega * self.time * 2)
        ]
        
        # Effort would be calculated by controller (zero for trajectory planner)
        msg.effort = [0.0] * len(msg.name)
        
        # Publish the command
        self.publisher.publish(msg)
        
        # Update time for next iteration
        self.time += self.dt
        
        # Log occasionally (not every message to avoid spam)
        if int(self.time * 10) % 10 == 0:
            self.get_logger().info(
                f'Published trajectory: shoulder_pitch={msg.position[0]:.3f} rad'
            )

def main(args=None):
    rclpy.init(args=args)
    node = ArmTrajectoryPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down trajectory planner...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Code Example 2: Subscriber Node (Arm Controller)

This node receives commands and controls the physical hardware:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class ArmController(Node):
    """
    Low-level controller that receives joint commands and controls motors.
    In production, this would interface with motor drivers via CAN bus or EtherCAT.
    """
    
    def __init__(self):
        super().__init__('arm_controller')
        
        # Configure QoS matching the publisher
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribe to joint commands
        self.command_subscription = self.create_subscription(
            JointState,
            '/arm/joint_commands',
            self.command_callback,
            qos_profile
        )
        
        # Publish actual joint states (feedback from encoders)
        self.state_publisher = self.create_publisher(
            JointState,
            '/arm/joint_states',
            10
        )
        
        # Declare controller parameters
        self.declare_parameter('kp', 10.0)  # Proportional gain
        self.declare_parameter('ki', 0.1)   # Integral gain
        self.declare_parameter('kd', 0.5)   # Derivative gain
        self.declare_parameter('max_torque', 5.0)  # Nm
        
        # Store current state
        self.current_positions = {}
        self.current_velocities = {}
        self.target_positions = {}
        self.position_errors = {}
        self.integral_errors = {}
        
        # Create timer for control loop (200 Hz for real-time control)
        self.create_timer(0.005, self.control_loop)
        
        self.get_logger().info('Arm controller initialized')
        self.get_logger().info(
            f'PID gains: Kp={self.get_parameter("kp").value}, '
            f'Ki={self.get_parameter("ki").value}, '
            f'Kd={self.get_parameter("kd").value}'
        )
    
    def command_callback(self, msg):
        """
        Receive target joint positions from trajectory planner.
        Store them for use in control loop.
        """
        for i, joint_name in enumerate(msg.name):
            self.target_positions[joint_name] = msg.position[i]
        
        # Log receipt of command (throttled)
        if hasattr(self, '_log_counter'):
            self._log_counter += 1
        else:
            self._log_counter = 0
            
        if self._log_counter % 50 == 0:  # Log every 50th message
            self.get_logger().debug(
                f'Received command for {len(msg.name)} joints'
            )
    
    def control_loop(self):
        """
        Main control loop executing at 200 Hz.
        Implements PID control to track target positions.
        """
        if not self.target_positions:
            return  # No commands received yet
        
        # Get PID parameters
        kp = self.get_parameter('kp').value
        ki = self.get_parameter('ki').value
        kd = self.get_parameter('kd').value
        max_torque = self.get_parameter('max_torque').value
        
        # Calculate control effort for each joint
        for joint_name, target_pos in self.target_positions.items():
            # Get current position (from encoder in real system)
            # Here we simulate with gradual convergence
            current_pos = self.current_positions.get(joint_name, 0.0)
            
            # Calculate error
            error = target_pos - current_pos
            
            # Update integral error (with anti-windup)
            if joint_name not in self.integral_errors:
                self.integral_errors[joint_name] = 0.0
            self.integral_errors[joint_name] += error * 0.005  # dt = 5ms
            self.integral_errors[joint_name] = max(
                -1.0, min(1.0, self.integral_errors[joint_name])
            )
            
            # Calculate derivative (velocity error)
            current_vel = self.current_velocities.get(joint_name, 0.0)
            velocity_error = 0.0 - current_vel  # Assuming target velocity = 0
            
            # PID control law
            torque = (
                kp * error +
                ki * self.integral_errors[joint_name] +
                kd * velocity_error
            )
            
            # Apply torque limits
            torque = max(-max_torque, min(max_torque, torque))
            
            # Simulate motor response (in real system: send torque to motor driver)
            # Simple first-order response
            self.current_positions[joint_name] = current_pos + 0.1 * error
            self.current_velocities[joint_name] = 0.1 * error / 0.005
        
        # Publish current joint states (feedback)
        self.publish_joint_states()
    
    def publish_joint_states(self):
        """
        Publish actual joint positions from encoders.
        This provides feedback for monitoring and higher-level controllers.
        """
        if not self.current_positions:
            return
        
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        
        msg.name = list(self.current_positions.keys())
        msg.position = [self.current_positions[n] for n in msg.name]
        msg.velocity = [self.current_velocities.get(n, 0.0) for n in msg.name]
        msg.effort = [0.0] * len(msg.name)  # Would be actual torque from sensors
        
        self.state_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ArmController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down arm controller...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Running the System

To run this arm control system:

```bash
# Terminal 1: Start the arm controller
ros2 run humanoid_control arm_controller

# Terminal 2: Start the trajectory planner
ros2 run humanoid_control arm_trajectory_planner

# Terminal 3: Monitor joint states
ros2 topic echo /arm/joint_states

# Terminal 4: Visualize in RViz
ros2 run rviz2 rviz2
```

### Message Flow Analysis

The complete control loop operates as follows:

1. **Trajectory Planner** (50 Hz):
   - Generates smooth joint angle targets
   - Publishes `JointState` message to `/arm/joint_commands`

2. **DDS Middleware**:
   - Serializes message
   - Delivers to all subscribers with matching QoS
   - Handles network transport

3. **Arm Controller** (200 Hz):
   - Receives target positions
   - Executes PID control loop
   - Sends torque commands to motors (hardware interface)
   - Reads encoder feedback

4. **State Feedback**:
   - Controller publishes actual positions to `/arm/joint_states`
   - Monitoring tools display current state
   - Higher-level planners can verify execution

**Key timing considerations:**

- Trajectory planner runs at 50 Hz (adequate for smooth motion)
- Controller runs at 200 Hz (typical for motor control)
- QoS ensures no commands are dropped (RELIABLE policy)
- History depth of 1 prevents outdated commands from queuing

---

## Practical Tips for ROS 2 Development

### Node Design Best Practices

- **Single Responsibility**: Each node should do one thing well
- **Configurable**: Use parameters instead of hardcoded values
- **Robust**: Handle missing topics, parameter changes, and failures gracefully
- **Logged**: Use appropriate logging levels (DEBUG, INFO, WARN, ERROR)
- **Documented**: Include docstrings and comments explaining behavior

### Topic Naming Conventions

Use hierarchical, descriptive names:

```
/robot_name/component/sensor_type/data_type
/humanoid/left_arm/camera/image_raw
/humanoid/right_leg/imu/data
/humanoid/torso/joint_states
```

### Common Pitfalls

- **QoS Mismatch**: Publisher and subscriber must have compatible QoS policies
- **Message Type Mismatch**: Topic type must match exactly
- **Name Conflicts**: Ensure node and topic names are unique
- **Rate Mismatch**: Publishers too fast overwhelm subscribers, too slow causes delays
- **No Error Handling**: Always check for invalid data and communication failures

---

## Summary

ROS 2 provides the communication infrastructure that enables complex humanoid robots to function as integrated systems. Understanding its core components is essential for robotic software development.

**Key Takeaways:**

- **ROS 2 is middleware**: It connects software components without being an OS itself
- **Nodes are independent processes**: Each performs a specific computational task
- **Topics enable asynchronous communication**: Publisher-subscriber pattern for sensor data and commands
- **Services provide request-reply**: For operations requiring immediate feedback
- **Parameters enable configuration**: Change behavior without modifying code
- **DDS provides reliable transport**: Industry-standard middleware with QoS policies
- **QoS policies tune communication**: Balance reliability, latency, and bandwidth for different needs

In the next chapter, we'll explore advanced ROS 2 patterns including actions for long-running tasks, lifecycle management for safe startup and shutdown, and component composition for efficient execution.

---

## Quiz Questions

**Question 1:** What is the main advantage of ROS 2's decentralized architecture over ROS 1's master-based system?

a) Faster message passing  
b) Smaller message sizes  
c) No single point of failure—nodes can discover each other without a central master  
d) Easier to learn for beginners  

**Question 2:** Which QoS reliability policy should you use for critical motor control commands in a humanoid robot?

a) BEST_EFFORT—for maximum speed  
b) RELIABLE—to ensure all commands are delivered  
c) VOLATILE—to discard old messages  
d) TRANSIENT_LOCAL—to store historical commands  

**Question 3:** In the arm control example, what is the purpose of publishing to `/arm/joint_states` from the controller node?

a) To send commands to the motors  
b) To provide feedback about actual joint positions for monitoring and control  
c) To configure PID parameters  
d) To discover other nodes on the network  

**Answers:** 1-c, 2-b, 3-b

---

## Additional Resources

- [ROS 2 Documentation](https://docs.ros.org/en/humble/)
- [rclpy API Reference](https://docs.ros2.org/latest/api/rclpy/)
- [DDS QoS Policies Explained](https://fast-dds.docs.eprosima.com/en/latest/fastdds/dds_layer/core/policy/policy.html)
- [ROS 2 Design Patterns](https://design.ros2.org/)