


## Learning Objectives

By the end of this chapter, you will be able to:

- Write Python ROS 2 nodes using rclpy
- Implement publisher/subscriber and service/client patterns
- Apply these patterns to control humanoid robot components
- Understand message flow and communication timing in ROS 2

---

## Understanding ROS 2 Communication

Before writing code, let's understand the three primary communication patterns in ROS 2 and when to use each.

### What Are Nodes?

A **node** is a single executable process in ROS 2 that performs a specific task. Think of nodes as specialized workers in a factory:

- **Camera Node**: Captures and publishes images
- **Object Detection Node**: Analyzes images and identifies objects
- **Motion Planner Node**: Calculates trajectories
- **Motor Controller Node**: Sends commands to actuators

**Node Characteristics:**

- Each node has a unique name in the ROS 2 graph (e.g., `/perception/camera_left`)
- Nodes run independently and can crash without affecting others
- Multiple nodes can run in the same process (composable nodes)
- Nodes communicate through topics, services, and actions

**Why use multiple nodes?**

- **Modularity**: Each node can be developed and tested independently
- **Reusability**: A camera node can work with any robot
- **Fault Isolation**: If one node crashes, others continue running
- **Distributed Computing**: Nodes can run on different computers

### What Are Topics?

**Topics** implement the **publish-subscribe pattern** for streaming data. This is ideal for continuous data flows like sensor readings or status updates.

**Topic Communication Flow:**

```
                    [/robot/camera/image] Topic
                            |
    +-------------------+---+---+-------------------+
    |                   |       |                   |
    v                   v       v                   v
[Publisher 1]      [Publisher 2]  [Subscriber 1]  [Subscriber 2]
Camera Node        Depth Camera   Object Detection  Visualization
                                  Node              Node
```

**Key Properties of Topics:**

- **Asynchronous**: Publishers don't wait for subscribers
- **Many-to-Many**: Multiple publishers and subscribers per topic
- **Typed**: Each topic has a specific message type (e.g., `sensor_msgs/Image`)
- **Unidirectional**: Data flows only from publishers to subscribers
- **Continuous**: Data streams at regular intervals

**When to Use Topics:**

- ✅ Sensor data streams (camera images, IMU readings, joint states)
- ✅ Continuous status updates (battery level, temperature)
- ✅ Commands that don't need acknowledgment (velocity commands)
- ❌ Operations requiring confirmation (use services instead)

### What Are Services?

**Services** implement the **request-reply pattern** for operations that need immediate responses. This is ideal for triggering actions or querying information.

**Service Communication Flow:**

```
[Service Client]                    [Service Server]
     |                                     |
     |------- Request: "Open Hand" ------>|
     |                                     |
     |                               [Processing]
     |                               Execute Action
     |                                     |
     |<----- Response: "Success" ----------|
     |                                     |
   Waits                              Ready for
   for reply                          next request
```

**Key Properties of Services:**

- **Synchronous**: Client blocks until it receives a response
- **One-to-One**: Single client communicates with single server
- **Bidirectional**: Request goes to server, response returns to client
- **Transactional**: Clear start and end of operation
- **Typed**: Defined request and response message types

**When to Use Services:**

- ✅ Operations requiring confirmation (grasp object, move to pose)
- ✅ Queries needing immediate answers (get current position, check status)
- ✅ Configuration changes (set parameter, switch mode)
- ❌ Continuous data streams (use topics instead)
- ❌ Long-running operations (use actions instead)

---

## How ROS 2 Communication Works

Understanding the underlying mechanism helps debug issues and optimize performance.

### The ROS 2 Communication Stack

```
+---------------------------------+
|  Your Python/C++ Code           |  Application Layer
+---------------------------------+
|  rclpy / rclcpp                 |  Client Libraries
+---------------------------------+
|  rcl (ROS Client Library)       |  Core ROS Logic
+---------------------------------+
|  rmw (ROS Middleware Interface) |  Abstraction Layer
+---------------------------------+
|  DDS Implementation             |  Transport Layer
|  (Fast DDS, Cyclone DDS, etc.)  |
+---------------------------------+
|  UDP/TCP Network                |  Network Layer
+---------------------------------+
```

### Message Lifecycle

**For Topics (Publish-Subscribe):**

1. **Publisher creates message**: Allocate memory and populate data
2. **Publish call**: `publisher.publish(msg)`
3. **Serialization**: DDS converts message to byte stream
4. **Network transmission**: UDP/TCP sends data to subscribers
5. **Discovery**: DDS matches publishers with subscribers
6. **Deserialization**: Subscribers convert bytes back to message
7. **Callback execution**: Subscriber's callback function runs with message

**For Services (Request-Reply):**

1. **Client sends request**: `future = client.call_async(request)`
2. **Serialization & transmission**: Request sent to server
3. **Server callback executes**: Processes request and creates response
4. **Response transmission**: Server sends result back
5. **Future completion**: Client's future is marked done
6. **Client retrieves response**: `result = future.result()`

### Quality of Service (QoS) Impact

QoS policies affect how messages are delivered:

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# For critical commands - ensure delivery
reliable_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10
)

# For high-frequency sensor data - prioritize speed
best_effort_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1
)
```

---

## Step-by-Step: Creating a Publisher

Let's create a node that publishes temperature sensor data from a humanoid robot's motors.

### Publisher Example: Motor Temperature Monitor

```python
#!/usr/bin/env python3
"""
Motor Temperature Publisher Node
Simulates reading temperature sensors from robot motors
and publishes data for monitoring systems.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import random

class MotorTemperaturePublisher(Node):
    """
    Publishes motor temperature readings at regular intervals.
    In a real system, this would interface with actual temperature sensors.
    """
    
    def __init__(self):
        # Initialize the node with a unique name
        super().__init__('motor_temperature_publisher')
        
        # Declare parameters for configuration
        self.declare_parameter('publish_rate', 10.0)  # Hz
        self.declare_parameter('num_motors', 6)  # Number of motors to monitor
        self.declare_parameter('base_temperature', 35.0)  # Celsius
        
        # Retrieve parameter values
        publish_rate = self.get_parameter('publish_rate').value
        self.num_motors = self.get_parameter('num_motors').value
        self.base_temp = self.get_parameter('base_temperature').value
        
        # Configure QoS for sensor data
        # Best effort is fine for temperature - if one reading is lost, next one arrives soon
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1  # Only latest reading matters
        )
        
        # Create publisher
        # Topic: /robot/motors/temperature
        # Message Type: Float32MultiArray (array of temperatures)
        self.publisher = self.create_publisher(
            Float32MultiArray,
            '/robot/motors/temperature',
            sensor_qos
        )
        
        # Create timer to publish at specified rate
        timer_period = 1.0 / publish_rate  # seconds
        self.timer = self.create_timer(timer_period, self.publish_temperature)
        
        # Initialize motor names for logging
        self.motor_names = [
            'shoulder_pitch_L', 'shoulder_roll_L', 'elbow_L',
            'shoulder_pitch_R', 'shoulder_roll_R', 'elbow_R'
        ][:self.num_motors]
        
        self.get_logger().info(
            f'Motor temperature publisher started: {publish_rate} Hz, '
            f'{self.num_motors} motors'
        )
    
    def publish_temperature(self):
        """
        Read motor temperatures and publish.
        In production, this would interface with real sensors via GPIO, I2C, or CAN bus.
        """
        # Create message
        msg = Float32MultiArray()
        
        # Simulate temperature readings (base temp + small random variation)
        temperatures = []
        for i in range(self.num_motors):
            # Add random variation: ±2°C from base temperature
            temp = self.base_temp + random.uniform(-2.0, 2.0)
            # Occasionally simulate higher temperature (motor under load)
            if random.random() < 0.1:  # 10% chance
                temp += random.uniform(5.0, 10.0)
            temperatures.append(temp)
        
        msg.data = temperatures
        
        # Publish the message
        self.publisher.publish(msg)
        
        # Log every 50 messages to avoid spam (5 seconds at 10 Hz)
        if not hasattr(self, '_msg_count'):
            self._msg_count = 0
        self._msg_count += 1
        
        if self._msg_count % 50 == 0:
            # Find hottest motor
            max_temp = max(temperatures)
            max_idx = temperatures.index(max_temp)
            self.get_logger().info(
                f'Published temps: hottest={self.motor_names[max_idx]} '
                f'at {max_temp:.1f}°C'
            )

def main(args=None):
    # Initialize ROS 2
    rclpy.init(args=args)
    
    # Create node
    node = MotorTemperaturePublisher()
    
    try:
        # Keep node running
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down motor temperature publisher')
    finally:
        # Cleanup
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

**Key Concepts in This Publisher:**

- **Node Initialization**: `super().__init__('node_name')` creates the node
- **Parameters**: Allow runtime configuration without code changes
- **QoS Configuration**: Best effort for sensor data that updates frequently
- **Timer**: `create_timer()` calls callback at regular intervals
- **Publishing**: `publisher.publish(msg)` sends data to all subscribers
- **Logging**: `self.get_logger().info()` helps with debugging

**Running the Publisher:**

```bash
# Run with default parameters
ros2 run humanoid_sensors motor_temperature_publisher

# Run with custom parameters
ros2 run humanoid_sensors motor_temperature_publisher \
    --ros-args -p publish_rate:=20.0 -p num_motors:=12

# Monitor published messages
ros2 topic echo /robot/motors/temperature
```

---

## Step-by-Step: Creating a Subscriber

Now let's create a node that subscribes to temperature data and triggers alerts for overheating motors.

### Subscriber Example: Temperature Monitor

```python
#!/usr/bin/env python3
"""
Temperature Monitor Subscriber Node
Monitors motor temperatures and triggers alerts when thresholds are exceeded.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class TemperatureMonitor(Node):
    """
    Subscribes to motor temperatures and monitors for overheating.
    Triggers warnings and can initiate safety protocols.
    """
    
    def __init__(self):
        super().__init__('temperature_monitor')
        
        # Declare monitoring parameters
        self.declare_parameter('warning_threshold', 50.0)  # Celsius
        self.declare_parameter('critical_threshold', 60.0)  # Celsius
        self.declare_parameter('alert_cooldown', 5.0)  # seconds between alerts
        
        # Get parameter values
        self.warning_temp = self.get_parameter('warning_threshold').value
        self.critical_temp = self.get_parameter('critical_threshold').value
        self.alert_cooldown = self.get_parameter('alert_cooldown').value
        
        # Configure QoS to match publisher
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Create subscription
        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/robot/motors/temperature',
            self.temperature_callback,
            sensor_qos
        )
        
        # Track alert state to avoid spam
        self.last_alert_time = self.get_clock().now()
        self.motor_names = [
            'shoulder_pitch_L', 'shoulder_roll_L', 'elbow_L',
            'shoulder_pitch_R', 'shoulder_roll_R', 'elbow_R'
        ]
        
        # Statistics tracking
        self.message_count = 0
        self.max_temp_seen = 0.0
        
        self.get_logger().info(
            f'Temperature monitor started: '
            f'Warning={self.warning_temp}°C, Critical={self.critical_temp}°C'
        )
    
    def temperature_callback(self, msg):
        """
        Called whenever a new temperature message is received.
        This is the heart of the subscriber - processes incoming data.
        """
        self.message_count += 1
        temperatures = msg.data
        
        # Validate message
        if not temperatures:
            self.get_logger().warn('Received empty temperature array')
            return
        
        # Ensure we have names for all motors
        if len(temperatures) > len(self.motor_names):
            # Add generic names if needed
            for i in range(len(self.motor_names), len(temperatures)):
                self.motor_names.append(f'motor_{i}')
        
        # Find maximum temperature
        max_temp = max(temperatures)
        max_idx = temperatures.index(max_temp)
        hottest_motor = self.motor_names[max_idx]
        
        # Update statistics
        if max_temp > self.max_temp_seen:
            self.max_temp_seen = max_temp
        
        # Check for critical temperature
        if max_temp >= self.critical_temp:
            self.handle_critical_temperature(hottest_motor, max_temp, temperatures)
        
        # Check for warning temperature
        elif max_temp >= self.warning_temp:
            self.handle_warning_temperature(hottest_motor, max_temp, temperatures)
        
        # Log status periodically (every 100 messages)
        if self.message_count % 100 == 0:
            avg_temp = sum(temperatures) / len(temperatures)
            self.get_logger().info(
                f'Status: {self.message_count} readings, '
                f'Avg={avg_temp:.1f}°C, Max ever={self.max_temp_seen:.1f}°C'
            )
    
    def handle_warning_temperature(self, motor_name, temperature, all_temps):
        """
        Handle warning-level temperature (approaching dangerous levels).
        """
        current_time = self.get_clock().now()
        time_since_alert = (current_time - self.last_alert_time).nanoseconds / 1e9
        
        # Only alert if cooldown period has passed
        if time_since_alert >= self.alert_cooldown:
            self.get_logger().warn(
                f'⚠️  WARNING: {motor_name} temperature at {temperature:.1f}°C '
                f'(threshold: {self.warning_temp}°C)'
            )
            self.last_alert_time = current_time
            
            # In production: reduce motor load, increase cooling
    
    def handle_critical_temperature(self, motor_name, temperature, all_temps):
        """
        Handle critical temperature (immediate action required).
        """
        self.get_logger().error(
            f'🚨 CRITICAL: {motor_name} at {temperature:.1f}°C! '
            f'Threshold: {self.critical_temp}°C'
        )
        
        # In production: emergency stop, activate cooling, alert operators
        # For now, log all motor temperatures for diagnosis
        temp_str = ', '.join([
            f'{name}={temp:.1f}°C' 
            for name, temp in zip(self.motor_names[:len(all_temps)], all_temps)
        ])
        self.get_logger().error(f'All motors: {temp_str}')
        
        # Reset alert cooldown for critical alerts
        self.last_alert_time = self.get_clock().now()

def main(args=None):
    rclpy.init(args=args)
    node = TemperatureMonitor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down temperature monitor')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

**Key Concepts in This Subscriber:**

- **Subscription Creation**: `create_subscription()` registers callback for topic
- **Callback Function**: Automatically called when messages arrive
- **QoS Matching**: Must match publisher's QoS policies
- **Data Validation**: Always check message contents before processing
- **Rate Limiting**: Avoid logging every message to prevent spam
- **State Management**: Track alerts to implement cooldown periods

**Running Publisher and Subscriber Together:**

```bash
# Terminal 1: Start publisher
ros2 run humanoid_sensors motor_temperature_publisher

# Terminal 2: Start monitor
ros2 run humanoid_sensors temperature_monitor

# Terminal 3: Check communication
ros2 node list  # See both nodes
ros2 topic list  # See /robot/motors/temperature
ros2 topic hz /robot/motors/temperature  # Measure publish rate
```

---

## Step-by-Step: Creating a Service

Services are perfect for triggering actions that need confirmation. Let's implement a hand control service for a humanoid robot.

### Service Definition

First, we need to define the service interface. Create `HandControl.srv`:

```
# HandControl.srv - Service definition for controlling robot hand

# Request
string command          # "open" or "close"
float32 position        # 0.0 (fully open) to 1.0 (fully closed)
float32 force           # Maximum grip force in Newtons (0.0 to 10.0)

---

# Response
bool success            # True if command executed successfully
string message          # Status message or error description
float32 actual_position # Actual achieved position
float32 execution_time  # Time taken to execute (seconds)
```

### Service Server Example: Hand Controller

```python
#!/usr/bin/env python3
"""
Hand Control Service Server
Provides a service to open/close the humanoid robot's hand.
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetBool  # Using standard service for simplicity
import time

class HandControlServer(Node):
    """
    Service server that controls robot hand gripper.
    Accepts commands to open/close hand and returns execution status.
    """
    
    def __init__(self):
        super().__init__('hand_control_server')
        
        # Declare parameters
        self.declare_parameter('hand_name', 'right_hand')
        self.declare_parameter('max_force', 10.0)  # Newtons
        self.declare_parameter('motion_time', 1.5)  # seconds
        
        # Get parameters
        self.hand_name = self.get_parameter('hand_name').value
        self.max_force = self.get_parameter('max_force').value
        self.motion_time = self.get_parameter('motion_time').value
        
        # Create service
        # For simplicity, using SetBool (request: bool data, response: bool success, string message)
        # In production, use custom service definition
        self.service = self.create_service(
            SetBool,
            f'/robot/{self.hand_name}/control',
            self.handle_hand_control
        )
        
        # Track current hand state
        self.is_closed = False
        self.current_position = 0.0  # 0.0 = open, 1.0 = closed
        
        self.get_logger().info(
            f'Hand control service ready: /robot/{self.hand_name}/control'
        )
        self.get_logger().info(
            f'Send True to close hand, False to open hand'
        )
    
    def handle_hand_control(self, request, response):
        """
        Service callback - executes when client sends request.
        
        Args:
            request: SetBool.Request with 'data' field (True=close, False=open)
            response: SetBool.Response to populate with result
        
        Returns:
            response: Populated response object
        """
        command = "close" if request.data else "open"
        target_position = 1.0 if request.data else 0.0
        
        self.get_logger().info(
            f'Received command: {command} {self.hand_name}'
        )
        
        # Check if already in target state
        if (request.data and self.is_closed) or (not request.data and not self.is_closed):
            response.success = True
            response.message = f'Hand already {command}ed'
            self.get_logger().info(response.message)
            return response
        
        # Execute motion
        try:
            start_time = time.time()
            
            # Simulate gradual hand motion
            # In production: send commands to motor controller
            steps = 10
            for i in range(steps + 1):
                progress = i / steps
                self.current_position = (
                    self.current_position * (1 - progress) +
                    target_position * progress
                )
                time.sleep(self.motion_time / steps)
                
                # Log progress every 25%
                if i % (steps // 4) == 0:
                    self.get_logger().debug(
                        f'Hand motion progress: {int(progress * 100)}%'
                    )
            
            # Update state
            self.is_closed = request.data
            execution_time = time.time() - start_time
            
            # Prepare success response
            response.success = True
            response.message = (
                f'Successfully {command}ed {self.hand_name} '
                f'in {execution_time:.2f}s'
            )
            
            self.get_logger().info(response.message)
            
        except Exception as e:
            # Handle errors
            response.success = False
            response.message = f'Failed to {command} hand: {str(e)}'
            self.get_logger().error(response.message)
        
        return response

def main(args=None):
    rclpy.init(args=args)
    node = HandControlServer()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down hand control server')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Service Client Example: Hand Control Interface

```python
#!/usr/bin/env python3
"""
Hand Control Service Client
Sends commands to control robot hand via service calls.
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetBool
import sys

class HandControlClient(Node):
    """
    Client node that calls hand control service.
    Can be used programmatically or from command line.
    """
    
    def __init__(self):
        super().__init__('hand_control_client')
        
        # Declare parameters
        self.declare_parameter('hand_name', 'right_hand')
        self.declare_parameter('timeout', 5.0)  # seconds
        
        # Get parameters
        hand_name = self.get_parameter('hand_name').value
        self.timeout = self.get_parameter('timeout').value
        
        # Create service client
        service_name = f'/robot/{hand_name}/control'
        self.client = self.create_client(SetBool, service_name)
        
        # Wait for service to be available
        self.get_logger().info(f'Waiting for service: {service_name}')
        if not self.client.wait_for_service(timeout_sec=self.timeout):
            self.get_logger().error(
                f'Service {service_name} not available after {self.timeout}s'
            )
            raise RuntimeError('Service not available')
        
        self.get_logger().info(f'Connected to {service_name}')
    
    def send_command(self, close_hand):
        """
        Send command to open or close hand.
        
        Args:
            close_hand (bool): True to close, False to open
        
        Returns:
            tuple: (success, message) from service response
        """
        # Create request
        request = SetBool.Request()
        request.data = close_hand
        
        command_str = "close" if close_hand else "open"
        self.get_logger().info(f'Sending command: {command_str} hand')
        
        # Call service asynchronously
        future = self.client.call_async(request)
        
        # Wait for response
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout)
        
        if future.result() is not None:
            response = future.result()
            self.get_logger().info(
                f'Service response: {response.message}'
            )
            return response.success, response.message
        else:
            self.get_logger().error(
                f'Service call failed: {future.exception()}'
            )
            return False, 'Service call failed'
    
    def interactive_mode(self):
        """
        Interactive command-line interface for hand control.
        """
        self.get_logger().info('=' * 50)
        self.get_logger().info('Interactive Hand Control')
        self.get_logger().info('Commands: open, close, quit')
        self.get_logger().info('=' * 50)
        
        while rclpy.ok():
            try:
                # Get user input
                cmd = input('\nEnter command (open/close/quit): ').strip().lower()
                
                if cmd == 'quit' or cmd == 'q':
                    self.get_logger().info('Exiting interactive mode')
                    break
                elif cmd == 'open':
                    self.send_command(False)
                elif cmd == 'close':
                    self.send_command(True)
                else:
                    print(f'Unknown command: {cmd}')
                    
            except KeyboardInterrupt:
                break

def main(args=None):
    rclpy.init(args=args)
    
    try:
        node = HandControlClient()
        
        # Check if command provided via command line
        if len(sys.argv) > 1:
            command = sys.argv[1].lower()
            if command == 'open':
                node.send_command(False)
            elif command == 'close':
                node.send_command(True)
            else:
                node.get_logger().error(f'Unknown command: {command}')
        else:
            # Run interactive mode
            node.interactive_mode()
            
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error: {e}')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
```

**Key Concepts in Service Implementation:**

- **Server Creation**: `create_service()` registers callback for requests
- **Blocking Operations**: Service callbacks can take time (unlike topic callbacks)
- **Error Handling**: Always handle exceptions and return appropriate responses
- **Client Creation**: `create_client()` prepares to call service
- **Async Calls**: `call_async()` sends request without blocking node
- **Future Pattern**: Wait for response using `spin_until_future_complete()`

**Running the Service System:**

```bash
# Terminal 1: Start service server
ros2 run humanoid_control hand_control_server

# Terminal 2: Call service from command line
ros2 service call /robot/right_hand/control example_interfaces/srv/SetBool "{data: true}"

# Terminal 3: Use Python client
ros2 run humanoid_control hand_control_client close

# Or run in interactive mode
ros2 run humanoid_control hand_control_client
```

---

## Real-World Example: Complete Hand Control System

Let's combine everything into a comprehensive hand control system with feedback.

### System Architecture

```
[User Command]
      |
      v
[Hand Control Client] ----service call----> [Hand Control Server]
                                                     |
                                                     | controls
                                                     v
                                              [Motor Drivers]
                                                     |
                                                     | reads position
                                                     v
                                              [Position Encoders]
                                                     |
                                                     | publishes
                                                     v
                                           [/hand/joint_states] topic
                                                     |
                                                     | subscribes
                                                     v
                                              [Monitoring Node]
```

### Message Flow Diagram

**Opening Hand Sequence:**

```
Time  Client          Service         Motor       Encoder      Monitor
  |                                                              
  |   send request                                               
  |------------------->|                                         
  |                    |                                         
  |                    | start motion                            
  |                    |------------>|                           
  |                    |             |                           
  |                    |             | moving...                 
  |                    |             |                           
  |                    |             | read position             
  |                    |             |------------>|             
  |                    |             |             |             
  |                    |             |             | publish state
  |                    |             |             |------------>|
  |                    |             |             |             |
  |                    | motion done |             |      display
  |                    |<------------|             |             |
  |                    |                           |             |
  |   send response    |                           |             |
  |<-------------------|                           |             |
  |                                                              
```

### Integration Example

Here's how these components work together in practice:

**Scenario**: Humanoid robot needs to grasp a cup

1. **Vision system** detects cup location (not shown in code)
2. **Motion planner** calculates arm trajectory to cup (not shown)
3. **Arm controller** executes trajectory using topics (Chapter 2 example)
4. **Hand control client** calls service to close hand
5. **Hand control server** executes grasp
6. **Position feedback** published via topic to monitoring systems
7. **Force sensors** confirm successful grasp (via topics)

**Complete workflow code:**

```python
#!/usr/bin/env python3
"""
Integrated Grasp Controller
Combines service calls and topic subscriptions for complete hand control.
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import SetBool
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32

class GraspController(Node):
    """
    High-level controller that orchestrates grasping using
    services for commands and topics for feedback.
    """
    
    def __init__(self):
        super().__init__('grasp_controller')
        
        # Service client for hand control
        self.hand_client = self.create_client(
            SetBool,
            '/robot/right_hand/control'
        )
        
        # Subscribe to hand position feedback
        self.position_subscription = self.create_subscription(
            JointState,
            '/robot/right_hand/joint_states',
            self.position_callback,
            10
        )
        
        # Subscribe to force sensor
        self.force_subscription = self.create_subscription(
            Float32,
            '/robot/right_hand/force',
            self.force_callback,
            10
        )
        
        # State tracking
        self.current_position = 0.0
        self.current_force = 0.0
        self.grasp_successful = False
        
        self.get_logger().info('Grasp controller ready')
    
    def position_callback(self, msg):
        """Process position feedback from hand encoders."""
        if 'finger_joint' in msg.name:
            idx = msg.name.index('finger_joint')
            self.current_position = msg.position[idx]
    
    def force_callback(self, msg):
        """Process force feedback from grip sensors."""
        self.current_force = msg.data
        
        # Check if object is gripped (force threshold)
        if self.current_force > 1.0:  # Newtons
            self.grasp_successful = True
            self.get_logger().info(
                f'Object grasped! Force: {self.current_force:.2f}N'
            )
    
    def execute_grasp(self):
        """
        Execute complete grasp sequence:
        1. Close hand via service
        2. Monitor force feedback via topic
        3. Return success/failure
        """
        self.get_logger().info('Executing grasp sequence...')
        
        # Step 1: Call service to close hand
        request = SetBool.Request()
        request.data = True  # Close
        
        future = self.hand_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        
        if not future.result().success:
            self.get_logger().error('Failed to close hand')
            return False
        
        # Step 2: Wait for force feedback (via topic subscription)
        self.get_logger().info('Waiting for object contact...')
        self.grasp_successful = False
        
        timeout = 2.0  # seconds
        start_time = self.get_clock().now()
        
        while not self.grasp_successful:
            rclpy.spin_once(self, timeout_sec=0.1)
            
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > timeout:
                self.get_logger().warn('Grasp timeout - no object detected')
                return False
        
        return True

def main(args=None):
    rclpy.init(args=args)
    controller = GraspController()
    
    # Execute grasp
    success = controller.execute_grasp()
    
    if success:
        print('✅ Grasp successful!')
    else:
        print('❌ Grasp failed')
    
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

## Communication Patterns Summary

### When to Use Topics vs Services

| Criterion | Topics | Services |
|-----------|--------|----------|
| **Data flow** | Continuous streaming | One-time request/response |
| **Timing** | Asynchronous (fire and forget) | Synchronous (wait for reply) |
| **Use case** | Sensor data, status updates | Commands, queries, triggers |
| **Example** | Camera images, joint states | Grasp object, get position |
| **Relationship** | Many publishers, many subscribers | One client, one server |
| **Feedback** | No acknowledgment | Explicit response |

### Best Practices

**For Publishers:**

- Choose appropriate QoS policies for your data type
- Set reasonable publishing rates (avoid overwhelming subscribers)
- Use meaningful topic names with hierarchical structure
- Include timestamps in message headers
- Log errors but avoid spamming console

**For Subscribers:**

- Keep callbacks short and fast (< 10ms when possible)
- Process data in separate thread if computation is heavy
- Validate incoming messages before using them
- Handle missing or malformed data gracefully
- Match QoS policies with publishers

**For Services:**

- Design clear request/response interfaces
- Return meaningful error messages
- Set appropriate timeouts for calls
- Handle exceptions in server callbacks
- Consider using actions for long-running operations (> 5 seconds)

---

## Debugging Communication Issues

### Common Problems and Solutions

**Problem: Subscriber not receiving messages**

```bash
# Check if topic exists
ros2 topic list

# Check message rate
ros2 topic hz /your/topic

# Verify QoS compatibility
ros2 topic info /your/topic --verbose

# Echo messages to see content
ros2 topic echo /your/topic
```

**Problem: Service call hangs**

```bash
# Check if service exists
ros2 service list

# Test service from command line
ros2 service call /your/service example_interfaces/srv/SetBool "{data: true}"

# Check service type
ros2 service type /your/service
```

**Problem: QoS mismatch**

```python
# Publisher uses RELIABLE
publisher_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE)

# Subscriber uses BEST_EFFORT - NO MATCH!
subscriber_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT)

# Solution: Match policies or use compatible combinations
# RELIABLE publisher can send to RELIABLE subscriber ✓
# BEST_EFFORT publisher can send to BEST_EFFORT subscriber ✓
# RELIABLE publisher CAN send to BEST_EFFORT subscriber ✓
# BEST_EFFORT publisher CANNOT send to RELIABLE subscriber ✗
```

---

## Summary

ROS 2's communication patterns provide flexible, efficient ways to build complex robotic systems. Understanding when and how to use nodes, topics, and services is fundamental to robotics software development.

**Key Takeaways:**

- **Nodes** are independent processes that perform specific computations
- **Topics** use publish-subscribe for streaming data (sensors, status, commands)
- **Services** use request-reply for operations needing confirmation (triggers, queries)
- **QoS policies** tune communication behavior for different requirements
- **rclpy** provides Python interface to ROS 2 functionality
- **Callbacks** are the heart of ROS 2 - they execute when data arrives
- **Asynchronous patterns** enable responsive, concurrent robot behavior

**Communication Pattern Selection:**

- Use **topics** for continuous data streams and fire-and-forget commands
- Use **services** for one-time operations requiring confirmation
- Use **actions** (next chapter) for long-running tasks with progress feedback
- Combine patterns for complex behaviors (services trigger, topics provide feedback)

In the next chapter, we'll explore actions for long-running tasks, parameter management for runtime configuration, and launch files for starting complete robotic systems.

---

## Quiz Questions

**Question 1:** What is the key difference between topics and services in ROS 2?

a) Topics are faster than services  
b) Topics use asynchronous publish-subscribe, services use synchronous request-reply  
c) Services can have multiple subscribers, topics cannot  
d) Topics require QoS configuration, services do not  

**Question 2:** In the hand control example, why is a service used instead of a topic?

a) Services are more reliable than topics  
b) The operation requires confirmation that the hand opened/closed successfully  
c) Topics cannot control hardware  
d) Services use less network bandwidth  

**Question 3:** What happens if a subscriber's QoS reliability is RELIABLE but the publisher's is BEST_EFFORT?

a) Messages will be delivered successfully  
b) Only some messages will be delivered  
c) No messages will be delivered - QoS policies are incompatible  
d) An error will be logged but messages will still arrive  

**Answers:** 1-b, 2-b, 3-c

---

## Hands-On Exercise

Try building your own temperature monitoring system:

1. **Create a publisher** that simulates CPU temperature readings
2. **Create a subscriber** that logs temperatures and warns when > 80°C
3. **Add a service** to reset temperature statistics
4. **Run all components** and observe communication
5. **Experiment with QoS** - what happens with BEST_EFFORT vs RELIABLE?

**Bonus Challenge:** Add a second subscriber that saves temperature data to a CSV file for analysis.

---

## Additional Resources

- [ROS 2 rclpy API Documentation](https://docs.ros2.org/latest/api/rclpy/)
- [Understanding ROS 2 Topics](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html)
- [Understanding ROS 2 Services](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html)
- [ROS 2 QoS Policies Guide](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
- [ROS 2 Design Patterns](https://design.ros2.org/)