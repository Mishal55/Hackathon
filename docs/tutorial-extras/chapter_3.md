```markdown
---
id: python-agents-bridge
title: Bridging Python AI Agents to ROS
sidebar_position: 4
---

## Learning Objectives
Upon completing this chapter, you will be able to:
- Connect Python AI agents to ROS 2 for robot control.
- Understand the comprehensive control flow from an AI agent through ROS 2 to physical robot actions.
- Implement basic communication patterns between Python agents and ROS 2 nodes.

## Chapter Content

### 1. What is an AI Agent?

An AI agent is an entity that perceives its environment through sensors and acts upon that environment using effectors. In the context of robotics, an AI agent can range from a simple script that responds to specific sensor inputs to a complex, large language model (LLM) based system capable of high-level reasoning and planning. The core of an AI agent lies in its decision-making capabilities.

**How AI Agents Make Decisions**

AI agents operate on a cycle of perception, processing, and action. They gather data from the robot's sensors (e.g., cameras, lidar, joint encoders), process this information using various algorithms (e.g., neural networks, rule-based systems, planning algorithms), and then decide on an action. This action is translated into commands for the robot's effectors (e.g., motors, grippers, locomotion systems).

**High-Level vs Low-Level Control**

-   **High-level control** involves abstract decision-making, such as path planning, task sequencing, or goal setting. An AI agent might decide, "Go to the kitchen and fetch a glass of water." This high-level command then needs to be broken down into many smaller, executable steps.
-   **Low-level control** deals with the direct manipulation of robot hardware, such as setting motor torques, joint angles, or wheel velocities. For example, moving a robot arm from point A to point B requires precise low-level control of each joint.

AI agents typically operate at the high-level, providing strategic commands that are then translated into low-level actions by intermediate systems, often within ROS 2.

**Why Humanoid Robots Need Agents**

Humanoid robots, with their complex degrees of freedom, diverse sensor inputs, and need to interact in human environments, greatly benefit from AI agents. Agents can:
-   **Manage complexity:** Coordinate multiple subsystems (arms, legs, head, vision) to perform coherent actions.
-   **Enable autonomy:** Allow the robot to make decisions and adapt to unforeseen circumstances without constant human intervention.
-   **Facilitate natural interaction:** Interpret complex human commands and translate them into physical actions, crucial for collaborative tasks.

### 2. How Python Agents Communicate with ROS 2

ROS 2 acts as the crucial middleware, or "nervous system," that bridges the high-level decisions of a Python AI agent with the low-level control of the robot's hardware.

**Architecture: Agent → ROS Node → Controller → Robot**

The communication architecture can be visualized as a pipeline:

```mermaid
graph TD
    A[Python AI Agent] --> B(ROS 2 Node)
    B --> C{ROS 2 Controller}
    C --> D[Robot Hardware]
    D --> E[Sensors]
    E --> A
```

**Message Flow Explanation**

1.  **Python AI Agent:** This is where the intelligent decision-making occurs. The agent processes sensor data (potentially received via ROS 2 topics), generates a high-level command (e.g., "move right arm forward," "turn head left"), and packages it into a ROS 2 message.
2.  **ROS 2 Node:** A dedicated `rclpy` (ROS 2 client library for Python) node acts as an intermediary. It subscribes to topics where the AI agent publishes commands or provides a service interface that the agent can call. This node then translates the agent's high-level command into specific ROS 2 actions, topics, or service calls understood by the robot's controllers.
3.  **ROS 2 Controller:** These are specialized ROS 2 nodes (often implemented in C++ for performance) that manage specific robot hardware. For instance, a "Joint Trajectory Controller" would take a desired sequence of joint positions and velocities and send the corresponding commands to the robot's motors.
4.  **Robot Hardware:** The physical components of the robot (motors, actuators, sensors) that execute the commands and provide feedback.

**Example: “Raise right arm” → ROS 2 action sequence**

Let's trace the command "Raise right arm":

1.  **AI Agent Decision:** The Python AI agent decides, based on its task plan, that the robot needs to "raise its right arm."
2.  **Agent Publishes/Calls:** The agent formats this into a ROS 2 message. This might be a custom message type like `ArmCommand` with fields for `arm_id` ("right") and `action` ("raise"), or it might directly call a ROS 2 action server for joint control.
3.  **ROS 2 Node Receives:** A Python ROS 2 node subscribes to the `arm_commands` topic or is the action client for `joint_trajectory_action`. It receives the "raise right arm" command.
4.  **Node Translates:** This ROS 2 node knows the specific joint names and desired angles for "raising the right arm." It might construct a `JointTrajectory` message containing a series of waypoints for the robot's right arm joints.
5.  **Node Sends to Controller:** The `JointTrajectory` message is published to the `joint_trajectory_controller/joint_trajectory` topic (or sent as a goal to the corresponding action server).
6.  **Controller Executes:** The Joint Trajectory Controller receives the message, calculates the necessary motor commands, and sends them directly to the robot's right arm motors.
7.  **Robot Moves:** The robot's right arm moves to the desired position.

### 3. Code Examples

Here we'll illustrate a simple Python AI agent generating a command and a ROS 2 node receiving and processing it.

**Simple Python AI Agent Generating a Command**

This agent will simply print a command that it *would* send to ROS. In a real scenario, this would involve `rclpy` for publishing.

```python
# simple_agent.py
import time
import random

class SimpleAIAgent:
    def __init__(self, agent_id="agent_001"):
        self.agent_id = agent_id
        self.commands = ["move_forward", "turn_left", "turn_right", "stop"]

    def make_decision(self, sensor_data=None):
        """Simulates making a decision based on (dummy) sensor data."""
        if sensor_data is None:
            # For simplicity, just pick a random command
            command = random.choice(self.commands)
        else:
            # In a real agent, sensor_data would inform the decision
            if sensor_data.get("obstacle_ahead"):
                command = "stop"
            else:
                command = "move_forward"
        print(f"Agent {self.agent_id} decided: {command}")
        return command

    def run(self, iterations=5):
        print(f"--- Running {self.agent_id} ---")
        for i in range(iterations):
            # Imagine receiving sensor data here
            dummy_sensor_data = {"iteration": i, "obstacle_ahead": i == 2}
            command_to_send = self.make_decision(dummy_sensor_data)
            # In a real system, 'command_to_send' would be published to ROS 2
            time.sleep(1) # Simulate processing time
        print(f"--- {self.agent_id} Finished ---")

if __name__ == "__main__":
    agent = SimpleAIAgent()
    agent.run()
```

**ROS 2 Node (rclpy) that Receives the Command**

This ROS 2 node will subscribe to a topic and print any command it receives.

```python
# command_receiver_node.py
import rclpy
from rclpy.node import Node
from std_msgs.msg import String # We'll use a simple String message for commands

class CommandReceiver(Node):
    def __init__(self):
        super().__init__('command_receiver')
        self.subscription = self.create_subscription(
            String,
            'robot_commands',
            self.listener_callback,
            10)
        self.get_logger().info('Command Receiver Node started. Waiting for commands...')

    def listener_callback(self, msg):
        self.get_logger().info(f'Received command from agent: "{msg.data}"')
        # Here, you would translate msg.data into specific robot actions
        if msg.data == "move_forward":
            self.get_logger().info("Executing: Move robot forward.")
            # Call a service, publish to another topic, etc.
        elif msg.data == "turn_left":
            self.get_logger().info("Executing: Turn robot left.")
        # ... handle other commands

def main(args=None):
    rclpy.init(args=args)
    command_receiver = CommandReceiver()
    rclpy.spin(command_receiver)
    command_receiver.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

To run this:
1.  Open two terminals.
2.  In one terminal, source your ROS 2 environment and run the ROS node: `ros2 run your_package_name command_receiver` (replace `your_package_name` with your actual package name).
3.  In the second terminal, run the agent script (this one isn't ROS-aware, so it just prints for now).

**Message Publishing Example (from Agent to ROS)**

Now, let's integrate `rclpy` into our agent so it actually publishes.

```python
# ros_agent_publisher.py
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time
import random

class ROSAIAgent(Node):
    def __init__(self, agent_id="ros_agent_001"):
        super().__init__('ros_ai_agent')
        self.agent_id = agent_id
        self.publisher_ = self.create_publisher(String, 'robot_commands', 10)
        self.commands = ["move_forward", "turn_left", "turn_right", "stop"]
        self.get_logger().info(f'ROS AI Agent {self.agent_id} started.')

    def make_decision_and_publish(self, sensor_data=None):
        """Makes a decision and publishes it to the 'robot_commands' topic."""
        if sensor_data is None:
            command = random.choice(self.commands)
        else:
            if sensor_data.get("obstacle_ahead"):
                command = "stop"
            else:
                command = "move_forward"

        msg = String()
        msg.data = command
        self.publisher_.publish(msg)
        self.get_logger().info(f'Agent {self.agent_id} publishing: "{msg.data}"')
        return command

def main(args=None):
    rclpy.init(args=args)
    ros_agent = ROSAIAgent()

    # Simulate running the agent for a few iterations
    for i in range(5):
        dummy_sensor_data = {"iteration": i, "obstacle_ahead": i == 2}
        ros_agent.make_decision_and_publish(dummy_sensor_data)
        time.sleep(1) # Wait for a second before the next decision

    ros_agent.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

To run these two together:
1.  Open two terminals.
2.  In one terminal, source your ROS 2 environment and run the receiver node: `ros2 run your_package_name command_receiver`
3.  In the second terminal, source your ROS 2 environment and run the publisher agent: `ros2 run your_package_name ros_agent_publisher`

You will see the `command_receiver` node log messages indicating it's receiving commands from the `ros_agent_publisher`.

**Service Call Example (from Agent to ROS for immediate feedback)**

For commands that require a response or immediate execution, an AI agent might prefer a ROS 2 service call. Here, we'll demonstrate a very simple client-side call. (The service server would be a separate ROS 2 node.)

Let's assume there's a service `/robot_status` that returns the robot's current state.

```python
# ros_agent_service_client.py
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts # Using a simple example service

class ROSAgentServiceClient(Node):
    def __init__(self):
        super().__init__('ros_agent_service_client')
        self.client = self.create_client(AddTwoInts, 'add_two_ints') # Assume this service exists
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('service not available, waiting again...')
        self.req = AddTwoInts.Request()

    def send_request(self, a, b):
        self.req.a = a
        self.req.b = b
        self.future = self.client.call_async(self.req)
        self.get_logger().info(f'Agent sending service request for {a} + {b}')
        return self.future

def main(args=None):
    rclpy.init(args=args)
    ros_agent_client = ROSAgentServiceClient()
    future = ros_agent_client.send_request(5, 7) # Agent requests to add 5 and 7

    rclpy.spin_until_future_complete(ros_agent_client, future)

    if future.result() is not None:
        ros_agent_client.get_logger().info('Result of add_two_ints: %d' % future.result().sum)
    else:
        ros_agent_client.get_logger().error('Service call failed %r' % (future.exception(),))

    ros_agent_client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```
To run this example, you would need a corresponding `add_two_ints_server.py` node running, provided by `example_interfaces`.

### 4. Real-World Example: LLM-based Agent Control

Imagine an LLM (Large Language Model) serving as the high-level AI agent for a humanoid robot. This LLM processes natural language commands from a human or analyzes complex environmental states and generates high-level instructions.

Here’s how an LLM-based agent might control various humanoid movements via ROS 2:

1.  **Human Command/Internal Goal:** A human says, "Robot, please pick up that red cup on the table." Or, the LLM determines autonomously, "I need to go to the kitchen and grab a drink."

2.  **LLM Reasoning and Task Decomposition:**
    *   The LLM interprets "pick up that red cup" and breaks it down into sub-tasks: `navigate_to_table`, `identify_red_cup`, `reach_for_cup`, `grasp_cup`, `lift_cup`.
    *   For `reach_for_cup`, the LLM might decide it needs to move the `right_arm`.

3.  **Generating ROS-Compatible Commands:**
    *   The LLM translates these sub-tasks into structured commands, perhaps JSON or a custom ROS message format, that a specialized ROS 2 "LLM-to-Robot" intermediary node can understand.

    *   **Humanoid Arm Movement:** For "reach for cup," the LLM might output:
        ```json
        {
            "command_type": "arm_pose_target",
            "arm_id": "right_arm",
            "target_pose": {
                "x": 0.5, "y": -0.2, "z": 0.8,
                "orientation": {"roll": 0.0, "pitch": 1.57, "yaw": 0.0}
            },
            "speed": "normal"
        }
        ```
        This JSON is received by the ROS 2 intermediary node, which converts it into a `moveit_msgs/msg/JointTrajectory` or a `geometry_msgs/msg/Pose` goal for a `MoveIt` action server, which then plans and executes the arm movement via the Joint Trajectory Controller.

    *   **Head Rotation:** If the LLM needs the robot to "look at the red cup," it might issue:
        ```json
        {
            "command_type": "head_look_at_point",
            "target_point": {"x": 1.0, "y": 0.0, "z": 0.7},
            "speed": "slow"
        }
        ```
        The ROS 2 node translates this into joint commands for the robot's neck joints, publishing to a head controller topic or action.

    *   **Walking Commands:** For `navigate_to_table`, the LLM might first determine the table's coordinates from a mapping system and then generate:
        ```json
        {
            "command_type": "navigate_to_pose",
            "target_pose": {
                "x": 2.5, "y": 1.0, "theta": 0.0
            },
            "frame_id": "map"
        }
        ```
        This is sent to the ROS 2 navigation stack (e.g., Nav2), which handles path planning, local control, and sends velocity commands to the robot's locomotion controller.

4.  **Feedback and Iteration:** As the robot executes these commands, sensor data (e.g., camera feeds confirming the cup's position, joint encoder feedback) is streamed back to the LLM agent via ROS 2 topics. The LLM continuously perceives, processes, and refines its plan, allowing for robust and adaptive execution of complex tasks.

This setup demonstrates how a powerful, high-level AI agent can leverage the modular and distributed nature of ROS 2 to precisely control the intricate movements of a humanoid robot.

## Summary
This chapter explored how Python AI agents bridge to ROS 2 for robot control. We defined AI agents, distinguished between high-level and low-level control, and understood the critical need for agents in humanoid robotics. We then detailed the architecture and message flow from an agent through ROS 2 to the robot hardware, providing code examples for message publishing and service calls. Finally, we examined a real-world scenario of an LLM-based agent controlling complex humanoid movements like arm articulation, head rotation, and locomotion commands.

## Quiz Questions
1.  Explain the primary role of ROS 2 when connecting a Python AI agent to a robot.
2.  Describe the typical flow of a high-level command (e.g., "wave hand") from an AI agent to the robot's physical movement, mentioning at least three distinct components in the chain.
3.  In the context of an LLM-based agent controlling a humanoid robot, why would you use a ROS 2 service call instead of a topic for a command that retrieves the robot's current battery status?
```