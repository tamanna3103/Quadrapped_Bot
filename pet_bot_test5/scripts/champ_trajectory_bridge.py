#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

JOINT_ORDER = [
    "servoroterf1",
    "upperlegf1",
    "lowerlegf1",
    "servoroterf2",
    "upperlegf2",
    "lowerlegf2",
    "servoroter1",
    "upperlegb1",
    "lowerlegb1",
    "servoroterb2",
    "upperlegb2",
    "lowerlegb2",
]

class ChampTrajectoryBridge(Node):
    def __init__(self):
        super().__init__("champ_trajectory_bridge")

        self.declare_parameter(
            "input_topic",
            "/joint_group_position_controller/joint_trajectory"
        )

        input_topic = self.get_parameter(
            "input_topic"
        ).value

        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/forward_position_controller/commands",
            10
        )

        self.subscription = self.create_subscription(
            JointTrajectory,
            input_topic,
            self.trajectory_callback,
            10
        )

        self.get_logger().info(
            f"Listening for CHAMP trajectories on: {input_topic}"
        )

    def trajectory_callback(self, msg):
        if not msg.points:
            return

        point = msg.points[-1]

        if len(msg.joint_names) != len(point.positions):
            self.get_logger().error("Invalid CHAMP trajectory message")
            return

        joint_positions = dict(
            zip(msg.joint_names, point.positions)
        )

        missing = [
            joint for joint in JOINT_ORDER
            if joint not in joint_positions
        ]

        if missing:
            self.get_logger().error(
                f"CHAMP message is missing PetBot joints: {missing}"
            )
            return

        output = Float64MultiArray()

        output.data = [
            joint_positions[joint]
            for joint in JOINT_ORDER
        ]

        self.publisher.publish(output)

def main():
    rclpy.init()
    node = ChampTrajectoryBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
