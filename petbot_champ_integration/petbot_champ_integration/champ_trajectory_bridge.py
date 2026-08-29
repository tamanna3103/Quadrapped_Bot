#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory

MAP = [
    ("champ_fl_hip", "servoroterf1", -0.4, -1),
    ("champ_fl_thigh", "upperlegf1", 0.0, 1),
    ("champ_fl_knee", "lowerlegf1", 0.0, 1),
    ("champ_fr_hip", "servoroterf2", 0.4, 1),
    ("champ_fr_thigh", "upperlegf2", 0.0, -1),
    ("champ_fr_knee", "lowerlegf2", 0.0, -1),
    ("champ_rl_hip", "servoroter1", 0.4, 1),
    ("champ_rl_thigh", "upperlegb1", 0.0, -1),
    ("champ_rl_knee", "lowerlegb1", 0.0, 1),
    ("champ_rr_hip", "servoroterb2", -0.4, -1),
    ("champ_rr_thigh", "upperlegb2", 0.0, -1),
    ("champ_rr_knee", "lowerlegb2", 0.0, -1),
]

class ChampTrajectoryBridge(Node):
    def __init__(self):
        super().__init__("champ_trajectory_bridge")
        self.publisher = self.create_publisher(
            Float64MultiArray,
            "/forward_position_controller/commands",
            10
        )
        self.subscription = self.create_subscription(
            JointTrajectory,
            "/petbot_champ/joint_trajectory",
            self.callback,
            10
        )
        self.count = 0
        self.get_logger().info("PetBot CHAMP bridge is ready")

    def callback(self, message):
        if not message.points:
            return

        point = message.points[-1]

        if len(message.joint_names) != len(point.positions):
            self.get_logger().error("Invalid CHAMP trajectory")
            return

        champ = dict(zip(message.joint_names, point.positions))
        needed = [entry[0] for entry in MAP]

        if any(joint not in champ for joint in needed):
            self.get_logger().error("CHAMP joint mapping is incomplete")
            return

        values = [
            offset + sign * champ[champ_joint]
            for champ_joint, _, offset, sign in MAP
        ]

        if any(not math.isfinite(value) or abs(value) > 1.55 for value in values):
            self.get_logger().error("Rejected unsafe CHAMP command")
            return

        output = Float64MultiArray()
        output.data = values
        self.publisher.publish(output)

        self.count += 1
        if self.count % 50 == 0:
            self.get_logger().info(
                f"PetBot command: {[round(value, 3) for value in values]}"
            )

def main():
    rclpy.init()
    node = ChampTrajectoryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
