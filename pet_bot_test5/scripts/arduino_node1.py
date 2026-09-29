#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
# from std_msgs.msg import String
import serial
from std_msgs.msg import Float64MultiArray
import time

class LedNode(Node):
   def __init__(self):
       super().__init__('led_node')
    #    self.subscription = self.create_subscription(String, 'led_control', self.led_control_callback, 10)
       self.subscription = self.create_subscription(Float64MultiArray,"/forward_position_controller/commands", self.led_control_callback, 10)
       self.arduino = serial.Serial('/dev/ttyUSB0', 9600, timeout=1)
       time.sleep(2)

   def led_control_callback(self, msg):
       incoming_data = msg.data
       self.get_logger().info(f'Received: "{incoming_data}"')
       if self.arduino and self.arduino.is_open:
           payload = ','.join(f"{v:.4f}" for v in incoming_data) + '\r'
           self.arduino.write(payload.encode('utf-8'))
           self.get_logger().info(f'Sent to Arduino: {incoming_data}')
       else:
           self.get_logger().error('Cannot send data. Serial port is closed.')


   def destroy_node(self):
       if self.arduino and self.arduino.is_open:
           self.arduino.close()
       super().destroy_node()


def main(args=None):
   rclpy.init(args=args)
   led_node = LedNode()
   try:
       rclpy.spin(led_node)
   except KeyboardInterrupt:
         pass
   finally:
       led_node.destroy_node()
       rclpy.shutdown()


if __name__ == '__main__':
   main()

