#!/usr/bin/env python3
"""
Interactive Operator Terminal & Keyboard Controller
Allows the experimenter / supervisor to:
- Trigger trials ('s' -> START)
- Provide keyboard decisions ('l' -> LEFT, 'r' -> RIGHT)
- Cancel active navigation safely ('c' / 'space' -> CANCEL/ABORT)
- Reset experiment state machine ('reset')
"""

import sys
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class KeyboardTeleopInput(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_input')

        self.declare_parameter('control_cmd_topic', '/experiment/cmd')
        self.declare_parameter('state_topic', '/experiment/state')

        self.control_cmd_topic = self.get_parameter('control_cmd_topic').get_parameter_value().string_value
        self.state_topic = self.get_parameter('state_topic').get_parameter_value().string_value

        self.pub_cmd = self.create_publisher(String, self.control_cmd_topic, 10)
        self.sub_state = self.create_subscription(String, self.state_topic, self.state_callback, 10)

        self.current_state = "UNKNOWN"
        self.get_logger().info(f"Operator Terminal active. Publishing to {self.control_cmd_topic}")

    def state_callback(self, msg: String):
        self.current_state = msg.data

    def send_cmd(self, cmd_text: str):
        msg = String()
        msg.data = cmd_text.upper()
        self.pub_cmd.publish(msg)
        print(f"\n[COMMAND SENT] -> {msg.data}")


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleopInput()

    print("\n" + "="*60)
    print("      TIAGo Experiment Operator Console")
    print("="*60)
    print("  's' or 'start'   : Start New Trial (START -> P1)")
    print("  'l' or 'left'    : Manual LEFT Decision")
    print("  'r' or 'right'   : Manual RIGHT Decision")
    print("  'h' or 'home'    : Drive Robot Back to START Pose")
    print("  'c' or 'cancel'  : CANCEL Active Navigation Goal")
    print("  'reset'          : Reset Coordinator to IDLE")
    print("  'q' or 'quit'    : Exit Console")
    print("="*60 + "\n")

    def input_thread():
        while rclpy.ok():
            try:
                line = input(f"[State: {node.current_state}] Enter command: ").strip().lower()
                if not line:
                    continue
                if line in ['s', 'start']:
                    node.send_cmd("START")
                elif line in ['l', 'left']:
                    node.send_cmd("LEFT")
                elif line in ['r', 'right']:
                    node.send_cmd("RIGHT")
                elif line in ['h', 'home', 'return']:
                    node.send_cmd("HOME")
                elif line in ['c', 'cancel', 'abort', 'stop', ' ']:
                    node.send_cmd("CANCEL")
                elif line == 'reset':
                    node.send_cmd("RESET")
                elif line in ['q', 'quit']:
                    rclpy.shutdown()
                    break
                else:
                    print("Unrecognized command. Valid options: start, left, right, home, cancel, reset, quit")
            except (EOFError, KeyboardInterrupt):
                break

    t = threading.Thread(target=input_thread, daemon=True)
    t.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
