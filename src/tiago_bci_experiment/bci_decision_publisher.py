#!/usr/bin/env python3
"""
BCI Decision Publisher & Replay Node
Simulates EEG classifier outputs or acts as a bridge for live BCI streaming to the Experiment Coordinator.

Modes:
- 'interactive': User types decision (L/R) and confidence (or default 0.9).
- 'automated': Sequentially replays a configured test script (e.g. valid trials, low confidence tests, timeouts).
- 'continuous': Listens to external classifier / TCP stream and forwards to ROS 2 topic.
"""

import sys
import time
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class BciDecisionPublisher(Node):
    def __init__(self):
        super().__init__('bci_decision_publisher')

        self.declare_parameter('decision_topic', '/bci_decision')
        self.declare_parameter('mode', 'interactive')  # 'interactive' or 'automated'
        self.declare_parameter('auto_sequence', 'LEFT,RIGHT,LEFT,LOW_CONF,TIMEOUT,RIGHT')
        self.declare_parameter('default_confidence', 0.88)

        self.decision_topic = self.get_parameter('decision_topic').get_parameter_value().string_value
        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.auto_sequence_str = self.get_parameter('auto_sequence').get_parameter_value().string_value
        self.default_confidence = self.get_parameter('default_confidence').get_parameter_value().double_value

        self.pub_decision = self.create_publisher(String, self.decision_topic, 10)
        self.pub_control = self.create_publisher(String, '/experiment/cmd', 10)

        # Coordinator state subscriber to know when the decision window is open
        self.coordinator_state = "IDLE"
        # Identity + timing of the *current* decision window, used by automated_step()
        # to fire exactly once per genuinely new window -- see that method's docstring
        # for the bug this fixes.
        self.window_trial_id = None
        self.window_open_time = None
        self.window_handled = False
        self.sub_state = self.create_subscription(String, '/experiment/state', self.state_callback, 10)

        self.get_logger().info(
            f"=== BCI Decision Publisher Initialized ===\n"
            f"  Topic: {self.decision_topic}\n"
            f"  Mode: {self.mode}\n"
            f"  Default Confidence: {self.default_confidence}"
        )

        if self.mode == 'automated':
            self.sequence = [s.strip().upper() for s in self.auto_sequence_str.split(',') if s.strip()]
            self.seq_index = 0
            self.timer = self.create_timer(1.0, self.automated_step)
        elif self.mode == 'interactive':
            self.timer = self.create_timer(0.5, self.interactive_poll)

    def state_callback(self, msg: String):
        parts = msg.data.split(':')
        new_state = parts[0]
        trial_id = parts[1] if len(parts) > 1 else None

        # Edge-triggered: only when freshly ENTERING WAITING_FOR_DECISION (not on
        # every repeated message with the same state) do we open a new window.
        # The coordinator always transitions through other states (NAVIGATING_TO_P1,
        # SETTLING_AT_P1, ...) between trials, so this reliably catches every fresh
        # window, including back-to-back trials -- trial_id alone wouldn't be
        # necessary for that, but recording it is cheap and useful for logging.
        if new_state == "WAITING_FOR_DECISION" and self.coordinator_state != "WAITING_FOR_DECISION":
            self.window_trial_id = trial_id
            self.window_open_time = time.time()
            self.window_handled = False
            if self.mode == 'interactive':
                print("\n>>> Decision window OPEN -- L/R will register now <<<")
        elif self.coordinator_state == "WAITING_FOR_DECISION" and new_state != "WAITING_FOR_DECISION":
            if self.mode == 'interactive':
                print(f">>> Decision window CLOSED (coordinator now {new_state}) <<<")

        self.coordinator_state = new_state

    def publish_decision(self, decision: str, confidence: float):
        payload = {
            "decision": decision,
            "confidence": confidence,
            "timestamp": time.time(),
            "source": "KEYBOARD" if self.mode == 'interactive' else "MOCK_BCI"
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pub_decision.publish(msg)
        self.get_logger().info(f"Published BCI Decision: {msg.data}")

    def publish_control(self, command: str):
        msg = String()
        msg.data = command
        self.pub_control.publish(msg)
        self.get_logger().info(f"Published control command: {command}")

    def automated_step(self):
        """Automated test driver triggered when coordinator opens a decision window.

        Fixed 2026-09-03 (found during a real Phase 9 test run -- see the G7
        result in docs/protocols/phase_test_protocols.md): the original version
        gated purely on "is current state WAITING_FOR_DECISION", checked on a
        1Hz timer, with a blocking time.sleep(1.5) before publishing. That
        meant: (a) seq_index advanced and the *next* tick could see the same
        still-open window (e.g. after a LOW_CONF rejection, which leaves the
        window open) and fire again immediately: confirmed in testing, 3
        sequence items fired within ~3s of one real window opening; (b) the
        blocking sleep froze the whole node's executor for 1.5s each time,
        which happened to make the race worse by delaying when this callback
        could next observe a state change. The experiment_coordinator's own
        state-gating (only the first message received while genuinely in
        WAITING_FOR_DECISION is processed, everything else silently ignored)
        absorbed this without any real safety impact, but it meant the
        auto_sequence didn't map one-to-one onto trials as intended.

        Fix: gate on the specific window, not just the current state string.
        state_callback() edge-triggers window_open_time/window_handled only
        when freshly entering WAITING_FOR_DECISION. This method fires at most
        once per window (window_handled is set True immediately, before the
        publish call, so it can't double-fire even within one tick), and only
        once at least 1.5s have really elapsed since the window opened --
        checked via elapsed wall-clock time on each non-blocking 1Hz tick,
        not a blocking sleep.
        """
        if self.coordinator_state != "WAITING_FOR_DECISION":
            return
        if self.window_handled or self.window_open_time is None:
            return
        if time.time() - self.window_open_time < 1.5:
            return
        if self.seq_index >= len(self.sequence):
            return

        self.window_handled = True  # before publishing: no re-entrant double-fire
        target = self.sequence[self.seq_index]
        self.seq_index += 1

        self.get_logger().info(
            f"[Automated Test] Dispatching test event '{target}' for window "
            f"(trial_id={self.window_trial_id})..."
        )
        if target == "LEFT":
            self.publish_decision("LEFT", confidence=0.88)
        elif target == "RIGHT":
            self.publish_decision("RIGHT", confidence=0.92)
        elif target == "LOW_CONF":
            self.get_logger().info("[Automated Test] Emulating low-confidence decision (0.45)...")
            self.publish_decision("LEFT", confidence=0.45)
        elif target == "TIMEOUT":
            self.get_logger().info("[Automated Test] Emulating subject timeout / NO_DECISION (no message sent)...")
        else:
            self.publish_decision(target, confidence=0.85)

    def interactive_poll(self):
        # In interactive mode, non-blocking notification of state
        pass


def main(args=None):
    rclpy.init(args=args)
    node = BciDecisionPublisher()

    if node.mode == 'interactive':
        print("\n" + "="*50)
        print(" BCI Interactive Decision Terminal")
        print(" Commands:")
        print("   's' or 'start'   -> Send START (begin a new trial)")
        print("   'l' or 'left'    -> Send LEFT decision (conf=0.88)")
        print("   'r' or 'right'   -> Send RIGHT decision (conf=0.88)")
        print("   'low'            -> Send low confidence LEFT (conf=0.40)")
        print("   'c' or 'cancel'  -> Send CANCEL (abort current trial)")
        print("   'h' or 'home'    -> Send HOME (multi-hop return to START, settling")
        print("                       between each corner; ~4 min for the full maze)")
        print("   'q'              -> Quit")
        print("="*50 + "\n")

        import threading
        def cli_loop():
            while rclpy.ok():
                try:
                    user_in = input("BCI Decision [S/L/R/LOW/C/H/q]: ").strip().lower()
                    if user_in in ['l', 'r', 'left', 'right', 'low'] and node.coordinator_state != "WAITING_FOR_DECISION":
                        print(f"  (warning: coordinator is in {node.coordinator_state}, not WAITING_FOR_DECISION -- "
                              f"this will be silently ignored. Wait for the 'Decision window OPEN' message.)")
                    if user_in in ['s', 'start']:
                        node.publish_control("START")
                    elif user_in in ['l', 'left']:
                        node.publish_decision("LEFT", confidence=node.default_confidence)
                    elif user_in in ['r', 'right']:
                        node.publish_decision("RIGHT", confidence=node.default_confidence)
                    elif user_in == 'low':
                        node.publish_decision("LEFT", confidence=0.40)
                    elif user_in in ['c', 'cancel']:
                        node.publish_control("CANCEL")
                    elif user_in in ['h', 'home']:
                        print("  (sending HOME -- returns via short corner-to-corner hops with a")
                        print("   settle between each; takes a few minutes. Wait for 'Robot is back")
                        print("   at START' before starting the next trial.)")
                        node.publish_control("HOME")
                    elif user_in == 'q':
                        rclpy.shutdown()
                        break
                    else:
                        print("Unknown input. Use 's', 'l', 'r', 'low', 'c', 'h', or 'q'.")
                except (EOFError, KeyboardInterrupt):
                    break

        cli_thread = threading.Thread(target=cli_loop, daemon=True)
        cli_thread.start()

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
