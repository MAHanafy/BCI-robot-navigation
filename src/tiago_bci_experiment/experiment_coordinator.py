#!/usr/bin/env python3
"""
TIAGo Experiment Coordinator Node
ROS 2 Humble / Nav2 State Machine for Virtual-Corridor and BCI Maze Navigation.

Manages:
1. Trial progression: START -> P1 (Decision Point) -> Decision Window -> Selected Branch (LEFT/RIGHT) -> GOAL.
2. Velocity settling & decision window gating.
3. Decision validation (confidence threshold, duplicate rejection, timeout handling).
4. Nav2 NavigateToPose action dispatch, monitoring, and operator cancellation.
5. Trial data logging to CSV.
"""

import os
import csv
import time
import math
import json
import yaml
from enum import Enum
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from std_msgs.msg import String, Header, Float32
from collections import deque
from std_srvs.srv import Empty
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Point, Quaternion
from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from action_msgs.msg import GoalStatus


class ExperimentState(Enum):
    IDLE = "IDLE"
    NAVIGATING_TO_P1 = "NAVIGATING_TO_P1"
    SETTLING_AT_P1 = "SETTLING_AT_P1"
    WAITING_FOR_DECISION = "WAITING_FOR_DECISION"
    VALIDATING_INPUT = "VALIDATING_INPUT"
    NAVIGATING_BRANCH = "NAVIGATING_BRANCH"
    RETURNING_TO_START = "RETURNING_TO_START"
    TRIAL_COMPLETE = "TRIAL_COMPLETE"
    TRIAL_FAILED = "TRIAL_FAILED"
    ABORTED = "ABORTED"
    # Multi-decision-per-trial states (2026-09-11, six-corner maze): a
    # generalization of NAVIGATING_TO_P1/SETTLING_AT_P1/NAVIGATING_BRANCH
    # for a maze with a SEQUENCE of decision points instead of exactly one.
    # WAITING_FOR_DECISION and VALIDATING_INPUT are reused as-is -- they
    # were already mode-agnostic (neither one cares which corner). See
    # handle_multi_decision()'s docstring for the retry-on-wrong flow this
    # set of states supports.
    NAVIGATING_TO_DECISION_POINT = "NAVIGATING_TO_DECISION_POINT"
    SETTLING_AT_DECISION_POINT = "SETTLING_AT_DECISION_POINT"
    NAVIGATING_WRONG_BRANCH = "NAVIGATING_WRONG_BRANCH"
    NAVIGATING_TO_GOAL = "NAVIGATING_TO_GOAL"
    # Re-centering state (2026-09-21, six-corner wrong-turn investigation):
    # entered only when correcting a wrong turn AT THE LAST CORNER before
    # dispatching to GOAL. See recenter_before_goal()'s docstring for the
    # concrete Nav2 failure this exists to avoid.
    RECENTERING_BEFORE_GOAL = "RECENTERING_BEFORE_GOAL"
    # Inter-hop settle state for the multi-hop HOME reset (2026-09-21,
    # reset-reliability investigation). See return_to_start()'s docstring
    # for why a single long-distance goal was replaced with a chain of
    # short corner-to-corner hops.
    SETTLING_DURING_RETURN = "SETTLING_DURING_RETURN"
    # Proactive localization-safety state (2026-09-15, six-corner
    # reliability investigation): entered when AMCL covariance climbs past
    # a threshold WHILE ACTIVELY NAVIGATING, instead of letting Nav2 grind
    # through recoveries until it eventually wedges. See
    # trigger_localization_recovery()'s docstring for why this exists --
    # both this maze's and large_maze_map's own investigations found that
    # once covariance reaches the "total loss" range (~18-23), the system
    # does not self-recover and every subsequent attempt (including trying
    # to navigate back to START) fails identically.
    LOCALIZATION_RECOVERY = "LOCALIZATION_RECOVERY"


class ExperimentCoordinator(Node):
    # States where a NavigateToPose goal is actually in flight -- i.e.
    # where cancel-and-later-resume makes sense. Excludes the SETTLING_*/
    # WAITING_FOR_DECISION/VALIDATING_INPUT states (nothing navigating to
    # cancel) and LOCALIZATION_RECOVERY itself (so the covariance check in
    # amcl_pose_callback can't re-trigger while already recovering).
    NAVIGATING_STATES = frozenset([
        ExperimentState.NAVIGATING_TO_P1,
        ExperimentState.NAVIGATING_BRANCH,
        ExperimentState.RETURNING_TO_START,
        ExperimentState.NAVIGATING_TO_DECISION_POINT,
        ExperimentState.NAVIGATING_WRONG_BRANCH,
        ExperimentState.NAVIGATING_TO_GOAL,
        ExperimentState.RECENTERING_BEFORE_GOAL,
    ])

    def __init__(self):
        super().__init__('experiment_coordinator')

        # Declare parameters
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('log_dir', 'logs')
        self.declare_parameter('participant_id', 'TEST_SUBJECT_01')
        self.declare_parameter('session_id', 'SESSION_01')
        self.declare_parameter('decision_timeout_sec', 15.0)
        self.declare_parameter('settling_time_sec', 1.0)
        self.declare_parameter('settling_vel_threshold', 0.03)
        self.declare_parameter('confidence_threshold', 0.65)
        self.declare_parameter('nav_action_name', 'navigate_to_pose')
        self.declare_parameter('decision_topic', '/bci_decision')
        self.declare_parameter('control_cmd_topic', '/experiment/cmd')
        self.declare_parameter('state_topic', '/experiment/state')
        self.declare_parameter('odom_topic', '/mobile_base_controller/odom')
        self.declare_parameter('costmap_topic', '/global_costmap/costmap')
        # Phase 10 trial-log schema (see original plan Sec. 5, Phase 10):
        # static identity fields, recorded on every row so a log file is
        # self-describing without needing to cross-reference launch args.
        self.declare_parameter('mask_yaml_file', '')
        self.declare_parameter('map_version', 'UNSPECIFIED')
        self.declare_parameter('coordinator_software_version', 'v1.0')
        self.declare_parameter('classifier_model_version', 'KEYBOARD_OR_MOCK_BCI')
        self.declare_parameter('decision_point_name', 'P1')
        self.declare_parameter('localization_warning_threshold', 5.0)
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        # Proactive localization-safety recovery (2026-09-15). Deliberately
        # a HIGHER bar than localization_warning_threshold (5.0, pure
        # logging) -- this one takes real action, so it's set close to but
        # under the empirically-observed "total loss" range (~18-23) this
        # project has hit repeatedly, to intervene before that point, not
        # at the first sign of any elevated covariance.
        self.declare_parameter('localization_pause_threshold', 15.0)
        self.declare_parameter('max_localization_recovery_attempts', 2)
        self.declare_parameter('localization_recovery_settle_sec', 4.0)
        self.declare_parameter('relocalization_service_name', '/reinitialize_global_localization')
        # Safety ceiling for any single in-flight Nav2 goal (2026-09-21,
        # reset-reliability investigation). Found live: a HOME reset (one
        # long-distance NavigateToPose spanning the whole maze in reverse)
        # can enter a SILENT STALL distinct from a normal ABORTED failure
        # -- the robot physically stops moving (confirmed via odometry,
        # near-zero delta) and AMCL correctly stops publishing (nothing to
        # update on), while controller_server keeps logging "Passing new
        # path to controller" every second as if it's still working. Nav2
        # never raises a hard error for this; without an external
        # safeguard it would hang forever, needing a manual CANCEL (as
        # found live -- confirmed stuck for 5+ minutes at the same pose
        # before being cancelled by hand). Default (300s) is well above
        # every legitimate leg observed so far (longest confirmed healthy
        # leg: C1_WRONG's full-length dead-end stub at ~136s) so it won't
        # false-positive on real navigation, but bounds how long a
        # genuinely stuck leg can run before self-terminating into a
        # clean ABORTED instead of an indefinite silent hang.
        self.declare_parameter('nav_goal_timeout_sec', 300.0)
        # Keepout gate (2026-09-23). Found during the hardware-topology
        # rehearsal: with experiment.launch.py's defaults, the filter mask
        # server failed to load its yaml and died at configure -- and Nav2
        # happily drove the whole leg with NO keepout (the costmaps just
        # log "Filter mask was not received" every 2 s and plan as if the
        # corridor didn't exist). Nothing refused to start. The corridor
        # IS the safety property under test, so START is now refused until
        # a mask has actually been received on keepout_mask_topic (and, if
        # mask_yaml_file is given, matches its resolution/origin). Only
        # disable for a deliberate no-keepout experiment.
        self.declare_parameter('require_keepout', True)
        self.declare_parameter('keepout_mask_topic', '/keepout_filter_mask')
        # Hardware localization stop (2026-11-08, real-robot G5 trial 2): our
        # AMCL jumped ~0.6 m one second after a leg began and the robot drove
        # ~9 s on the bad estimate, because localization_pause_threshold
        # (cov_xx > 15 m^2, sd ~3.9 m) only catches total loss. When > 0,
        # any AMCL x/y std dev above hw_abort_std_m, or yaw std dev above
        # hw_abort_yaw_std_deg, while a goal is in flight cancels the goal and
        # ABORTS the trial -- no global relocalization (on the real robot that
        # can make things worse). Normal maxima seen today: 0.27 m, 16 deg.
        self.declare_parameter('hw_abort_std_m', 0.0)
        # Return hops arrive facing the direction of travel (2026-11-08, real
        # robot): arriving with the FORWARD-maze heading made every next return
        # hop start with a ~180 deg turn on the spot, where left and right
        # score equally and DWB dithered for 25 s at C4 until the progress
        # checker failed. Off by default (sim reliability sweep used the old way).
        self.declare_parameter('return_face_travel', False)
        self.declare_parameter('hw_abort_yaw_std_deg', 0.0)
        # Wrong-turn back-out (2026-11-09, real robot, G6 keyboard trial 2):
        # after reaching <corner>_WRONG, drive back to the corner's own pose
        # (facing the original approach heading) before reopening the
        # decision window. Without it the retry was asked from inside the
        # dead end facing the wall, and a repeated wrong answer re-sent the
        # same dead-end goal, so the robot didn't move at all (no feedback).
        self.declare_parameter('wrong_turn_back_out', False)
        # Log robot_start_pose from the live map->base_footprint TF instead
        # of the last pose message (the slam_toolbox localizer only publishes
        # after motion, so that message can be from mid-turn: G6 trial 1
        # logged heading 21 deg at START, real heading -150 deg).
        self.declare_parameter('pose_from_tf', False)
        # Turn in place before the first return hop (2026-11-19, real robot):
        # leaving GOAL needs a ~180 deg turn, and the controller turned while
        # creeping forward in an arc; the G5 recording put the robot centre
        # 0.27 m from the boundary there (base edge at the tape line). With
        # this on, a Nav2 Spin (pure rotation) faces the first hop first.
        self.declare_parameter('return_spin_first', False)
        # Departure gate (2026-11-20, real robot): before every trial or return
        # leg the guard's clutter-robust alignment (published on alignment_topic)
        # must be good over the last departure_window_sec; otherwise the goal is
        # held up to departure_hold_sec, then the trial aborts with the reason.
        # '' disables (simulation).
        self.declare_parameter('alignment_topic', '')
        self.declare_parameter('departure_min_alignment', 60.0)
        self.declare_parameter('departure_window_sec', 2.0)
        self.declare_parameter('departure_hold_sec', 10.0)
        # PAUSE (2026-11-20): a short Wi-Fi gap (4.2 s with no robot data) made the guard
        # cancel whole trials. On PAUSE the current leg is stopped and re-sent through the
        # departure gate, which waits up to pause_hold_sec for trusted localization.
        self.declare_parameter('pause_hold_sec', 15.0)
        # Pause after a turn in place so the localizer settles before driving.
        self.declare_parameter('spin_settle_sec', 1.0)
        # Back up into START (2026-11-21, real robot): driving forward from C1 to START
        # faces the net (90% clutter), and the 180 deg turn on the X then let the
        # localizer make a 0.26 m / 21 deg wrong correction (session 234531, round 1).
        # With this on, the last hop turns to the START heading (facing C1) where it
        # is and backs straight into START, so the laser keeps the corridor view
        # and no turn is needed on the X. Off by default (simulation).
        self.declare_parameter('return_backup_last', False)
        self.declare_parameter('return_backup_speed', 0.12)          # m/s
        self.declare_parameter('return_backup_max_m', 7.0)           # longer -> drive the old way
        self.declare_parameter('return_backup_max_side_m', 0.5)      # off the START line -> old way
        self.declare_parameter('return_backup_heading_tol_deg', 4.0)  # turn first if off by more
        # The reverse is steered by the coordinator itself (2026-11-21, first live try): Nav2's
        # BackUp drives blind straight, the base veered 9 deg / 0.41 m sideways in 2 m on the mat
        # and Nav2 stopped it at the keepout ("Collision Ahead"). Steered: 10 Hz on the map pose,
        # back toward the START line; stops if it gets return_backup_abort_side_m off the line.
        self.declare_parameter('return_backup_abort_side_m', 0.35)
        # Automatic recovery (2026-11-21): after a bad localizer jump at GOAL the robot was held
        # still at C6 and the trial cancelled; a search around the estimate (relocalize_here.py)
        # then found the true pose at 90% and the robot drove home perfectly. With this on, a
        # goal held by the gate (or a PAUSE) with alignment below auto_relocalize_below runs that
        # search (robot still) and re-seeds only on a clear, unambiguous match, then goes on.
        self.declare_parameter('auto_relocalize', False)
        self.declare_parameter('auto_relocalize_cmd', '')
        self.declare_parameter('auto_relocalize_below', 55.0)
        self.declare_parameter('auto_relocalize_max_per_trial', 2)
        self.declare_parameter('auto_relocalize_timeout_sec', 120.0)

        # Retrieve parameters
        self.waypoints_file = self.get_parameter('waypoints_file').get_parameter_value().string_value
        self.log_dir = self.get_parameter('log_dir').get_parameter_value().string_value
        self.participant_id = self.get_parameter('participant_id').get_parameter_value().string_value
        self.session_id = self.get_parameter('session_id').get_parameter_value().string_value
        self.decision_timeout_sec = self.get_parameter('decision_timeout_sec').get_parameter_value().double_value
        self.settling_time_sec = self.get_parameter('settling_time_sec').get_parameter_value().double_value
        self.settling_vel_threshold = self.get_parameter('settling_vel_threshold').get_parameter_value().double_value
        self.confidence_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.nav_action_name = self.get_parameter('nav_action_name').get_parameter_value().string_value
        self.decision_topic = self.get_parameter('decision_topic').get_parameter_value().string_value
        self.control_cmd_topic = self.get_parameter('control_cmd_topic').get_parameter_value().string_value
        self.state_topic = self.get_parameter('state_topic').get_parameter_value().string_value
        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.costmap_topic = self.get_parameter('costmap_topic').get_parameter_value().string_value
        self.mask_yaml_file = self.get_parameter('mask_yaml_file').get_parameter_value().string_value
        self.map_version = self.get_parameter('map_version').get_parameter_value().string_value
        self.coordinator_software_version = self.get_parameter('coordinator_software_version').get_parameter_value().string_value
        self.classifier_model_version = self.get_parameter('classifier_model_version').get_parameter_value().string_value
        self.decision_point_name = self.get_parameter('decision_point_name').get_parameter_value().string_value
        self.localization_warning_threshold = self.get_parameter('localization_warning_threshold').get_parameter_value().double_value
        self.amcl_pose_topic = self.get_parameter('amcl_pose_topic').get_parameter_value().string_value
        self.localization_pause_threshold = self.get_parameter('localization_pause_threshold').get_parameter_value().double_value
        self.hw_abort_std_m = float(self.get_parameter('hw_abort_std_m').value)
        self.return_face_travel = bool(self.get_parameter('return_face_travel').value)
        self.wrong_turn_back_out = bool(self.get_parameter('wrong_turn_back_out').value)
        self.pose_from_tf = bool(self.get_parameter('pose_from_tf').value)
        self.return_spin_first = bool(self.get_parameter('return_spin_first').value)
        self.alignment_topic = str(self.get_parameter('alignment_topic').value)
        self.departure_min_alignment = float(self.get_parameter('departure_min_alignment').value)
        self.departure_window_sec = float(self.get_parameter('departure_window_sec').value)
        self.departure_hold_sec = float(self.get_parameter('departure_hold_sec').value)
        self.pause_hold_sec = float(self.get_parameter('pause_hold_sec').value)
        self._spin_active = False
        self.trial_pause_count = 0
        self.trial_relocalize_count = 0
        self.spin_settle_sec = float(self.get_parameter('spin_settle_sec').value)
        self.return_backup_last = bool(self.get_parameter('return_backup_last').value)
        self.return_backup_speed = float(self.get_parameter('return_backup_speed').value)
        self.return_backup_max_m = float(self.get_parameter('return_backup_max_m').value)
        self.return_backup_max_side_m = float(self.get_parameter('return_backup_max_side_m').value)
        self.return_backup_heading_tol_deg = float(self.get_parameter('return_backup_heading_tol_deg').value)
        self._backup_active = False
        self._backup_skip = False
        self.return_backup_abort_side_m = float(self.get_parameter('return_backup_abort_side_m').value)
        self._rev = None
        self._cmd_pub = None
        self.auto_relocalize = bool(self.get_parameter('auto_relocalize').value)
        self.auto_relocalize_cmd = str(self.get_parameter('auto_relocalize_cmd').value)
        self.auto_relocalize_below = float(self.get_parameter('auto_relocalize_below').value)
        self.auto_relocalize_max_per_trial = int(self.get_parameter('auto_relocalize_max_per_trial').value)
        self.auto_relocalize_timeout_sec = float(self.get_parameter('auto_relocalize_timeout_sec').value)
        self._reloc = None
        self.trial_relocalize_count = 0
        self._align = deque()
        self._held_goal = None
        self.tf_buffer = None
        if self.pose_from_tf:
            from tf2_ros import Buffer, TransformListener
            self.tf_buffer = Buffer()
            self._tf_listener = TransformListener(self.tf_buffer, self)
        self.hw_abort_yaw_std_deg = float(self.get_parameter('hw_abort_yaw_std_deg').value)
        self.max_localization_recovery_attempts = self.get_parameter('max_localization_recovery_attempts').get_parameter_value().integer_value
        self.localization_recovery_settle_sec = self.get_parameter('localization_recovery_settle_sec').get_parameter_value().double_value
        self.relocalization_service_name = self.get_parameter('relocalization_service_name').get_parameter_value().string_value
        self.nav_goal_timeout_sec = self.get_parameter('nav_goal_timeout_sec').get_parameter_value().double_value
        self.require_keepout = self.get_parameter('require_keepout').get_parameter_value().bool_value
        self.keepout_mask_topic = self.get_parameter('keepout_mask_topic').get_parameter_value().string_value
        self.keepout_mask_msg_info = None  # set by keepout_mask_callback
        # Derived identity fields: the actual file basenames loaded, rather
        # than a separately-settable (and therefore driftable) param.
        self.waypoint_set_version = os.path.basename(self.waypoints_file) if self.waypoints_file else 'UNSPECIFIED'
        self.mask_version = os.path.basename(self.mask_yaml_file) if self.mask_yaml_file else 'UNSPECIFIED'

        self.callback_group = ReentrantCallbackGroup()

        # State management
        self.state = ExperimentState.IDLE
        self.trial_count = 0
        self.current_trial_id = 0
        self.trial_start_time = 0.0
        self.p1_reach_time = 0.0
        self.decision_window_start_time = 0.0
        self.decision_received_time = 0.0
        self.selected_direction = "NONE"
        self.decision_confidence = 0.0
        self.trial_log_records = []
        self.current_robot_pose = None
        self.current_linear_speed = 0.0
        self.current_angular_speed = 0.0
        self.settling_start_time = 0.0

        # Phase 10 per-trial tracking (reset in start_new_trial(); the
        # AMCL/covariance fields below persist across trials since they
        # reflect live robot state, not trial-scoped accumulators).
        self.robot_start_pose_str = "N/A"
        self.target_direction = "N/A"
        self.cancel_event = "NONE"
        self._trial_active = False   # True from START until the trial's result row is written
        self.branch_goal_sent_time = 0.0
        self.branch_goal_result_time = 0.0
        self.trial_min_clearance_m = float('inf')
        self.trial_max_covariance = 0.0
        self.trial_max_recoveries = 0
        self.latest_amcl_pose = None
        self.latest_amcl_covariance_xx = 0.0

        # Proactive localization-recovery tracking (2026-09-15). Reset
        # per-trial in start_new_trial(). last_nav_* is updated by every
        # send_nav_goal() call regardless of mode/state, so recovery can
        # resume whatever was in flight without each dispatch method
        # needing its own resume logic.
        self.recovery_attempts = 0
        self.trial_recovery_count = 0
        self.pre_recovery_state = None
        self.recovery_start_time = 0.0
        self.last_nav_target_pose = None
        self.last_nav_goal_name = None
        # Silent-stall safeguard (2026-09-21) -- see nav_goal_timeout_sec's
        # declare_parameter docstring for why this exists. Stamped fresh
        # on every send_nav_goal() call; checked in update_state_machine().
        self.nav_goal_dispatch_time = 0.0
        # Multi-hop HOME reset (2026-09-21) -- see return_to_start()'s
        # docstring. return_route holds the ordered list of waypoint
        # names for the current reset; return_route_index tracks which
        # hop is currently in flight or being settled after.
        self.return_route: list = []
        self.return_route_index = 0
        self._relocalize_client = self.create_client(
            Empty, self.relocalization_service_name, callback_group=self.callback_group
        )

        # Multi-decision-per-trial support (six-corner maze, 2026-09-11).
        # multi_decision_mode is set in load_waypoints() based on whether
        # the waypoints file declares a corner_sequence -- absent, this
        # coordinator behaves exactly as it did before this feature existed
        # (single P1/GOAL_LEFT/GOAL_RIGHT decision), so large_maze_map and
        # maze_map need no changes at all.
        self.multi_decision_mode = False
        self.corner_sequence: list = []
        self.turn_directions: Dict[str, str] = {}
        self.current_corner_index = 0
        self.attempt_number = 1

        # Waypoints storage
        self.waypoints: Dict[str, Dict[str, float]] = {}
        self.load_waypoints()

        # Boundary-clearance map, used for minimum_boundary_clearance_m
        self.load_clearance_map()

        # Setup CSV logger
        self.init_logger()

        # Action client for Nav2
        self._nav_client = ActionClient(self, NavigateToPose, self.nav_action_name, callback_group=self.callback_group)
        self.spin_action_name = (self.nav_action_name.rsplit('/', 1)[0] + '/spin') if '/' in self.nav_action_name else 'spin'
        self._spin_client = ActionClient(self, Spin, self.spin_action_name, callback_group=self.callback_group)
        self.backup_action_name = self.spin_action_name.rsplit('spin', 1)[0] + 'backup'
        self._backup_client = ActionClient(self, BackUp, self.backup_action_name, callback_group=self.callback_group)
        self._current_goal_handle = None
        # Bumped on every new dispatch AND on every deliberate cancel (see
        # cancel_active_nav_goal) so nav_goal_response_callback/
        # nav_result_callback can recognize a callback for a
        # cancelled/superseded goal as stale and ignore it, however late it
        # arrives -- send_goal_async/cancel_goal_async are async, so a
        # goal's eventual result can otherwise land after
        # trigger_localization_recovery has already cancelled it and moved
        # on, incorrectly aborting whatever the NEW goal is doing (or, for
        # the pre-existing operator-CANCEL path, double-logging the trial).
        self._nav_goal_generation = 0

        # Subscriptions
        self.sub_decision = self.create_subscription(
            String, self.decision_topic, self.decision_callback, 10, callback_group=self.callback_group
        )
        self.sub_control = self.create_subscription(
            String, self.control_cmd_topic, self.control_cmd_callback, 10, callback_group=self.callback_group
        )
        self.sub_odom = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10, callback_group=self.callback_group
        )
        self.sub_amcl_pose = self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_pose_topic, self.amcl_pose_callback, 10, callback_group=self.callback_group
        )
        if self.alignment_topic:
            self.create_subscription(Float32, self.alignment_topic, self.alignment_callback, 10,
                                     callback_group=self.callback_group)
        # map_server publishes the mask once, latched (transient local):
        # match that QoS or a late-joining coordinator never sees it.
        self.sub_keepout_mask = self.create_subscription(
            OccupancyGrid, self.keepout_mask_topic, self.keepout_mask_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self.callback_group
        )

        # Publisher for coordinator status (for GUI / logging)
        self.pub_state = self.create_publisher(String, self.state_topic, 10)

        # Timer loop for state machine update (10 Hz)
        self.timer = self.create_timer(0.1, self.update_state_machine, callback_group=self.callback_group)

        self.get_logger().info(
            f"=== Experiment Coordinator Initialized ===\n"
            f"  Participant: {self.participant_id} | Session: {self.session_id}\n"
            f"  Nav Action: {self.nav_action_name}\n"
            f"  Decision Topic: {self.decision_topic}\n"
            f"  Control Topic: {self.control_cmd_topic} (Send 'START', 'LEFT', 'RIGHT', 'CANCEL')\n"
            f"  State: {self.state.value}"
        )

    def load_waypoints(self):
        """Loads waypoint poses from YAML file or sets default corridor layout."""
        if self.waypoints_file and os.path.exists(self.waypoints_file):
            try:
                with open(self.waypoints_file, 'r') as f:
                    data = yaml.safe_load(f)
                    self.waypoints = data.get('waypoints', {})
                # Multi-decision maze (six-corner, 2026-09-11): a
                # corner_sequence key in the waypoints file switches the
                # coordinator into sequential-decision mode -- see
                # ExperimentState's multi-decision states and
                # handle_multi_decision(). Absent (every waypoints file
                # this project used before this feature), behavior is
                # identical to before.
                self.corner_sequence = data.get('corner_sequence', [])
                self.turn_directions = data.get('turn_directions', {})
                self.multi_decision_mode = bool(self.corner_sequence)
                self.get_logger().info(
                    f"Loaded {len(self.waypoints)} waypoints from {self.waypoints_file}"
                    + (f" -- multi-decision mode, {len(self.corner_sequence)} corners: {self.corner_sequence}"
                       if self.multi_decision_mode else "")
                )
                return
            except Exception as e:
                self.get_logger().warn(f"Failed to load waypoints file {self.waypoints_file}: {e}")

        # Fallback default waypoints for standard T-junction maze
        self.waypoints = {
            'START': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'P1': {'x': 2.0, 'y': 0.0, 'yaw': 0.0},
            'GOAL_LEFT': {'x': 2.0, 'y': 1.5, 'yaw': 1.5708},
            'GOAL_RIGHT': {'x': 2.0, 'y': -1.5, 'yaw': -1.5708}
        }
        self.get_logger().info("Using default corridor waypoints: START=(0,0), P1=(2.0,0), LEFT=(2,1.5), RIGHT=(2,-1.5)")

    def load_clearance_map(self):
        """Precomputes distance-to-nearest-true-lethal-cell for every
        non-lethal pixel in the keepout mask, used to compute
        minimum_boundary_clearance_m per trial (Phase 10 schema).

        Mirrors the ClearanceMap approach from
        container_setup/phase7_supervised_trials.py earlier this project:
        a distance transform gives an O(1) live lookup per AMCL pose sample
        instead of re-querying a costmap topic on every callback. Distance
        is measured to the mask's true hard boundary (pixel value == 0,
        i.e. fully lethal per bake_inflation_gradient's convention -- see
        mask_generator.py), not to the start of the soft inflation
        gradient, since "clearance to the actual keepout line" is the
        safety-relevant quantity here.
        """
        self.clearance_map = None
        self.clearance_map_res = None
        self.clearance_map_origin = None
        if not self.mask_yaml_file or not os.path.exists(self.mask_yaml_file):
            self.get_logger().warn(
                "No mask_yaml_file provided/found; minimum_boundary_clearance_m will log as N/A."
            )
            return
        try:
            import numpy as np
            from PIL import Image
            from scipy.ndimage import distance_transform_edt

            with open(self.mask_yaml_file, 'r') as f:
                mask_meta = yaml.safe_load(f)
            mask_dir = os.path.dirname(self.mask_yaml_file)
            mask_img_path = os.path.join(mask_dir, mask_meta['image'])
            arr = np.array(Image.open(mask_img_path).convert('L'))

            dist_px = distance_transform_edt(arr > 0)
            self.clearance_map = dist_px * float(mask_meta['resolution'])
            self.clearance_map_res = float(mask_meta['resolution'])
            self.clearance_map_origin = mask_meta['origin']
            self.get_logger().info(f"Loaded boundary-clearance map from {mask_img_path}")
        except Exception as e:
            self.get_logger().warn(f"Failed to build boundary-clearance map: {e}")
            self.clearance_map = None

    def clearance_at(self, x: float, y: float) -> Optional[float]:
        """Looks up precomputed clearance-to-keepout-boundary (meters) at a
        map-frame (x, y). Returns None if the clearance map isn't loaded or
        the point falls outside it."""
        if self.clearance_map is None:
            return None
        ox, oy = self.clearance_map_origin[0], self.clearance_map_origin[1]
        res = self.clearance_map_res
        h, w = self.clearance_map.shape
        col = int((x - ox) / res)
        row = int(h - 1 - ((y - oy) / res))
        if 0 <= row < h and 0 <= col < w:
            return float(self.clearance_map[row, col])
        return None

    def init_logger(self):
        """Prepares the CSV trial log directory and header."""
        os.makedirs(self.log_dir, exist_ok=True)
        timestamp_str = time.strftime("%Y%m%d_%H%M%S")
        self.log_csv_file = os.path.join(self.log_dir, f"trial_log_{self.session_id}_{timestamp_str}.csv")
        # Full Phase 10 trial-log schema (original plan Sec. 5, Phase 10),
        # mapped onto this project's field names where they already existed
        # under a different name (e.g. plan's "decision_time" ==
        # decision_received_time, already tracked since Phase 8/9):
        #   session_id, participant_id, trial_id            -> unchanged
        #   map_version, mask_version, waypoint_set_version,
        #   coordinator_software_commit, classifier_model_version
        #                                                    -> static identity fields, Sec 6
        #   robot_start_pose, decision_point, target_direction,
        #   selected_direction, confidence                   -> per-trial decision fields
        #   stimulus_onset_time, decision_time (=decision_received_time),
        #   nav_goal_sent_time, nav_goal_result_time          -> timing
        #   nav_result, cancel_or_estop_event                 -> outcome
        #   minimum_boundary_clearance, localization_warning,
        #   obstacle_event                                    -> safety metrics
        #   operator_notes (=notes)                           -> free text
        self.log_headers = [
            "session_id", "participant_id", "trial_id", "state",
            "map_version", "mask_version", "waypoint_set_version",
            "coordinator_software_commit", "classifier_model_version",
            "robot_start_pose", "decision_point", "target_direction",
            "selected_direction", "decision_confidence",
            "trial_start_time", "p1_reached_time", "stimulus_onset_time",
            "decision_received_time", "decision_latency_sec",
            "nav_goal_sent_time", "nav_goal_result_time",
            "total_trial_duration_sec", "nav_result", "cancel_or_estop_event",
            "minimum_boundary_clearance_m", "localization_warning",
            "obstacle_event", "notes"
        ]
        if self.multi_decision_mode:
            # Multi-decision maze: one CSV row per decision (per corner
            # attempt), not per whole trial -- trial_id groups every row of
            # one full START-to-GOAL run, decision_point already carries
            # which corner (reused as-is), and attempt_number distinguishes
            # a retry after a wrong turn from the original attempt at that
            # same corner. This is the one schema change from the
            # single-decision Phase 10 design; see the handoff report this
            # was flagged in before implementation, not a silent change.
            self.log_headers.insert(3, "attempt_number")
        with open(self.log_csv_file, mode='w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(self.log_headers)
        self.get_logger().info(f"Initialized trial log at: {self.log_csv_file}")

    def log_trial_result(self, nav_result: str, notes: str = ""):
        """Writes current trial metrics to the CSV file (full Phase 10 schema)."""
        now = time.time()
        decision_latency = (self.decision_received_time - self.decision_window_start_time) if self.decision_received_time > 0 else -1.0
        total_duration = (now - self.trial_start_time) if self.trial_start_time > 0 else 0.0

        min_clearance_str = (
            f"{self.trial_min_clearance_m:.3f}" if self.trial_min_clearance_m != float('inf') else "N/A"
        )
        localization_warning = (
            f"YES(max_cov_xx={self.trial_max_covariance:.3f})"
            if self.trial_max_covariance > self.localization_warning_threshold
            else "NO"
        )
        obstacle_event = (
            f"YES(recoveries={self.trial_max_recoveries})" if self.trial_max_recoveries > 0 else "NO"
        )
        if self.trial_recovery_count > 0:
            notes = f"{notes} [localization recovery triggered x{self.trial_recovery_count}]".strip()
        # Who made this decision (EEG decoder vs keyboard operator), for the
        # participant results: the operator answers after the 3-wrong handover.
        if nav_result in ('SUCCESS', 'WRONG_TURN') and getattr(self, 'decision_source', '') \
                and not notes.startswith('Reached final GOAL'):
            notes = f"{notes} [decided by {self.decision_source}]"


        row = [
            self.session_id, self.participant_id, self.current_trial_id, self.state.value,
            self.map_version, self.mask_version, self.waypoint_set_version,
            self.coordinator_software_version, self.classifier_model_version,
            self.robot_start_pose_str, self.decision_point_name, self.target_direction,
            self.selected_direction, f"{self.decision_confidence:.2f}",
            f"{self.trial_start_time:.3f}", f"{self.p1_reach_time:.3f}",
            f"{self.decision_window_start_time:.3f}" if self.decision_window_start_time > 0 else "0.000",
            f"{self.decision_received_time:.3f}", f"{decision_latency:.3f}",
            f"{self.branch_goal_sent_time:.3f}" if self.branch_goal_sent_time > 0 else "0.000",
            f"{self.branch_goal_result_time:.3f}" if self.branch_goal_result_time > 0 else "0.000",
            f"{total_duration:.3f}", nav_result, self.cancel_event,
            min_clearance_str, localization_warning, obstacle_event, notes
        ]
        if self.multi_decision_mode:
            row.insert(3, self.attempt_number)
        try:
            with open(self.log_csv_file, mode='a', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(row)
            self.get_logger().info(f"Logged trial {self.current_trial_id} outcome: {nav_result} ({notes})")
        except Exception as e:
            self.get_logger().error(f"Failed to write to log file: {e}")

    def set_state(self, new_state: ExperimentState, reason: str = ""):
        """State transition handler with logging."""
        prev = self.state
        self.state = new_state
        if new_state in (ExperimentState.TRIAL_COMPLETE, ExperimentState.TRIAL_FAILED):
            self._trial_active = False
        msg = f"Transition: {prev.value} -> {new_state.value}"
        if reason:
            msg += f" (Reason: {reason})"
        self.get_logger().info(msg)

        # Publish state string
        state_msg = String()
        state_msg.data = f"{self.state.value}:{self.current_trial_id}:{self.selected_direction}"
        self.pub_state.publish(state_msg)

    def odom_callback(self, msg: Odometry):
        """Tracks current robot velocity and pose."""
        self.current_robot_pose = msg.pose.pose
        self.current_linear_speed = math.sqrt(msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)
        self.current_angular_speed = abs(msg.twist.twist.angular.z)

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        """Tracks map-frame localization for the Phase 10 trial-log fields:
        robot_start_pose, minimum_boundary_clearance_m, localization_warning.
        Deliberately uses AMCL's own pose (map frame), not odometry (odom
        frame, drifts and doesn't align with the keepout mask's coordinates)."""
        self.latest_amcl_pose = msg.pose.pose
        cov_xx = msg.pose.covariance[0]
        self.latest_amcl_covariance_xx = cov_xx

        if self.state == ExperimentState.IDLE:
            return  # only track min-clearance/max-covariance during an active trial

        if cov_xx > self.trial_max_covariance:
            self.trial_max_covariance = cov_xx

        clearance = self.clearance_at(msg.pose.pose.position.x, msg.pose.pose.position.y)
        if clearance is not None and clearance < self.trial_min_clearance_m:
            self.trial_min_clearance_m = clearance

        # Proactive localization-safety trigger (2026-09-15) -- see
        # trigger_localization_recovery()'s docstring. Only while a nav
        # goal is actually in flight: SETTLING_*/WAITING_FOR_DECISION/
        # VALIDATING_INPUT have nothing to cancel or resume, and
        # LOCALIZATION_RECOVERY itself is excluded so this can't re-fire
        # while already recovering.
        if self.state in self.NAVIGATING_STATES and self.hw_abort_std_m > 0:
            c = msg.pose.covariance
            sxy = math.sqrt(max(c[0], c[7], 0.0))
            syaw = math.degrees(math.sqrt(max(c[35], 0.0)))
            if sxy > self.hw_abort_std_m or (self.hw_abort_yaw_std_deg > 0 and syaw > self.hw_abort_yaw_std_deg):
                self.get_logger().error(
                    f"HARDWARE LOCALIZATION STOP: AMCL std dev {sxy:.2f} m / {syaw:.1f} deg exceeds "
                    f"{self.hw_abort_std_m:.2f} m / {self.hw_abort_yaw_std_deg:.1f} deg -- cancelling goal, aborting trial")
                self.cancel_event = "HW_LOCALIZATION_STOP"
                self.abort_current_trial(
                    reason=f"Hardware localization stop: std {sxy:.2f} m / {syaw:.1f} deg")
                return
        if (self.state in self.NAVIGATING_STATES
                and cov_xx > self.localization_pause_threshold):
            self.trigger_localization_recovery()

    def keepout_mask_callback(self, msg: OccupancyGrid):
        info = msg.info
        self.keepout_mask_msg_info = {
            'width': info.width, 'height': info.height,
            'resolution': info.resolution,
            'origin': (info.origin.position.x, info.origin.position.y),
        }
        self.get_logger().info(
            f"Keepout mask received on {self.keepout_mask_topic}: {info.width}x{info.height} "
            f"@ {info.resolution:.3f} m, origin ({info.origin.position.x:.3f}, {info.origin.position.y:.3f})"
        )

    def keepout_gate_ok(self) -> bool:
        """True if a trial may start -- see require_keepout's declaration."""
        if not self.require_keepout:
            self.get_logger().warn("require_keepout is False: starting WITHOUT verifying the keepout mask.")
            return True
        m = self.keepout_mask_msg_info
        if m is None:
            self.get_logger().error(
                f"START REFUSED: no keepout mask has been received on {self.keepout_mask_topic}. "
                "Nav2 would drive with no corridor. Check that filter_mask_server and "
                "costmap_filter_info_server are active (experiment.launch.py output)."
            )
            return False
        if self.mask_yaml_file and os.path.exists(self.mask_yaml_file):
            try:
                with open(self.mask_yaml_file) as f:
                    y = yaml.safe_load(f) or {}
                res = float(y.get('resolution', m['resolution']))
                ox, oy = (float(v) for v in y.get('origin', m['origin'])[:2])
                if (abs(res - m['resolution']) > 1e-4 or abs(ox - m['origin'][0]) > 1e-3
                        or abs(oy - m['origin'][1]) > 1e-3):
                    self.get_logger().error(
                        f"START REFUSED: the served keepout mask ({m['resolution']:.3f} m, origin "
                        f"{m['origin'][0]:.3f},{m['origin'][1]:.3f}) does not match mask_yaml_file "
                        f"{self.mask_yaml_file} ({res:.3f} m, origin {ox:.3f},{oy:.3f}). "
                        "Two different masks are in play."
                    )
                    return False
            except Exception as e:
                self.get_logger().warn(f"Could not cross-check mask_yaml_file ({e}); mask was received, continuing.")
        return True

    def control_cmd_callback(self, msg: String):
        """Processes manual operator commands (START, LEFT, RIGHT, CANCEL, RESET)."""
        cmd = msg.data.strip().upper()
        self.get_logger().info(f"Received operator command: '{cmd}' in state {self.state.value}")

        if cmd == "START":
            if self.state in [ExperimentState.IDLE, ExperimentState.TRIAL_COMPLETE, ExperimentState.TRIAL_FAILED, ExperimentState.ABORTED]:
                if not self.keepout_gate_ok():
                    return
                self.start_new_trial()
            else:
                self.get_logger().warn(f"Cannot start trial from state {self.state.value}")

        elif cmd in ["CANCEL", "ABORT", "STOP"]:
            if self.state not in [ExperimentState.IDLE, ExperimentState.TRIAL_COMPLETE,
                                   ExperimentState.TRIAL_FAILED, ExperimentState.ABORTED]:
                self.cancel_event = f"OPERATOR_{cmd}"
            self.abort_current_trial(reason="Operator cancelled")

        elif cmd == "PAUSE":
            self.pause_and_resume(reason="guard")

        elif cmd == "RESET":
            self.cancel_active_nav_goal()
            self.set_state(ExperimentState.IDLE, reason="Operator reset")

        elif cmd in ["HOME", "RETURN", "H"]:
            if self.state in [ExperimentState.IDLE, ExperimentState.TRIAL_COMPLETE, ExperimentState.TRIAL_FAILED, ExperimentState.ABORTED]:
                self.return_to_start()
            else:
                self.get_logger().warn(f"Cannot return to start from state {self.state.value}")

        elif cmd in ["LEFT", "RIGHT"]:
            # If in decision window, accept operator override
            if self.state == ExperimentState.WAITING_FOR_DECISION:
                self.process_decision(decision=cmd, confidence=1.0, source="KEYBOARD_OPERATOR")
            else:
                self.get_logger().warn(f"Ignored manual decision '{cmd}'; not currently waiting for decision.")

    def decision_callback(self, msg: String):
        """
        Receives a BCI or mock decision as JSON:
        {"decision": "LEFT", "confidence": 0.88, "timestamp": <unix s>}
        confidence must be a finite probability and timestamp must not predate
        the open decision window, so a stale or unscored message can't move
        the robot (operator keyboard overrides arrive on the control topic).
        """
        if self.state != ExperimentState.WAITING_FOR_DECISION:
            # Reject inputs outside active decision window
            return

        raw = msg.data.strip()
        try:
            payload = json.loads(raw)
            decision = str(payload['decision']).upper()
            confidence = float(payload['confidence'])
            stamp = float(payload['timestamp'])
        except (ValueError, TypeError, KeyError) as e:
            self.get_logger().warn(f"Rejected decision '{raw}': needs JSON decision, confidence, timestamp ({e})")
            return

        if not (math.isfinite(confidence) and 0.0 <= confidence <= 1.0):
            self.get_logger().warn(f"Rejected decision '{raw}': confidence must be a probability in [0, 1]")
            return
        if not stamp >= self.decision_window_start_time:
            self.get_logger().warn(
                f"Rejected decision '{raw}': timestamp {stamp:.3f} outside the decision window "
                f"opened at {self.decision_window_start_time:.3f}")
            return

        # Optional: a real/mock classifier can report what the subject was
        # actually instructed to select, letting Phase 10 analysis compute
        # selection accuracy (target vs selected_direction).
        if 'target_direction' in payload:
            self.target_direction = str(payload['target_direction']).upper()

        source = str(payload.get('source') or 'BCI_TOPIC').upper() if isinstance(payload, dict) else 'BCI_TOPIC'
        self.process_decision(decision=decision, confidence=confidence, source=source)

    def process_decision(self, decision: str, confidence: float, source: str):
        """Validates decision confidence, timestamp, and applies branch goal."""
        self.get_logger().info(f"Processing decision '{decision}' (confidence={confidence:.2f}) from {source}")

        if decision not in ["LEFT", "RIGHT"]:
            self.get_logger().warn(f"Invalid decision '{decision}'. Expected LEFT or RIGHT.")
            return

        if confidence < self.confidence_threshold:
            self.get_logger().warn(f"Decision '{decision}' rejected: confidence {confidence:.2f} < threshold {self.confidence_threshold:.2f}")
            return

        # Valid decision accepted
        self.decision_received_time = time.time()
        self.selected_direction = decision
        self.decision_confidence = confidence
        self.decision_source = source

        self.set_state(ExperimentState.VALIDATING_INPUT, reason=f"Valid {decision} received")
        if self.multi_decision_mode:
            self.handle_multi_decision()
        else:
            self.dispatch_branch_goal()

    def start_new_trial(self):
        """Begins a fresh trial sequence."""
        self.trial_pause_count = 0
        self.trial_relocalize_count = 0
        self.trial_count += 1
        self.current_trial_id = self.trial_count
        self._trial_active = True
        self.trial_start_time = time.time()
        self.p1_reach_time = 0.0
        self.decision_window_start_time = 0.0
        self.decision_received_time = 0.0
        self.selected_direction = "NONE"
        self.decision_confidence = 0.0

        # Phase 10 per-trial field reset
        self.target_direction = "N/A"
        self.cancel_event = "NONE"
        self.branch_goal_sent_time = 0.0
        self.branch_goal_result_time = 0.0
        self.trial_min_clearance_m = float('inf')
        self.trial_max_covariance = 0.0
        self.trial_max_recoveries = 0
        self.recovery_attempts = 0
        self.trial_recovery_count = 0
        self.pre_recovery_state = None
        tf_pose = None
        if self.tf_buffer is not None:
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                tf_pose = (t.transform.translation, t.transform.rotation)
            except Exception as e:
                self.get_logger().warn(f"robot_start_pose: no map->base_footprint TF ({e}); using last pose message")
        if tf_pose is not None or self.latest_amcl_pose is not None:
            p, q = tf_pose if tf_pose is not None else (self.latest_amcl_pose.position,
                                                         self.latest_amcl_pose.orientation)
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.robot_start_pose_str = f"{p.x:.3f},{p.y:.3f},{yaw:.3f}"
        else:
            self.robot_start_pose_str = "N/A"

        self.get_logger().info(f"================ STARTING TRIAL {self.current_trial_id} ================")

        if self.multi_decision_mode:
            self.current_corner_index = 0
            self.attempt_number = 1
            self.dispatch_to_corner(self.corner_sequence[0])
            return

        if 'P1' not in self.waypoints:
            self.get_logger().error("Cannot start trial: Waypoint 'P1' not defined!")
            self.set_state(ExperimentState.TRIAL_FAILED, reason="Missing P1 waypoint")
            return

        p1_pose = self.create_pose_stamped(self.waypoints['P1'])
        self.set_state(ExperimentState.NAVIGATING_TO_P1, reason="Dispatching goal P1")
        self.send_nav_goal(p1_pose, goal_name="P1")

    def reset_leg_metrics(self):
        """Resets the safety-metric accumulators (Phase 10 fields) at the
        start of each navigated leg. In multi_decision_mode this runs once
        per decision (per corner attempt, including each wrong-branch/retry
        leg) rather than once per whole trial, so each CSV row reports the
        clearance/covariance/recoveries seen on THAT leg specifically, not
        a running worst-case across the whole trial. trial_start_time is
        deliberately NOT reset here -- it stays constant for the whole
        trial so total_trial_duration_sec keeps meaning "time since this
        trial began" on every row."""
        self.trial_min_clearance_m = float('inf')
        self.trial_max_covariance = 0.0
        self.trial_max_recoveries = 0
        # Per-leg, not per-trial: a maze with many legs (six-corner) would
        # otherwise exhaust its whole recovery budget on one difficult leg
        # and have none left for the rest of the trial.
        self.recovery_attempts = 0

    def dispatch_to_corner(self, corner_name: str):
        """Multi-decision mode: sends the NavigateToPose goal for the next
        decision point in corner_sequence (or a retry of the current one,
        after a wrong turn -- see handle_multi_decision)."""
        self.reset_leg_metrics()
        self.decision_window_start_time = 0.0
        self.decision_received_time = 0.0
        self.selected_direction = "NONE"
        self.decision_point_name = corner_name
        if corner_name not in self.waypoints:
            self.get_logger().error(f"Cannot navigate to corner: waypoint '{corner_name}' not defined!")
            self.abort_current_trial(reason=f"Missing waypoint {corner_name}")
            return
        pose = self.create_pose_stamped(self.waypoints[corner_name])
        self.set_state(ExperimentState.NAVIGATING_TO_DECISION_POINT, reason=f"Dispatching goal {corner_name}")
        self.send_nav_goal(pose, goal_name=corner_name)

    def handle_multi_decision(self):
        """Multi-decision mode: resolves the decision just received at the
        current corner against that corner's known-correct turn_directions
        entry.

        Correct: log this decision (SUCCESS), advance to the next corner in
        corner_sequence, or to the final GOAL leg if this was the last one.

        Wrong: log this decision (WRONG_TURN) and dispatch a real
        NavigateToPose goal down the <corner>_WRONG dead-end waypoint --
        the robot actually drives there and settles, matching how this
        mode was specified (driving the wrong way "ends up facing the
        wall"), rather than instantly rejecting the input the way a
        low-confidence decision does. attempt_number increments and the
        SAME corner's decision window reopens once settled (see
        nav_result_callback's NAVIGATING_WRONG_BRANCH branch), so the
        subject/BCI gets another chance to correct onto the true path.
        """
        corner = self.corner_sequence[self.current_corner_index]
        correct_dir = self.turn_directions.get(corner, "UNKNOWN")
        self.target_direction = correct_dir

        if self.selected_direction == correct_dir:
            came_from_wrong_turn = self.attempt_number > 1
            self.log_trial_result(nav_result="SUCCESS", notes=f"Correct turn at {corner}")
            self.current_corner_index += 1
            self.attempt_number = 1
            if self.current_corner_index >= len(self.corner_sequence):
                # With wrong_turn_back_out the robot is already back on the
                # corner's own pose, so no re-centering leg is needed.
                if came_from_wrong_turn and not self.wrong_turn_back_out:
                    self.recenter_before_goal(corner)
                else:
                    self.dispatch_to_goal()
            else:
                self.dispatch_to_corner(self.corner_sequence[self.current_corner_index])
        else:
            self.log_trial_result(
                nav_result="WRONG_TURN",
                notes=f"Wrong turn at {corner}: chose {self.selected_direction}, correct was {correct_dir}"
            )
            self.dispatch_to_wrong(corner)

    def dispatch_to_wrong(self, corner: str):
        """Multi-decision mode: sends the NavigateToPose goal for the given
        corner's wrong-direction dead-end waypoint (<corner>_WRONG)."""
        self.reset_leg_metrics()
        wrong_name = f"{corner}_WRONG"
        if wrong_name not in self.waypoints:
            self.get_logger().error(f"Cannot navigate to wrong branch: waypoint '{wrong_name}' not defined!")
            self.abort_current_trial(reason=f"Missing waypoint {wrong_name}")
            return
        pose = self.create_pose_stamped(self.waypoints[wrong_name])
        self.set_state(ExperimentState.NAVIGATING_WRONG_BRANCH, reason=f"Wrong turn -- dispatching {wrong_name}")
        self.send_nav_goal(pose, goal_name=wrong_name)

    def recenter_before_goal(self, corner: str):
        """Multi-decision mode: when the LAST corner's decision window was
        answered correctly only after a wrong-turn detour (the robot is
        currently resting at <corner>_WRONG, not at corner's own
        waypoint), re-navigate to that corner's own canonical pose before
        dispatching to GOAL, instead of jumping straight from the dead
        end.

        Added 2026-09-21 after a reproducible failure: dispatching GOAL
        directly from a wrong-turn dead end's resting pose failed
        identically in two independent trials at C6 specifically (21
        Nav2 recovery attempts, minimum_boundary_clearance_m collapsing
        to 0.10m, then ABORTED). Root cause confirmed via live Nav2
        component logs (not speculation): the dead end's actual settling
        pose landed materially off the corridor centerline, and the GOAL
        leg from there requires an in-place ~180-degree reorientation
        that this maze's corridor width (1.524m -- already tightly
        matched to the robot's footprint plus the sitewide 0.55m
        inflation radius even when perfectly centered) has essentially
        no spare margin for: DWB rejected all 419 candidate trajectories,
        both spin and backup recovery behaviors immediately reported
        "Collision Ahead", and even the global planner failed to find any
        path after clearing both costmaps. Every other corner's
        wrong-turn correction continues to another corner via
        dispatch_to_corner() (unaffected by this); this fix is scoped
        specifically to the last-corner-to-GOAL transition, since that's
        the only case actually confirmed broken.
        """
        self.reset_leg_metrics()
        if corner not in self.waypoints:
            self.get_logger().error(f"Cannot re-center: waypoint '{corner}' not defined!")
            self.abort_current_trial(reason=f"Missing waypoint {corner}")
            return
        pose = self.create_pose_stamped(self.waypoints[corner])
        self.set_state(ExperimentState.RECENTERING_BEFORE_GOAL,
                        reason=f"Re-centering at {corner} before final GOAL (corrected from wrong turn)")
        self.send_nav_goal(pose, goal_name=f"{corner}_RECENTER")

    def dispatch_to_goal(self):
        """Multi-decision mode: sends the final NavigateToPose goal (GOAL)
        after the last corner in corner_sequence has been answered
        correctly."""
        self.reset_leg_metrics()
        if 'GOAL' not in self.waypoints:
            self.get_logger().error("Cannot navigate to goal: waypoint 'GOAL' not defined!")
            self.abort_current_trial(reason="Missing waypoint GOAL")
            return
        pose = self.create_pose_stamped(self.waypoints['GOAL'])
        self.branch_goal_sent_time = time.time()
        self.set_state(ExperimentState.NAVIGATING_TO_GOAL, reason="Dispatching final goal GOAL")
        self.send_nav_goal(pose, goal_name="GOAL")

    def dispatch_branch_goal(self):
        """Sends goal for chosen branch (LEFT or RIGHT)."""
        goal_key = f"GOAL_{self.selected_direction}"
        if goal_key not in self.waypoints:
            self.get_logger().error(f"Waypoint '{goal_key}' not found in loaded waypoints!")
            self.abort_current_trial(reason=f"Missing waypoint {goal_key}")
            return

        goal_pose = self.create_pose_stamped(self.waypoints[goal_key])
        self.branch_goal_sent_time = time.time()
        self.set_state(ExperimentState.NAVIGATING_BRANCH, reason=f"Dispatching goal {goal_key}")
        self.send_nav_goal(goal_pose, goal_name=goal_key)

    def return_to_start(self):
        """Sends the robot back to START.

        Multi-decision mode (2026-09-21 rewrite): instead of one single
        long-distance NavigateToPose spanning the whole maze in reverse,
        chains together short corner-to-corner hops through
        corner_sequence in reverse (e.g. six-corner maze: C6 -> C5 -> C4
        -> C3 -> C2 -> C1 -> START), matching the exact legs the
        coordinator's own forward navigation already does reliably
        (15/15 in the reliability sweep -- see
        docs/protocols/phase_test_protocols.md), with a real settle pause
        between each hop (see the SETTLING_DURING_RETURN branch of
        update_state_machine()).

        This replaces the previous single-goal HOME, which was confirmed
        live to be seriously unreliable: not just occasional failures,
        but a SILENT STALL where the robot physically stopped (confirmed
        via odometry -- near-zero delta -- and AMCL, which stopped
        publishing entirely) while controller_server kept logging
        "Passing new path to controller" every second as if still
        working, with Nav2 never raising any error on its own. The
        nav_goal_timeout_sec safeguard added alongside this catches that
        failure mode if it recurs on any individual hop, but breaking the
        reset into the same short legs the maze is already proven
        reliable on is the actual fix attempt, not just a safety net.

        Single-decision mode (P1/branch) has no corner sequence to hop
        through, so it keeps the original single-goal behavior --
        untouched, since that mode's reset was never implicated in this
        investigation.
        """
        if 'START' not in self.waypoints:
            self.get_logger().error("Cannot return to start: Waypoint 'START' not defined!")
            return

        if self.multi_decision_mode and self.corner_sequence:
            # Return from where the robot is (2026-11-20): the full route
            # C6 -> ... -> START sent a robot that aborted near START through the
            # whole maze first. Falls back to the full route if the pose is unknown.
            self.return_route, self.return_first_prev = self.return_route_from_here()
            self.return_route_index = 0
            self.get_logger().info(
                f"Returning robot to START via multi-hop route: {self.return_route}"
            )
            self._spun_for_hop = -1
            self._backup_skip = False
            self.dispatch_return_hop()
        else:
            self.get_logger().info("Returning robot to START waypoint...")
            start_pose = self.create_pose_stamped(self.waypoints['START'])
            self.set_state(ExperimentState.RETURNING_TO_START, reason="Dispatching goal START")
            self.send_nav_goal(start_pose, goal_name="START")

    def return_route_from_here(self):
        """(route, prev): return hops starting at the corner behind the robot.
        The robot is placed on the nearest maze segment (START-C1, ..., C6-GOAL)
        or dead-end stub (Ci-Ci_WRONG); the route then runs from that segment's
        earlier corner back to START. `prev` is the waypoint the first hop is
        travelled from (for its arrival heading)."""
        full = list(reversed(self.corner_sequence)) + ['START']
        seq = ['START'] + list(self.corner_sequence) + ['GOAL']
        pose = self.current_pose_xy_yaw() if hasattr(self, 'current_pose_xy_yaw') else None
        if pose is None or not all(n in self.waypoints for n in seq):
            return full, 'GOAL'
        x, y = pose[0], pose[1]

        def seg_dist(a, b):
            ax, ay, bx, by = a['x'], a['y'], b['x'], b['y']
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            return math.hypot(x - (ax + t * dx), y - (ay + t * dy))

        best = None   # (distance, start index in seq, prev name)
        for i in range(len(seq) - 1):
            d = seg_dist(self.waypoints[seq[i]], self.waypoints[seq[i + 1]])
            if best is None or d < best[0]:
                best = (d, i, seq[i + 1])
        for i, c in enumerate(self.corner_sequence, start=1):
            stub = self.waypoints.get(f'{c}_WRONG')
            if stub is not None:
                d = seg_dist(self.waypoints[c], stub)
                if d < best[0]:
                    best = (d, i, f'{c}_WRONG')
        _, i, prev = best
        route = list(reversed(seq[:i + 1]))          # seq[i], seq[i-1], ..., START
        return route, prev

    def current_pose_xy_yaw(self):
        """Robot pose in the map from the live TF (pose_from_tf) or, failing
        that, the last localization pose message. None if neither exists."""
        if self.tf_buffer is not None:
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                q = t.transform.rotation
                return (t.transform.translation.x, t.transform.translation.y,
                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            except Exception:
                pass
        if self.latest_amcl_pose is not None:
            p, q = self.latest_amcl_pose.position, self.latest_amcl_pose.orientation
            return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return None

    def spin_toward_hop(self, min_turn_deg: float = 60.0, want_yaw=None, label=None) -> bool:
        """Starts a Nav2 Spin (rotation in place) so the robot faces the
        current return hop before driving (every hop since 2026-11-19: the C1 ->
        START turn of ~85 deg also triggered 50 s of controller recoveries).
        Returns False (caller drives directly) if the turn is small, the pose is
        unknown or the spin server is absent."""
        pose = self.current_pose_xy_yaw()
        first = self.waypoints.get(self.return_route[self.return_route_index]) if self.return_route else None
        if pose is None or first is None:
            return False
        x, y, yaw = pose
        want = math.atan2(first['y'] - y, first['x'] - x) if want_yaw is None else want_yaw
        delta = math.atan2(math.sin(want - yaw), math.cos(want - yaw))
        if abs(math.degrees(delta)) < min_turn_deg:
            return False
        if not self._spin_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn(f"Spin server '{self.spin_action_name}' not available; driving without turning first")
            return False
        self.reset_leg_metrics()
        self.set_state(ExperimentState.RETURNING_TO_START,
                       reason=f"Turning in place {math.degrees(delta):+.0f} deg "
                              f"{label or 'toward ' + self.return_route[self.return_route_index]}")
        self.nav_goal_dispatch_time = time.time()
        self._nav_goal_generation += 1
        gen = self._nav_goal_generation
        goal = Spin.Goal()
        goal.target_yaw = float(delta)
        goal.time_allowance.sec = 30
        fut = self._spin_client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._spin_response(f, gen))
        self._spin_active = True
        return True

    def _spin_response(self, future, generation):
        if generation != self._nav_goal_generation:
            return
        handle = future.result()
        if not handle.accepted:
            self._spin_active = False
            self.get_logger().warn("Spin rejected; driving the first return hop directly")
            self.dispatch_return_hop()
            return
        self._current_goal_handle = handle  # so CANCEL stops the spin too
        handle.get_result_async().add_done_callback(lambda f: self._spin_result(f, generation))

    def _spin_result(self, future, generation):
        if generation != self._nav_goal_generation:
            self.get_logger().info("Ignoring result of a cancelled spin.")
            return
        self._current_goal_handle = None
        self._spin_active = False
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f"Spin ended with status {status}; driving the first return hop directly")

        def go():
            if self.state == ExperimentState.RETURNING_TO_START and generation == self._nav_goal_generation:
                self.dispatch_return_hop()
        if self.spin_settle_sec > 0:
            self._after(self.spin_settle_sec, go)   # let the localizer settle after the turn
        else:
            go()

    def dispatch_return_hop(self):
        """Multi-hop HOME reset: sends the NavigateToPose goal for the
        current hop in return_route. See return_to_start()'s docstring."""
        if (getattr(self, 'return_backup_last', False) and not getattr(self, '_backup_skip', False) and self.return_route
                and self.return_route[self.return_route_index] == 'START' and 'START' in self.waypoints):
            if self.backup_into_start():
                return
            self._backup_skip = True       # fall back to driving forward for this hop
        if self.return_spin_first and getattr(self, '_spun_for_hop', -1) != self.return_route_index:
            self._spun_for_hop = self.return_route_index
            if self.spin_toward_hop():
                return  # _spin_result() calls dispatch_return_hop() again for this hop
        self.reset_leg_metrics()
        hop_name = self.return_route[self.return_route_index]
        if hop_name not in self.waypoints:
            self.get_logger().error(f"Cannot return to start: waypoint '{hop_name}' not defined!")
            self.abort_current_trial(reason=f"Missing waypoint {hop_name} in return route")
            return
        wp = dict(self.waypoints[hop_name])
        if self.return_face_travel and hop_name != 'START':
            prev_name = (self.return_route[self.return_route_index - 1] if self.return_route_index > 0
                         else getattr(self, 'return_first_prev', 'GOAL'))
            prev = self.waypoints.get(prev_name)
            if prev is not None:
                wp['yaw'] = math.atan2(wp['y'] - prev['y'], wp['x'] - prev['x'])
        pose = self.create_pose_stamped(wp)
        self.set_state(
            ExperimentState.RETURNING_TO_START,
            reason=f"Return hop {self.return_route_index + 1}/{len(self.return_route)}: dispatching {hop_name}"
        )
        self.send_nav_goal(pose, goal_name=f"RETURN_{hop_name}")

    def backup_plan(self, pose):
        """(distance to back up along the START heading, side offset, heading error
        in rad) from pose = (x, y, yaw). Distance > 0 when the robot is ahead of
        START, i.e. toward C1."""
        st = self.waypoints['START']
        h = float(st.get('yaw', 0.0))
        dx, dy = pose[0] - st['x'], pose[1] - st['y']
        along = dx * math.cos(h) + dy * math.sin(h)
        side = -dx * math.sin(h) + dy * math.cos(h)
        err = math.atan2(math.sin(h - pose[2]), math.cos(h - pose[2]))
        return along, side, err

    def backup_into_start(self) -> bool:
        """Last return hop by backing up (see return_backup_last): turn in place to the
        START heading if needed, then the departure gate, then a reverse steered onto the
        START line by this node (reverse_step, 10 Hz). Returns False (caller drives forward the old way)
        if the pose is unknown, the robot is off the START line or too far."""
        pose = self.current_pose_xy_yaw()
        if pose is None:
            self.get_logger().warn("Back-up into START: no pose; driving forward instead")
            return False
        along, side, err = self.backup_plan(pose)
        if abs(side) > self.return_backup_max_side_m or along > self.return_backup_max_m or along < -0.3:
            self.get_logger().warn(f"Back-up into START: robot {along:.2f} m along / {side:+.2f} m beside the "
                                   f"START line; driving forward instead")
            return False
        if getattr(self, '_spun_for_hop', -1) != self.return_route_index:
            self._spun_for_hop = self.return_route_index
            if self.spin_toward_hop(min_turn_deg=self.return_backup_heading_tol_deg,
                                    want_yaw=float(self.waypoints['START'].get('yaw', 0.0)),
                                    label='to the START heading (facing C1) before backing up'):
                return True   # _spin_result() calls dispatch_return_hop() again for this hop
        hop = f"Return hop {self.return_route_index + 1}/{len(self.return_route)}"
        if along < 0.05:
            self.settling_start_time = time.time()
            self.set_state(ExperimentState.SETTLING_DURING_RETURN,
                           reason=f"Reached RETURN_START (already there, {along:+.2f} m), settling")
            return True
        if self.alignment_topic:
            ok, summary = self.alignment_ok()
            if not ok:
                self._held_goal = (None, '__RESPIN__', time.time(), self.departure_hold_sec)
                self.nav_goal_dispatch_time = time.time()
                self.get_logger().warn(f"Holding back-up into START: localization not trusted ({summary}); "
                                       f"waiting up to {self.departure_hold_sec:.0f} s")
                return True
        self.reset_leg_metrics()
        self.set_state(ExperimentState.RETURNING_TO_START,
                       reason=f"{hop}: backing up {along:.2f} m into START (heading off {math.degrees(err):+.1f} deg, "
                              f"{side:+.2f} m beside the line)")
        self.last_nav_goal_name = 'RETURN_START_BACKUP'
        self.nav_goal_dispatch_time = time.time()
        self._nav_goal_generation += 1
        self.start_reverse(along)
        return True

    class _ReverseHandle:
        """Stands in for a goal handle so CANCEL / PAUSE / abort stop the reverse."""
        def __init__(self, owner):
            self.owner = owner

        def cancel_goal_async(self):
            self.owner.stop_reverse()

    def _publish_cmd(self, v, w):
        if self._cmd_pub is None:
            pre = self.nav_action_name.rsplit('/', 1)[0] if '/' in self.nav_action_name else ''
            self._cmd_pub = self.create_publisher(Twist, f'{pre}/cmd_vel', 10)
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        self._cmd_pub.publish(m)

    def start_reverse(self, along):
        self._rev = dict(t0=time.time(), gen=self._nav_goal_generation, along0=along, last_log=0.0,
                         no_pose_since=None, timer=None)
        self._backup_active = True
        self._current_goal_handle = self._ReverseHandle(self)
        self._rev['timer'] = self.create_timer(0.1, self.reverse_step, callback_group=self.callback_group)

    def stop_reverse(self):
        r, self._rev = self._rev, None
        self._backup_active = False
        if r is not None:
            if r.get('timer') is not None:
                r['timer'].cancel()
            for _ in range(3):
                self._publish_cmd(0.0, 0.0)

    def reverse_command(self, along, side, err, elapsed):
        """(v, w) for backing along the START line. err = START heading - yaw.
        Backing up (v < 0) the side offset changes as -|v| sin(yaw - H), so the wanted
        heading offset is +atan(1.5 side), at most 15 deg; heading P gain 1.0, |w| <= 0.3."""
        speed = min(self.return_backup_speed, 0.05 + 0.3 * elapsed, max(0.04, 0.6 * along))
        e_th = -err
        want = max(-math.radians(15), min(math.radians(15), math.atan(1.5 * side)))
        w = max(-0.3, min(0.3, 1.0 * (want - e_th)))
        return -speed, w

    def reverse_step(self):
        r = self._rev
        if r is None:
            return
        if r['gen'] != self._nav_goal_generation or self.state != ExperimentState.RETURNING_TO_START:
            self.stop_reverse()
            return
        now = time.time()
        elapsed = now - r['t0']
        pose = self.current_pose_xy_yaw()
        if pose is None:
            self._publish_cmd(0.0, 0.0)
            r['no_pose_since'] = r['no_pose_since'] or now
            if now - r['no_pose_since'] > 3.0:
                self.stop_reverse()
                self.abort_current_trial(reason="Back-up into START: no robot pose for 3 s -- robot stopped")
            return
        r['no_pose_since'] = None
        along, side, err = self.backup_plan(pose)
        if along <= 0.03:
            self.stop_reverse()
            self._current_goal_handle = None
            where = f" ({along:+.2f} m along, {side:+.2f} m beside, heading {math.degrees(err):+.1f} deg off)"
            self.get_logger().info(f"=== Successfully reached goal 'RETURN_START' by backing up{where} ===")
            self.settling_start_time = time.time()
            self.set_state(ExperimentState.SETTLING_DURING_RETURN,
                           reason=f"Reached RETURN_START (backed up){where}, settling")
            return
        if abs(side) > self.return_backup_abort_side_m:
            self.stop_reverse()
            self.abort_current_trial(reason=f"Back-up into START: {side:+.2f} m beside the START line "
                                            f"(limit {self.return_backup_abort_side_m:.2f} m) -- robot stopped")
            return
        if elapsed > r['along0'] / self.return_backup_speed * 1.5 + 15:
            self.stop_reverse()
            self.abort_current_trial(reason=f"Back-up into START: time limit, {along:.2f} m still to go -- robot stopped")
            return
        v, w = self.reverse_command(along, side, err, elapsed)
        self._publish_cmd(v, w)
        if now - r['last_log'] >= 2.0:
            r['last_log'] = now
            self.get_logger().info(f"backing up: {along:.2f} m to go, {side:+.2f} m beside, "
                                   f"heading {math.degrees(err):+.1f} deg off, v {v:+.2f} w {w:+.2f}")

    def create_pose_stamped(self, wp: Dict[str, float]) -> PoseStamped:
        """Converts waypoint dictionary (x, y, yaw) to PoseStamped msg."""
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp.get('x', 0.0))
        pose.pose.position.y = float(wp.get('y', 0.0))
        pose.pose.position.z = float(wp.get('z', 0.0))

        yaw = float(wp.get('yaw', 0.0))
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def send_nav_goal(self, target_pose: PoseStamped, goal_name: str):
        """Sends a NavigateToPose goal -- unless the departure gate holds it
        because localization is not trusted right now (see alignment_topic)."""
        if self.alignment_topic:
            ok, summary = self.alignment_ok()
            if not ok:
                self._held_goal = (target_pose, goal_name, time.time())
                self.nav_goal_dispatch_time = time.time()
                self.get_logger().warn(f"Holding goal '{goal_name}': localization not trusted ({summary}); "
                                       f"waiting up to {self.departure_hold_sec:.0f} s")
                return
        self._send_nav_goal_now(target_pose, goal_name)

    def _send_nav_goal_now(self, target_pose: PoseStamped, goal_name: str):
        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error(f"Nav2 action server '{self.nav_action_name}' is not available!")
            self.abort_current_trial(reason="Nav2 action server unavailable")
            return

        # Recorded on every dispatch (whatever state/mode it came from) so
        # trigger_localization_recovery() can resume this exact goal
        # afterward without each call site needing its own resume logic.
        self.last_nav_target_pose = target_pose
        self.last_nav_goal_name = goal_name
        self.nav_goal_dispatch_time = time.time()

        self._nav_goal_generation += 1
        my_generation = self._nav_goal_generation

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = target_pose

        self.get_logger().info(f"Sending NavigateToPose goal for '{goal_name}' -> x={target_pose.pose.position.x:.2f}, y={target_pose.pose.position.y:.2f}")
        send_goal_future = self._nav_client.send_goal_async(
            goal_msg, feedback_callback=self.nav_feedback_callback
        )
        send_goal_future.add_done_callback(
            lambda future: self.nav_goal_response_callback(future, goal_name, my_generation)
        )

    def nav_feedback_callback(self, feedback_msg):
        """Tracks the highest number_of_recoveries seen this trial, used as
        the Phase 10 obstacle_event field: a nonzero count means Nav2's
        behavior_server had to run a recovery (spin/backup/wait) at some
        point, the same signal behind every "No valid trajectories" /
        "Collision Ahead" wedge investigated earlier in this project."""
        recoveries = feedback_msg.feedback.number_of_recoveries
        if recoveries > self.trial_max_recoveries:
            self.trial_max_recoveries = recoveries

    def nav_goal_response_callback(self, future, goal_name: str, generation: int):
        """Handles server response to goal request."""
        if generation != self._nav_goal_generation:
            self.get_logger().info(f"Ignoring stale goal-response for superseded/cancelled goal '{goal_name}'.")
            return

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Nav2 rejected goal '{goal_name}'!")
            self.abort_current_trial(reason=f"Goal {goal_name} rejected by planner")
            return

        self.get_logger().info(f"Nav2 accepted goal '{goal_name}'. Tracking progress...")
        self._current_goal_handle = goal_handle

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda f: self.nav_result_callback(f, goal_name, generation))

    def nav_result_callback(self, future, goal_name: str, generation: int):
        """Handles completion of a navigation goal."""
        if generation != self._nav_goal_generation:
            # Result for a goal that was deliberately cancelled (operator
            # CANCEL, or trigger_localization_recovery) and, in
            # trigger_localization_recovery's case, possibly already
            # superseded by a resumed/new goal by the time this arrives --
            # cancel_active_nav_goal bumps the generation specifically so
            # this is recognized and ignored rather than mis-processed as
            # this goal's real outcome (or worse, cancelling whatever the
            # CURRENT goal is doing).
            self.get_logger().info(f"Ignoring stale result for superseded/cancelled goal '{goal_name}'.")
            return

        result = future.result()
        status = result.status
        self._current_goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"=== Successfully reached goal '{goal_name}' ===")
            if self.state == ExperimentState.NAVIGATING_TO_P1:
                self.p1_reach_time = time.time()
                self.settling_start_time = time.time()
                self.set_state(ExperimentState.SETTLING_AT_P1, reason="P1 reached, waiting for base to settle")
            elif self.state == ExperimentState.NAVIGATING_BRANCH:
                self.branch_goal_result_time = time.time()
                self.set_state(ExperimentState.TRIAL_COMPLETE, reason="Branch goal reached successfully")
                self.log_trial_result(nav_result="SUCCESS", notes=f"Completed branch {self.selected_direction}")
            elif self.state == ExperimentState.RETURNING_TO_START:
                if self.return_route:
                    # Multi-hop reset in progress -- settle before either
                    # the next hop or, if this was the last one, IDLE.
                    # See return_to_start()'s docstring for why a real
                    # settle pause between hops matters here.
                    self.settling_start_time = time.time()
                    self.set_state(
                        ExperimentState.SETTLING_DURING_RETURN,
                        reason=f"Reached {goal_name}, settling before next return hop"
                    )
                else:
                    # Single-decision mode's original direct-goal path.
                    self.set_state(ExperimentState.IDLE, reason="Returned to START, ready for next trial")
                    self.get_logger().info("=== Robot is back at START and ready for next trial ===")
            elif self.state == ExperimentState.NAVIGATING_TO_DECISION_POINT:
                # Multi-decision mode: arrived at a corner (fresh, or a
                # retry after a wrong turn) -- settle, then open (or
                # reopen) that corner's decision window. Reuses the exact
                # same settling logic as SETTLING_AT_P1 (see
                # update_state_machine).
                self.p1_reach_time = time.time()
                self.settling_start_time = time.time()
                self.set_state(ExperimentState.SETTLING_AT_DECISION_POINT,
                                reason=f"Reached {goal_name}, waiting for base to settle")
            elif self.state == ExperimentState.NAVIGATING_WRONG_BRANCH:
                # Reached the dead end. Same settle-then-reopen-decision
                # flow as arriving at a corner correctly -- attempt_number
                # increments so the retry is distinguishable in the CSV.
                self.attempt_number += 1
                corner = self.corner_sequence[self.current_corner_index]
                if self.wrong_turn_back_out and corner in self.waypoints:
                    # Back out to the corner itself, arriving with its own
                    # (approach) heading; arrival there is the normal
                    # NAVIGATING_TO_DECISION_POINT -> settle -> window flow.
                    # Leg metrics are NOT reset: the retry row then covers
                    # the dead-end leg and the back-out together.
                    self.set_state(ExperimentState.NAVIGATING_TO_DECISION_POINT,
                                    reason=f"Reached dead end ({goal_name}), backing out to {corner} before retry decision")
                    self.send_nav_goal(self.create_pose_stamped(self.waypoints[corner]),
                                       goal_name=f"{corner}_RETRY")
                    return
                self.p1_reach_time = time.time()
                self.settling_start_time = time.time()
                self.set_state(ExperimentState.SETTLING_AT_DECISION_POINT,
                                reason=f"Reached dead end ({goal_name}), settling before retry decision")
            elif self.state == ExperimentState.NAVIGATING_TO_GOAL:
                self.branch_goal_result_time = time.time()
                self.set_state(ExperimentState.TRIAL_COMPLETE, reason="Final goal reached successfully")
                self.log_trial_result(nav_result="SUCCESS", notes="Reached final GOAL")
            elif self.state == ExperimentState.RECENTERING_BEFORE_GOAL:
                # Re-centered at the last corner's own pose after a
                # wrong-turn correction -- now safe to continue to GOAL.
                # See recenter_before_goal()'s docstring for why this
                # intermediate leg exists.
                self.dispatch_to_goal()
        else:
            self.get_logger().warn(f"Navigation goal '{goal_name}' ended with status code: {status}")
            self.abort_current_trial(reason=f"Navigation failed on goal {goal_name} (status {status})")

    def _after(self, delay, fn):
        """Runs fn once after delay seconds (one-shot timer)."""
        holder = {}

        def fire():
            holder['t'].cancel()
            fn()
        holder['t'] = self.create_timer(delay, fire, callback_group=self.callback_group)

    DRIVING_STATES = ('NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_WRONG_BRANCH', 'NAVIGATING_TO_GOAL',
                      'RECENTERING_BEFORE_GOAL', 'RETURNING_TO_START', 'NAVIGATING_TO_P1', 'NAVIGATING_BRANCH')

    def pause_and_resume(self, reason: str = ''):
        """PAUSE: stop the leg that is running now and send it again once the
        departure gate trusts localization (up to pause_hold_sec, then ABORTED as
        "not trusted"). The trial itself continues: same state, same corner, same
        decision count. A turn in place is redone from wherever the robot is.
        Nothing to do if no goal or turn is active (the robot is still anyway,
        and the next leg goes through the gate)."""
        if self.state.value not in self.DRIVING_STATES or self._held_goal is not None:
            return
        if self._current_goal_handle is None:
            return
        backing = getattr(self, '_backup_active', False)
        spin = self._spin_active or backing
        spin_what = 'back-up into START' if backing else 'turn in place'
        pose, name = getattr(self, 'last_nav_target_pose', None), getattr(self, 'last_nav_goal_name', None)
        if not spin and (pose is None or name is None):
            return
        self.cancel_active_nav_goal()          # robot stops; the cancelled goal's result is ignored
        self.trial_pause_count += 1
        what = spin_what if spin else f"'{name}'"
        self._held_goal = (None, '__RESPIN__', time.time(), self.pause_hold_sec) if spin else \
            (pose, name, time.time(), self.pause_hold_sec)
        self.nav_goal_dispatch_time = time.time()
        self.get_logger().warn(f"PAUSED {what} ({reason}); resuming when localization is trusted "
                               f"(up to {self.pause_hold_sec:.0f} s)")

    def cancel_active_nav_goal(self):
        """Cancels any currently running Nav2 goal.

        Bumps _nav_goal_generation even though the goal's own eventual
        result hasn't arrived yet -- send_goal_async/cancel_goal_async are
        both async, so that result can land well after this call returns
        (confirmed: after trigger_localization_recovery, sometimes after a
        NEW goal has already been dispatched and resolved). Bumping here,
        not just in send_nav_goal, means that stale result is guaranteed
        to mismatch _nav_goal_generation whenever it eventually arrives,
        so nav_result_callback ignores it instead of mis-processing a
        deliberately-cancelled goal as a real failure (or worse, treating
        it as the current goal's outcome)."""
        self._held_goal = None   # a goal held by the departure gate is dropped too
        self._spin_active = False
        rl = getattr(self, '_reloc', None)
        if rl is not None:                  # a pose search for the dropped hold is no longer wanted
            self._reloc = None
            try:
                rl['proc'].kill()
                rl['proc'].wait(timeout=2)
            except Exception:
                pass
        self._backup_active = False
        if self._current_goal_handle is not None:
            self.get_logger().info("Cancelling active Nav2 goal...")
            self._current_goal_handle.cancel_goal_async()
            self._current_goal_handle = None
            self._nav_goal_generation += 1

    def request_relocalization(self):
        """Calls AMCL's global-relocalization service
        (`/reinitialize_global_localization`, std_srvs/Empty -- confirmed
        live on this stack, not assumed) and (re)starts the settle timer
        checked in update_state_machine's LOCALIZATION_RECOVERY handling.
        Shared by trigger_localization_recovery() (first attempt) and the
        settle-timeout retry path, so recovery_attempts is only ever
        incremented in this one place."""
        self.recovery_attempts += 1
        self.trial_recovery_count += 1
        self.recovery_start_time = time.time()
        self.get_logger().warn(
            f"Requesting AMCL global relocalization (attempt "
            f"{self.recovery_attempts}/{self.max_localization_recovery_attempts}), "
            f"covariance={self.latest_amcl_covariance_xx:.2f}"
        )
        if not self._relocalize_client.service_is_ready():
            self.get_logger().warn(
                f"'{self.relocalization_service_name}' not ready yet -- "
                f"will still wait the settle window and re-check covariance."
            )
        else:
            self._relocalize_client.call_async(Empty.Request())

    def trigger_localization_recovery(self):
        """Proactive localization-safety intervention (2026-09-15).

        Both this maze's and large_maze_map's own reliability
        investigations found the same pattern: once AMCL covariance
        reaches the "total loss" range (empirically ~18-23 in this
        project), the system does not self-recover on its own --
        Nav2 just grinds through repeated recoveries (spin/backup/wait)
        until it eventually gives up, AND, worse, the standard fallback of
        navigating back to a known pose (e.g. this coordinator's own HOME
        command) fails the exact same way, because it depends on the same
        broken localization. Confirmed live: a HOME attempt and a manual
        retry of it both failed identically while covariance sat at 21.46
        (see docs/protocols/phase_test_protocols.md's "Six-Corner Maze"
        section).

        Rather than wait for that to happen and then be stuck, this
        cancels the in-flight nav goal the moment covariance crosses
        localization_pause_threshold (deliberately below the observed
        total-loss range, so it acts before things get that bad),
        requests AMCL's own global relocalization service to force a
        fresh, unbiased particle distribution, and waits
        localization_recovery_settle_sec for it to reconverge before
        resuming (see update_state_machine's LOCALIZATION_RECOVERY
        branch). Bounded by max_localization_recovery_attempts -- if
        relocalization doesn't bring covariance back down within that
        budget, the trial is aborted cleanly with a clear reason instead
        of resuming into a likely-repeat failure.
        """
        self.pre_recovery_state = self.state
        self.cancel_active_nav_goal()
        self.set_state(
            ExperimentState.LOCALIZATION_RECOVERY,
            reason=f"Covariance {self.latest_amcl_covariance_xx:.2f} exceeded pause "
                   f"threshold {self.localization_pause_threshold} -- pausing for relocalization"
        )
        self.request_relocalization()

    def alignment_callback(self, msg):
        now = time.time()
        self._align.append((now, float(msg.data)))
        while self._align and now - self._align[0][0] > 10.0:
            self._align.popleft()

    def alignment_ok(self):
        """(ok, summary): enough recent guard scores, median >= the departure
        minimum and none more than 20 points below it."""
        now = time.time()
        recent = [v for t, v in self._align if now - t <= self.departure_window_sec]
        if len(recent) < 3:
            return False, f'only {len(recent)} alignment readings in {self.departure_window_sec:.0f} s (guard running?)'
        med = sorted(recent)[len(recent) // 2]
        ok = med >= self.departure_min_alignment and min(recent) >= self.departure_min_alignment - 20
        return ok, f'alignment median {med:.0f}%, min {min(recent):.0f}% over {self.departure_window_sec:.0f} s'

    def _align_median(self):
        now = time.time()
        recent = sorted(v for t, v in self._align if now - t <= self.departure_window_sec)
        return recent[len(recent) // 2] if len(recent) >= 3 else None

    def maybe_start_relocalize(self, summary: str) -> bool:
        """Starts the pose search (auto_relocalize) if alignment is clearly bad while a goal is
        held (robot still). True if started."""
        if not (getattr(self, 'auto_relocalize', False) and self.auto_relocalize_cmd):
            return False
        med = self._align_median()
        if med is None or med >= self.auto_relocalize_below:
            return False
        if self.trial_relocalize_count >= self.auto_relocalize_max_per_trial:
            return False
        import shlex
        import subprocess
        try:
            proc = subprocess.Popen(shlex.split(self.auto_relocalize_cmd), stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True, start_new_session=True)
        except Exception as e:
            self.get_logger().error(f"AUTO-RELOCALIZE could not start: {e}")
            return False
        self.trial_relocalize_count += 1
        self._reloc = dict(proc=proc, t0=time.time())
        self.get_logger().warn(f"AUTO-RELOCALIZE {self.trial_relocalize_count}/{self.auto_relocalize_max_per_trial}: "
                               f"{summary}; searching for the true pose (robot held still)")
        return True

    def poll_relocalize(self):
        r = self._reloc
        proc = r['proc']
        if proc.poll() is None:
            if time.time() - r['t0'] > self.auto_relocalize_timeout_sec:
                proc.kill()
                proc.wait()
                out = 'RELOCALIZE: search timed out'
            else:
                return
        else:
            out = proc.stdout.read() if proc.stdout else ''
        self._reloc = None
        lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
        verdict = next((ln for ln in lines if ln.startswith('RELOCALIZE')), 'RELOCALIZE: no result')
        detail = ' | '.join(ln for ln in lines if ln.startswith(('current pose', 'far runner-up')) or '% (walls' in ln)
        reseeded = 're-seeded' in verdict
        self.get_logger().warn(f"AUTO-RELOCALIZE result after {time.time() - r['t0']:.0f} s: {verdict} [{detail}]")
        if self._held_goal is not None:
            # fresh hold window: the gate now judges the (re-seeded) pose on new readings only
            self._held_goal = self._held_goal[:2] + (time.time(),) + self._held_goal[3:]
            if reseeded:
                self._align.clear()

    def abort_current_trial(self, reason: str = ""):
        """Cancels goals, stops base, sets ABORTED state, and logs the trial as
        ABORTED -- only if a trial is running. CANCEL while idle or after a trial
        has finished, and a failed or cancelled return to START, used to add an
        ABORTED row under the finished trial's id, which session_results.py then
        counted as a cancellation (code review C-1)."""
        self._held_goal = None
        self.cancel_active_nav_goal()
        if not getattr(self, '_trial_active', True):
            self.get_logger().warn(f"Stopped (no trial running, nothing written to the trial log): {reason}")
            self.set_state(ExperimentState.ABORTED, reason=reason)
            return
        self.get_logger().warn(f"Aborting trial {self.current_trial_id}: {reason}")
        self.set_state(ExperimentState.ABORTED, reason=reason)
        self._trial_active = False
        self.log_trial_result(nav_result="ABORTED", notes=reason)

    def update_state_machine(self):
        """Periodic timer loop for timing and timeout checks."""
        now = time.time()

        if self._held_goal is not None:
            pose, name, since = self._held_goal[:3]
            limit = self._held_goal[3] if len(self._held_goal) > 3 else self.departure_hold_sec
            if getattr(self, '_reloc', None) is not None:   # pose search running, robot still: wait
                self.poll_relocalize()
                return
            ok, summary = self.alignment_ok()
            if not ok and self.maybe_start_relocalize(summary):
                return
            if ok:
                self._held_goal = None
                if name == '__RESPIN__':      # a paused turn in place: turn again from here
                    self.get_logger().info(f"Localization trusted again ({summary}); re-doing the return hop from here")
                    self._spun_for_hop = -1
                    self.dispatch_return_hop()
                else:
                    self.get_logger().info(f"Localization trusted again ({summary}); sending '{name}'")
                    self._send_nav_goal_now(pose, name)
            elif now - since > limit:
                self.cancel_event = 'LOCALIZATION_NOT_TRUSTED'
                self.abort_current_trial(reason=f"Localization not trusted before '{name}' for "
                                                f"{limit:.0f} s ({summary}) -- robot kept still")
            return

        # Handle settling interval at P1 (or, in multi_decision_mode, at
        # whichever corner was just reached -- SETTLING_AT_DECISION_POINT
        # is the generalized equivalent and shares this exact logic).
        if self.state in (ExperimentState.SETTLING_AT_P1, ExperimentState.SETTLING_AT_DECISION_POINT):
            # Check if base velocity is below threshold
            if self.current_linear_speed < self.settling_vel_threshold and self.current_angular_speed < self.settling_vel_threshold:
                if (now - self.settling_start_time) >= self.settling_time_sec:
                    self.decision_window_start_time = now
                    self.set_state(
                        ExperimentState.WAITING_FOR_DECISION,
                        reason=f"Robot settled. Decision window open for {self.decision_timeout_sec}s."
                    )
            else:
                # Reset timer if still moving
                self.settling_start_time = now

        # Multi-hop HOME reset: settle after each hop before either
        # dispatching the next one or, if that was the last hop,
        # finishing up in IDLE. See return_to_start()'s docstring.
        elif self.state == ExperimentState.SETTLING_DURING_RETURN:
            if self.current_linear_speed < self.settling_vel_threshold and self.current_angular_speed < self.settling_vel_threshold:
                if (now - self.settling_start_time) >= self.settling_time_sec:
                    self.return_route_index += 1
                    if self.return_route_index >= len(self.return_route):
                        self.return_route = []
                        self.return_route_index = 0
                        self.set_state(ExperimentState.IDLE, reason="Returned to START, ready for next trial")
                        self.get_logger().info("=== Robot is back at START and ready for next trial ===")
                    else:
                        self.dispatch_return_hop()
            else:
                self.settling_start_time = now

        # Handle decision window timeout
        elif self.state == ExperimentState.WAITING_FOR_DECISION:
            elapsed = now - self.decision_window_start_time
            if elapsed >= self.decision_timeout_sec:
                self.get_logger().warn(f"Decision window timed out after {elapsed:.1f}s without input.")
                self.abort_current_trial(reason="Decision window timed out (NO_DECISION)")

        # Silent-stall safeguard (see nav_goal_timeout_sec's
        # declare_parameter docstring): any single in-flight Nav2 goal
        # that has run longer than nav_goal_timeout_sec gets aborted here,
        # regardless of whether Nav2 itself has raised any error. Found
        # necessary live: a HOME reset can leave the robot genuinely
        # stopped (confirmed via odometry) while controller_server keeps
        # logging as if it's still working, with no ABORTED ever raised
        # on its own.
        elif self.state in self.NAVIGATING_STATES:
            elapsed = now - self.nav_goal_dispatch_time
            if elapsed >= self.nav_goal_timeout_sec:
                self.get_logger().warn(
                    f"Nav2 goal '{self.last_nav_goal_name}' has been in flight for {elapsed:.1f}s "
                    f"(> {self.nav_goal_timeout_sec}s) with no result -- likely a silent stall."
                )
                self.abort_current_trial(
                    reason=f"Navigation goal '{self.last_nav_goal_name}' exceeded max duration "
                           f"({self.nav_goal_timeout_sec}s) -- silent-stall safeguard"
                )

        # Proactive localization recovery (see trigger_localization_recovery
        # for why this exists): wait for the settle window after requesting
        # relocalization, then either resume the paused goal (covariance
        # back down), retry relocalization once more (budget remaining), or
        # abort cleanly (budget exhausted) rather than resume into a
        # likely-repeat failure.
        elif self.state == ExperimentState.LOCALIZATION_RECOVERY:
            if (now - self.recovery_start_time) >= self.localization_recovery_settle_sec:
                if self.latest_amcl_covariance_xx < self.localization_pause_threshold:
                    self.get_logger().info(
                        f"Localization recovered (covariance {self.latest_amcl_covariance_xx:.2f} "
                        f"< {self.localization_pause_threshold}) -- resuming '{self.last_nav_goal_name}'."
                    )
                    self.set_state(self.pre_recovery_state, reason="Resuming after localization recovery")
                    self.send_nav_goal(self.last_nav_target_pose, self.last_nav_goal_name)
                elif self.recovery_attempts < self.max_localization_recovery_attempts:
                    self.get_logger().warn(
                        f"Still degraded (covariance {self.latest_amcl_covariance_xx:.2f}) "
                        f"after settling -- retrying relocalization."
                    )
                    self.request_relocalization()
                else:
                    self.get_logger().error(
                        f"Localization recovery failed after {self.recovery_attempts} attempt(s) "
                        f"(covariance {self.latest_amcl_covariance_xx:.2f}); aborting for safety "
                        f"rather than resuming '{self.last_nav_goal_name}' into a likely repeat failure."
                    )
                    self.abort_current_trial(
                        reason=f"Localization recovery failed after {self.recovery_attempts} attempt(s) "
                               f"(covariance={self.latest_amcl_covariance_xx:.2f})"
                    )


def main(args=None):
    rclpy.init(args=args)
    coordinator = ExperimentCoordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(coordinator)

    try:
        executor.spin()
    except KeyboardInterrupt:
        coordinator.get_logger().info("Shutting down Experiment Coordinator...")
    finally:
        coordinator.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
