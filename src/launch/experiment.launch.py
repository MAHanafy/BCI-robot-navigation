import os
from ament_index_python.packages import get_package_share_directory


def trial_log_dir(pkg_dir):
    """Trial CSVs go to <workspace>/trial_logs, outside install/, so a clean rebuild
    (deleting install/) can't delete recorded trials (code review D-1). Override with
    the TIAGO_TRIAL_LOGS environment variable. pkg_dir is
    <workspace>/install/tiago_bci_experiment/share/tiago_bci_experiment."""
    if os.environ.get('TIAGO_TRIAL_LOGS'):
        return os.environ['TIAGO_TRIAL_LOGS']
    workspace = os.path.abspath(os.path.join(pkg_dir, '..', '..', '..', '..'))
    return os.path.join(workspace, 'trial_logs')
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetRemap

# Pose search used by the coordinator's automatic recovery (auto_relocalize).
_RELOC = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'tiago_bci_experiment',
                      'container_setup', 'hardware', 'relocalize_here.py')


def _check_inputs(context, *args, **kwargs):
    """Refuse to launch on a missing waypoints/mask file.

    Without this, a bad path fails SILENTLY in both directions: the
    coordinator falls back to its built-in single-corridor test waypoints
    (START/P1/LEFT/RIGHT), and filter_mask_server dies at configure while
    Nav2 keeps driving with no keepout at all. Both happened together in
    the 2026-09-23 hardware-topology rehearsal.
    """
    missing = []
    for arg in ('waypoints_file', 'mask_yaml_file', 'filter_info_yaml_file'):
        path = LaunchConfiguration(arg).perform(context)
        if not os.path.isfile(path):
            missing.append(f'{arg}:={path}')
    if missing:
        raise RuntimeError('experiment.launch.py: file(s) not found -- ' + ', '.join(missing))
    # Hardware guard (2026-11-07): the real robot runs its OWN Nav2 and AMCL
    # (mislocalized in the maze room). With no nav_namespace, the
    # coordinator's goals would go to the ROBOT's /navigate_to_pose and its
    # recovery would re-initialise the ROBOT's AMCL. Refuse.
    ns = LaunchConfiguration('nav_namespace').perform(context).strip('/')
    if os.environ.get('TIAGO_HARDWARE_ENV') == '1':
        raise RuntimeError(
            "experiment.launch.py: this shell is on the robot's own ROS network. Run it from a lab "
            'shell (container_setup/hardware/hardware_shell.sh, green TIAGO-LAB prompt): our processes '
            "on the robot's network flood the Wi-Fi, and goals could reach the robot's own navigation.")
    if os.environ.get('TIAGO_LAB_ENV') == '1' and not ns:
        raise RuntimeError('experiment.launch.py: in a lab shell (real robot), nav_namespace:=lab is required.')
    return []


def _stack(context, *args, **kwargs):
    """Keepout servers + coordinator (+ mock BCI), pointed at the right Nav2.

    nav_namespace empty (simulation, as before): the global Nav2.
    nav_namespace:=lab (real robot, isolated design -- see
    launch/hardware_nav.launch.py): our /lab Nav2, /lab/amcl_pose, and the
    private robot-time clock /lab/clock.
    """
    ns = LaunchConfiguration('nav_namespace').perform(context).strip('/')
    pre = f'/{ns}' if ns else ''
    lc_hw_std = LaunchConfiguration('hw_abort_std_m').perform(context).strip()
    use_sim_time = 'true' if ns else LaunchConfiguration('use_sim_time').perform(context)
    lc = lambda name: LaunchConfiguration(name)
    pkg_dir = get_package_share_directory('tiago_bci_experiment')

    group = []
    if ns:
        group.append(SetRemap(src='/clock', dst=f'{pre}/clock'))
    group.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'keepout_servers.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'mask_yaml_file': lc('mask_yaml_file'),
            'filter_info_yaml_file': lc('filter_info_yaml_file'),
        }.items()))
    group.append(Node(
        package='tiago_bci_experiment',
        executable='experiment_coordinator',
        name='experiment_coordinator',
        output='screen',
        remappings=[('/tf', f'{pre}/tf'), ('/tf_static', f'{pre}/tf_static')] if ns else [],
        parameters=[{
            'use_sim_time': use_sim_time == 'true',
            'waypoints_file': lc('waypoints_file'),
            'participant_id': lc('participant_id'),
            'session_id': lc('session_id'),
            'log_dir': trial_log_dir(pkg_dir),
            'decision_timeout_sec': lc('decision_timeout_sec'),
            'settling_time_sec': 1.0,
            'settling_vel_threshold': 0.03,
            'confidence_threshold': 0.65,
            'nav_action_name': f'{pre}/navigate_to_pose' if ns else 'navigate_to_pose',
            'amcl_pose_topic': f'{pre}/amcl_pose',
            'costmap_topic': f'{pre}/global_costmap/costmap',
            'relocalization_service_name': f'{pre}/reinitialize_global_localization',
            # Real robot (nav_namespace set): stop + abort on widening AMCL
            # uncertainty instead of only on total loss. See the coordinator.
            # slam_toolbox localizer's pose covariance reads 0.4-0.8 m even when
            # well aligned (2026-11-08), so with it the position limit is only a
            # gross-error backstop; the laser-alignment guard
            # (container_setup/hardware/localization_guard.py) is the real check.
            'hw_abort_std_m': (float(lc_hw_std) if lc_hw_std else 0.35) if ns else 0.0,
            'return_face_travel': bool(ns),
            # After a wrong turn: back out of the dead end to the corner
            # before the retry decision (2026-11-09, G6). Robot only.
            'wrong_turn_back_out': bool(ns),
            # robot_start_pose from the live map->base_footprint TF (needs the
            # /tf remap below). Robot only.
            'pose_from_tf': bool(ns),
            # Turn in place at GOAL before the return (2026-11-19). Robot only.
            'return_spin_first': bool(ns),
            # Last return hop backs up into START facing C1 (2026-11-21). Robot only.
            'return_backup_last': bool(ns),
            # Automatic pose recovery while held still (2026-11-21). Robot only.
            'auto_relocalize': bool(ns),
            'auto_relocalize_cmd': (f"python3 {_RELOC} --along 2.5 --across 1.5 --yaw 30 --apply "
                                    f"--ok 60 --good 85 --gain 25 --unique 8") if ns else '',
            # Departure gate on the guard's alignment (2026-11-20). Robot only.
            'alignment_topic': f'{pre}/alignment' if ns else '',
            'hw_abort_yaw_std_deg': 18.0 if ns else 0.0,
            'decision_topic': '/bci_decision',
            'control_cmd_topic': '/experiment/cmd',
            'state_topic': '/experiment/state',
            # Phase 10 trial-log schema: mask_yaml_file is required for
            # minimum_boundary_clearance_m to be tracked at all (builds
            # the clearance map at startup); map_version/
            # classifier_model_version are static identity fields
            # recorded on every row.
            'mask_yaml_file': lc('mask_yaml_file'),
            'map_version': lc('map_version'),
            'classifier_model_version': lc('classifier_model_version'),
        }]))
    group.append(Node(
        package='tiago_bci_experiment',
        executable='bci_decision_publisher',
        name='bci_decision_publisher',
        output='screen',
        condition=IfCondition(lc('start_bci_mock')),
        parameters=[{'decision_topic': '/bci_decision', 'mode': lc('bci_mode')}]))
    return [GroupAction(group, scoped=True)]


def generate_launch_description():
    pkg_dir = get_package_share_directory('tiago_bci_experiment')

    # Default flipped to six_corner_maze_map (2026-09-21) after 15/15 clean
    # baseline sweeps plus a fully-verified wrong-turn/correction mechanic
    # (see docs/protocols/phase_test_protocols.md's "Six-Corner Maze" section)
    # -- large_maze_map's own defaults are still available, just no longer
    # the default; pass waypoints_file/mask_yaml_file/map_version
    # explicitly to use it.
    #
    # Config defaults resolve to the LIVE src/config tree (this file is
    # symlinked into install/, so realpath lands in src/launch/), not the
    # install tree: install/ only gains a config file when the package is
    # rebuilt, and the six-corner files were added after the last build --
    # so the old install-relative defaults pointed at files that did not
    # exist (found 2026-09-23). The run scripts always passed src paths
    # explicitly, so no recorded result was affected.
    src_config = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config')
    if not os.path.isdir(src_config):
        src_config = os.path.join(pkg_dir, 'config')
    default_waypoints_file = os.path.join(src_config, 'waypoints', 'six_corner_waypoints.yaml')
    default_mask_file = os.path.join(src_config, 'keepout_masks', 'six_corner_keepout_mask.yaml')
    default_filter_info_file = os.path.join(src_config, 'keepout_masks', 'keepout_filter_info.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    waypoints_file = LaunchConfiguration('waypoints_file')
    mask_yaml_file = LaunchConfiguration('mask_yaml_file')
    filter_info_yaml_file = LaunchConfiguration('filter_info_yaml_file')
    participant_id = LaunchConfiguration('participant_id')
    session_id = LaunchConfiguration('session_id')
    start_bci_mock = LaunchConfiguration('start_bci_mock')
    bci_mode = LaunchConfiguration('bci_mode')
    map_version = LaunchConfiguration('map_version')
    classifier_model_version = LaunchConfiguration('classifier_model_version')
    decision_timeout_sec = LaunchConfiguration('decision_timeout_sec')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_waypoints_file = DeclareLaunchArgument('waypoints_file', default_value=default_waypoints_file)
    declare_mask_yaml_file = DeclareLaunchArgument('mask_yaml_file', default_value=default_mask_file)
    declare_filter_info_yaml_file = DeclareLaunchArgument('filter_info_yaml_file', default_value=default_filter_info_file)
    declare_participant_id = DeclareLaunchArgument('participant_id', default_value='SUBJECT_01')
    declare_session_id = DeclareLaunchArgument('session_id', default_value='SESSION_01')
    declare_start_bci_mock = DeclareLaunchArgument('start_bci_mock', default_value='false', description='Start mock BCI publisher node')
    declare_hw_abort_std = DeclareLaunchArgument('hw_abort_std_m', default_value='',
        description='Real robot: abort when localization position std dev exceeds this (m). Default 0.35; use 1.5 with the slam_toolbox localizer')
    declare_bci_mode = DeclareLaunchArgument('bci_mode', default_value='interactive', description="'interactive' or 'automated'")
    declare_map_version = DeclareLaunchArgument('map_version', default_value='six_corner_maze_map',
        description='Phase 10 trial-log identity field: which base map is in use')
    declare_classifier_model_version = DeclareLaunchArgument('classifier_model_version', default_value='KEYBOARD_OR_MOCK_BCI',
        description='Phase 10 trial-log identity field: real classifier version, or a label for keyboard/mock testing')
    declare_decision_timeout_sec = DeclareLaunchArgument('decision_timeout_sec', default_value='15.0',
        description='Seconds a decision window stays open before the trial is aborted as NO_DECISION. '
                     'Default matches a bounded real BCI response window; raise it for unhurried manual keyboard testing.')

    declare_nav_namespace = DeclareLaunchArgument('nav_namespace', default_value='',
        description="Empty for simulation. 'lab' on the real robot (isolated design): "
                    'targets /lab/navigate_to_pose, /lab/amcl_pose and the robot-time clock /lab/clock.')

    return LaunchDescription([
        declare_use_sim_time,
        declare_waypoints_file,
        declare_mask_yaml_file,
        declare_filter_info_yaml_file,
        declare_participant_id,
        declare_session_id,
        declare_start_bci_mock,
        declare_hw_abort_std,
        declare_bci_mode,
        declare_map_version,
        declare_classifier_model_version,
        declare_decision_timeout_sec,
        declare_nav_namespace,
        OpaqueFunction(function=_check_inputs),
        OpaqueFunction(function=_stack),
    ])
