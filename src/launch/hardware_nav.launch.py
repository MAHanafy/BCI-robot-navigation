"""
hardware_nav.launch.py -- mapping or navigation for the REAL TIAGo, run
entirely on THIS machine, with the robot left exactly as it is.

ISOLATED DESIGN (2026-11-07, after the first real connection)
-------------------------------------------------------------
The robot keeps running everything it boots with, including its own AMCL
and Nav2, which we may not stop. Its AMCL is mislocalized in the maze room
and its clock is ~50 h behind. So everything here runs in a private
namespace, `/lab`, on a private TF tree and a private clock, both fed by
container_setup/hardware/lab_bridge.py (started here):

  robot /tf (minus map->odom) --> /lab/tf        <-- our AMCL / slam_toolbox
  robot /tf_static            --> /lab/tf_static
  robot message stamps        --> /lab/clock      (our nodes: use_sim_time)
  /lab/cmd_vel (Nav2 output)  --> robot /cmd_vel  (speed-clamped)

All our nodes are /lab/<name> (/lab/amcl, /lab/controller_server, ...), so
they never collide with the robot's identically named ones; our map is
/lab/map, our action is /lab/navigate_to_pose. The robot's own navigation
is left idle -- nobody may send it goals while this runs, because its
controller also feeds /cmd_vel.

Same Nav2 as every simulation result: nav2_bringup's navigation_launch.py
and localization_launch.py with the patched nav_public_sim.yaml
(container_setup/patches/). Two deliberate differences, both applied to a
temporary copy of that file: speed caps (max_speed / max_turn) and the
namespace.

USAGE (in a hardware shell; launched by path, no rebuild needed)
----------------------------------------------------------------
Map the room (drive with the joystick; Nav2 is NOT started):
    ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py mode:=slam
  then save it:
    bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/save_lab_map.sh hardware_room

Navigate on a saved map:
    ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py \\
        map:=/home/user/exchange/tiago_ws/src/config/maps/hardware_room.yaml

Rehearse in Gazebo (with Gazebo's own navigation left RUNNING, like the
real robot):
    ... hardware_nav.launch.py map:=<sim map yaml> rehearsal:=true
"""
import copy
import os
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from nav2_common.launch import ReplaceString

_HERE = os.path.dirname(os.path.realpath(__file__))
_SRC = os.path.dirname(_HERE)
if not os.path.isdir(os.path.join(_SRC, 'tiago_bci_experiment', 'container_setup')):
    _SRC = '/home/user/exchange/tiago_ws/src'
_HW = os.path.join(_SRC, 'tiago_bci_experiment', 'container_setup', 'hardware')

DEFAULT_PARAMS = os.path.join(
    _SRC, 'tiago_bci_experiment', 'container_setup', 'patches',
    'pmb2_2dnav_nav_public_sim.yaml')


# PAL's own AMCL tuning for the real TIAGo (pal_navigation_cfg/presets/
# nav2_amcl/amcl_diff.yaml). Applied on hardware instead of the sim-tuned
# values. First G1 drive on the real robot (2026-11-07): with the sim values
# the heading uncertainty grew 1.7 -> 17.6 deg over 1.5 m of straight driving
# and to 40-63 deg after one quarter turn; laser-on-wall match fell from 65%
# to 11-28%. Main differences: odometry trusted 4x more (alpha1/alpha4), a
# filter update every 0.10 m instead of 0.25, and no random 'recovery'
# particles (which scatter guesses whenever the match is weak -- normal in an
# open room). laser_min_range stays at the sim's 0.18 m (self-occlusion).
PAL_REAL_AMCL = {
    'alpha1': 0.05, 'alpha2': 0.2, 'alpha3': 0.2, 'alpha4': 0.05,
    'max_particles': 5000, 'min_particles': 500,
    'update_min_a': 0.2, 'update_min_d': 0.1,
    'laser_likelihood_max_dist': 2.0,
    'recovery_alpha_fast': 0.0, 'recovery_alpha_slow': 0.0,
}


def _capped_params(src, max_speed, max_turn, start=None, amcl_profile='sim', spin_speed=None):
    """Copy of the validated params with speed caps applied."""
    with open(src) as f:
        p = yaml.safe_load(f)
    fp = p['controller_server']['ros__parameters']['FollowPath']
    fp['max_vel_x'] = max_speed
    fp['max_speed_xy'] = max_speed
    fp['max_vel_theta'] = max_turn
    vs = p.setdefault('velocity_smoother', {}).setdefault('ros__parameters', {})
    vs['max_velocity'] = [max_speed, 0.0, max_turn]
    vs['min_velocity'] = [-max_speed, 0.0, -max_turn]
    # Recovery behaviors bypass the velocity smoother. Without these, Nav2's
    # spin asks for 1.0 rad/s, lab_bridge clamps it, and the behavior fights
    # the clamp (8 recoveries on one leg in the 2026-11-07 rehearsal).
    bs = p.setdefault('behavior_server', {}).setdefault('ros__parameters', {})
    bs['max_rotational_vel'] = max_turn
    bs['min_rotational_vel'] = min(0.4, 0.8 * max_turn)
    # Turns in place (the coordinator's spin before each return hop, and Nav2's
    # spin recovery) run slower than driving turns: at 0.6 rad/s the scan
    # matcher made 0.4-2.7 m / 20 deg jumps right after the 180 deg turn at
    # GOAL (19 Nov). spin_speed:=0 keeps the old behaviour.
    if spin_speed:
        bs['max_rotational_vel'] = min(spin_speed, max_turn)
        bs['min_rotational_vel'] = min(0.2, 0.8 * bs['max_rotational_vel'])
    # Gentle starts (2026-11-20): the default 2.5 m/s^2 / 3.2 rad/s^2 take the base
    # from rest to full speed in 0.1-0.2 s. On the lab's soft floor mat the wheels
    # then slip or the robot sticks (laser vs wheels: up to 60 deg / 0.4 m of
    # odometry error in the first 2 s after a stop, 18 s stuck once), and facing
    # open space the localizer can't absorb that and jumps. 0.3 m/s^2 reaches
    # 0.25 m/s in ~0.8 s.
    vs['max_accel'] = [0.3, 0.0, 0.8]
    vs['max_decel'] = [-0.5, 0.0, -1.2]
    fp.update({'acc_lim_x': 0.3, 'acc_lim_theta': 0.8, 'decel_lim_x': -0.5, 'decel_lim_theta': -1.2})
    bs['rotational_acc_lim'] = 0.8
    if amcl_profile == 'pal_real':
        p['amcl']['ros__parameters'].update(PAL_REAL_AMCL)
    if start is not None:
        # AMCL starts at the maze's START. On the real map START is not (0,0):
        # slam_toolbox aligns its map with odometry, whose zero is wherever
        # the robot was powered on (2026-11-07).
        am = p['amcl']['ros__parameters']
        am['set_initial_pose'] = True
        am['initial_pose'] = {'x': float(start['x']), 'y': float(start['y']), 'z': 0.0,
                              'yaw': float(start['yaw'])}
    out = tempfile.NamedTemporaryFile('w', prefix='lab_nav_params_', suffix='.yaml', delete=False)
    yaml.safe_dump(p, out)
    out.close()
    return out.name, p


PAL_XML = '/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml'


def _bridge_cyclone_config(robot_domain, lab_domain, robot_ip, iface, rehearsal):
    """One Cyclone config with a <Domain> per network, for lab_bridge only.

    Robot domain: PAL's own robot-connection config (pal_connection_cli's
    get_cyclone_config_str: Wi-Fi interface + robot as unicast peer). In a
    rehearsal the 'robot' is Gazebo on this machine, so PAL's plain loopback
    config. Lab domain: PAL's plain loopback-only config.
    """
    if rehearsal:
        robot = ET.parse(PAL_XML).getroot()
        robot.find('./Domain').set('Id', str(robot_domain))
    else:
        old = os.environ.get('CYCLONEDDS_URI')
        os.environ['CYCLONEDDS_URI'] = PAL_XML
        try:
            from pal_connection_cli.api import get_cyclone_config_str
            robot = ET.fromstring(get_cyclone_config_str(robot_ip, iface, str(robot_domain)))
        finally:
            if old is None:
                os.environ.pop('CYCLONEDDS_URI', None)
            else:
                os.environ['CYCLONEDDS_URI'] = old
    lab = copy.deepcopy(ET.parse(PAL_XML).getroot().find('./Domain'))
    lab.set('Id', str(lab_domain))
    robot.append(lab)
    return ET.tostring(robot, encoding='unicode')


def _launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    map_yaml = LaunchConfiguration('map').perform(context).strip()
    params_src = LaunchConfiguration('params_file').perform(context)
    ns = LaunchConfiguration('ns').perform(context).strip('/')
    rehearsal = LaunchConfiguration('rehearsal').perform(context).lower() == 'true'
    rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    max_speed = float(LaunchConfiguration('max_speed').perform(context))
    max_turn = float(LaunchConfiguration('max_turn').perform(context))

    if mode not in ('nav', 'slam'):
        raise RuntimeError(f"mode must be 'nav' or 'slam', got '{mode}'")
    if not ns:
        raise RuntimeError('ns must not be empty: an un-namespaced stack would collide with '
                           "the robot's own /amcl, /map and /navigate_to_pose")
    if mode == 'nav' and not os.path.isfile(map_yaml):
        raise RuntimeError(f"mode:=nav needs map:=<map .yaml> (got '{map_yaml}'). Build one with mode:=slam.")
    if not os.path.isfile(params_src):
        raise RuntimeError(f'params_file not found: {params_src}')
    # Our stack must run on the PRIVATE lab network (lab_env.sh), never on the
    # robot's: dozens of our processes on the robot's DDS domain flooded the
    # Wi-Fi (2026-11-07). Only lab_bridge joins the robot's domain.
    lab_domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    if rehearsal:
        robot_domain = int(LaunchConfiguration('robot_domain').perform(context) or 1)
    else:
        if os.environ.get('TIAGO_LAB_ENV') != '1':
            raise RuntimeError('Run this from a lab shell (container_setup/hardware/hardware_shell.sh, green '
                               '"TIAGO-LAB" prompt), or pass rehearsal:=true for Gazebo.')
        robot_domain = int(os.environ['TIAGO_ROBOT_DOMAIN'])
    if lab_domain == robot_domain:
        raise RuntimeError(f'This shell is on the robot\'s own domain ({robot_domain}). Use a lab shell.')
    bridge_cfg = _bridge_cyclone_config(
        robot_domain, lab_domain, os.environ.get('TIAGO_ROBOT_IP', '10.68.0.1'),
        os.environ.get('TIAGO_WIFI_IFACE', 'wlp130s0f0'), rehearsal)
    if not rehearsal and (max_speed > 0.5 or max_turn > 1.0):
        raise RuntimeError(f'Refused on hardware: max_speed {max_speed} (limit 0.5 m/s), '
                           f'max_turn {max_turn} (limit 1.0 rad/s).')

    start = None
    wp_file = LaunchConfiguration('waypoints_file').perform(context).strip()
    if mode == 'nav':
        if wp_file:
            if not os.path.isfile(wp_file):
                raise RuntimeError(f'waypoints_file not found: {wp_file}')
            with open(wp_file) as f:
                start = yaml.safe_load(f)['waypoints']['START']
        elif not rehearsal:
            raise RuntimeError('On hardware, pass waypoints_file:=<..._waypoints.yaml> so AMCL starts '
                               "at the maze's START (the map's (0,0) is not START).")
    amcl_profile = LaunchConfiguration('amcl_profile').perform(context).strip() or (
        'sim' if rehearsal else 'pal_real')
    if amcl_profile not in ('sim', 'pal_real'):
        raise RuntimeError(f"amcl_profile must be 'sim' or 'pal_real', got '{amcl_profile}'")
    spin_speed = float(LaunchConfiguration('spin_speed').perform(context) or 0)
    params, pdict = _capped_params(params_src, max_speed, max_turn, start, amcl_profile, spin_speed)
    # Real robot: its laser stamps run ~60 ms late vs odometry (lab_bridge.py
    # docstring). Gazebo's stamps are exact, so no shift in a rehearsal.
    so = LaunchConfiguration('scan_time_offset').perform(context).strip()
    scan_offset = float(so) if so else (0.0 if rehearsal else -0.060)
    bringup = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    lab_clock = f'/{ns}/clock'

    actions = [LogInfo(msg=(
        f'[hardware_nav] mode={mode} ns=/{ns} rehearsal={rehearsal} '
        f'lab domain {lab_domain} (this machine only), robot domain {robot_domain} via lab_bridge, '
        f'speed cap {max_speed} m/s, {max_turn} rad/s' + (f' map={map_yaml}' if mode == 'nav' else '')
        + f' AMCL profile={amcl_profile}, scan time offset {scan_offset * 1000:+.0f} ms'
        + (f" AMCL start=({start['x']:.2f}, {start['y']:.2f}, {start['yaw']:.2f} rad)" if start else '')))]

    # Laser odometry (2026-11-20): the base slips on the lab mat, so on the real robot
    # odom->base_footprint comes from scan matching (laser_odom_node.py) and the
    # robot's wheel-odometry transform is not relayed. odom_source:=wheels reverts.
    odom_source = LaunchConfiguration('odom_source').perform(context).strip().lower()
    laser_odom = (odom_source == 'laser') and mode == 'nav' and not rehearsal
    actions.append(LogInfo(msg=f'[hardware_nav] odometry source: {"laser (laser_odom_node.py)" if laser_odom else "wheels"}'))
    # 1. The bridge: the only process on the robot's network. System clock, not remapped.
    actions.append(ExecuteProcess(
        cmd=['python3', os.path.join(_HW, 'lab_bridge.py'),
             '--robot-domain', str(robot_domain), '--lab-domain', str(lab_domain)]
            + (['--drop-wheel-odom-tf'] if laser_odom else []) + ['--ros-args',
             '-p', f'ns:={ns}',
             '-p', f'max_linear:={max_speed + 0.05:.2f}',
             '-p', f'max_angular:={max_turn + 0.2:.2f}',
             '-p', f'scan_time_offset:={scan_offset}'],
        additional_env={'CYCLONEDDS_URI': bridge_cfg},
        name='lab_bridge', output='screen'))
    if laser_odom:
        actions.append(ExecuteProcess(
            cmd=['python3', os.path.join(_HW, 'laser_odom_node.py')],
            additional_env={'LAB_NS': ns}, name='laser_odom', output='screen'))

    # 2. Everything else: private clock, private namespace.
    # PushRosNamespace is REQUIRED: Humble's nav2_bringup launch files use
    # their `namespace` argument only as the params-file root key and do not
    # namespace the nodes themselves. Without this push, "our" nodes start as
    # /controller_server, /map_server, ... -- the robot's own names (found in
    # the 2026-11-07 rehearsal, where they also got no parameters).
    stack = [PushRosNamespace(ns), SetRemap(src='/clock', dst=lab_clock)]
    if mode == 'slam':
        # Started directly (not via nav2_bringup's slam_launch.py, which does
        # not namespace slam_toolbox and would put map->odom on the ROBOT's /tf).
        slam_params = dict(pdict['slam_toolbox']['ros__parameters'])
        slam_params['use_sim_time'] = True
        # Hardware mapping (2026-11-08 remap): keep a scan every 0.2 m / 0.2 rad
        # instead of 0.5 / 0.5, so a ~10 x 8 m maze area gets dense coverage
        # from every direction; laser range matches the real sensor (10 m).
        if not rehearsal:
            slam_params.update({'minimum_travel_distance': 0.2, 'minimum_travel_heading': 0.2,
                                'map_update_interval': 2.0, 'max_laser_range': 10.0})
        # Map refresh (2026-11-19): continue an existing pose graph instead of a new
        # map, so the map frame (and the keepout mask, waypoints and tape positions
        # in it) stays the same while today's furniture is added. The robot must be
        # parked on START of waypoints_file.
        cont = LaunchConfiguration('continue_map').perform(context).strip()
        if cont:
            graph = cont[:-len('.posegraph')] if cont.endswith('.posegraph') else cont
            if not os.path.isfile(graph + '.posegraph'):
                raise RuntimeError(f'continue_map:={cont}: {graph}.posegraph not found')
            wpf = LaunchConfiguration('waypoints_file').perform(context).strip()
            if not wpf or not os.path.isfile(wpf):
                raise RuntimeError('continue_map needs waypoints_file:=<waypoints yaml> (robot parked on its START)')
            start = yaml.safe_load(open(wpf))['waypoints']['START']
            slam_params.update({'mode': 'mapping', 'map_file_name': graph,
                                'map_start_pose': [float(start['x']), float(start['y']), float(start['yaw'])]})
        stack.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', output='screen',
            parameters=[slam_params],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'),
                        ('/map', 'map'), ('/map_metadata', 'map_metadata')]))
    else:
        common = {'namespace': ns, 'params_file': params,
                  'use_sim_time': 'true', 'autostart': 'true'}
        localizer = LaunchConfiguration('localizer').perform(context).strip().lower()
        if localizer == 'slam':
            # Scan-matching localization (2026-11-08): AMCL with this front-only
            # 190-deg laser lost track after every turn on the spot (180 deg at
            # 0.65 rad/s: 14-40% of hits on the map, +-0.6-0.8 m), and no AMCL
            # tuning fixed it. slam_toolbox's localization mode matches each scan
            # against the saved pose graph (<map>.posegraph/.data, saved with the
            # map) and publishes map->odom, the map, and its pose -- remapped to
            # amcl_pose so the coordinator's checks and the hardware
            # localization stop keep working unchanged.
            graph = os.path.splitext(map_yaml)[0]
            if not os.path.isfile(graph + '.posegraph'):
                raise RuntimeError(f'localizer:=slam needs {graph}.posegraph (serialize it while mapping)')
            lp = dict(pdict['slam_toolbox']['ros__parameters'])
            lp.update({'use_sim_time': True, 'mode': 'localization', 'map_file_name': graph,
                       'max_laser_range': 10.0, 'minimum_travel_distance': 0.1,
                       'minimum_travel_heading': 0.1, 'map_update_interval': 5.0,
                       'scan_buffer_size': 10, 'transform_publish_period': 0.02})
            # Strict localization (2026-11-20): near START the laser sees few mapped
            # walls and the localizer made single large wrong corrections (+19 deg;
            # 1-2.7 m), matching scans up to 8 m away. Strict: search only +-1 m,
            # accept only strong matches, prefer the wheel odometry. 'default' reverts.
            if LaunchConfiguration('localizer_profile').perform(context).strip().lower() != 'default':
                lp.update({'loop_search_space_dimension': 2.0, 'loop_search_maximum_distance': 2.0,
                           'loop_match_minimum_response_coarse': 0.5, 'loop_match_minimum_response_fine': 0.6,
                           'correlation_search_space_dimension': 0.4,
                           'distance_variance_penalty': 1.0, 'angle_variance_penalty': 2.0})
                # Narrow angle search (2026-11-21): twice, right after a long turn in place
                # (180 deg on START, 178 deg at GOAL), the first update moved the pose by 21 deg,
                # the edge of the default +-0.349 rad search. Laser odometry keeps the heading
                # within a few degrees, so +-6 deg cannot make that jump; a full-round replay was
                # as good or better (p10 alignment 72% vs 69%, one fewer jump).
                lp['coarse_search_angle_offset'] = 0.105
                # Ignore returns closer than this for localization (2026-11-20): the maze
                # boundary near START is a mesh net with desks behind it, which gives a
                # laser random returns scan to scan. The guard keeps the full scan.
                near = float(LaunchConfiguration('localizer_min_range').perform(context) or 0)
                if near > 0:
                    lp['min_laser_range'] = near
            if start:
                lp['map_start_pose'] = [float(start['x']), float(start['y']), float(start['yaw'])]
            stack.append(Node(
                package='slam_toolbox', executable='localization_slam_toolbox_node',
                name='slam_toolbox', output='screen', parameters=[lp],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('/map', 'map'),
                            ('/map_metadata', 'map_metadata'), ('pose', 'amcl_pose'),
                            ('/pose', 'amcl_pose'), ('/initialpose', 'initialpose')]))
        else:
            stack.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, 'localization_launch.py')),
                launch_arguments={**common, 'map': map_yaml}.items()))
        stack.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'navigation_launch.py')),
            launch_arguments=common.items()))

    if rviz:
        cfg = ReplaceString(
            source_file=os.path.join(get_package_share_directory('nav2_bringup'),
                                     'rviz', 'nav2_namespaced_view.rviz'),
            replacements={'<robot_namespace>/scan': '/scan_raw',
                          '<robot_namespace>/robot_description': '/robot_description',
                          '<robot_namespace>': f'/{ns}'})
        stack.append(Node(
            package='rviz2', executable='rviz2', name='lab_rviz', output='log',
            arguments=['-d', cfg],
            parameters=[{'use_sim_time': True}],
            remappings=[('/tf', f'/{ns}/tf'), ('/tf_static', f'/{ns}/tf_static'),
                        ('/goal_pose', f'/{ns}/goal_pose'),
                        ('/initialpose', f'/{ns}/initialpose'),
                        ('/clicked_point', f'/{ns}/clicked_point')]))

    actions.append(GroupAction(stack, scoped=True))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='nav',
                              description="'slam' to map with the joystick (no Nav2), 'nav' to localize + navigate"),
        DeclareLaunchArgument('map', default_value='', description='Map .yaml for mode:=nav'),
        DeclareLaunchArgument('odom_source', default_value='laser',
                              description="real robot: 'laser' (scan-matching odometry, default since 2026-11-20) or 'wheels'"),
        DeclareLaunchArgument('localizer_min_range', default_value='1.2',
                              description='strict profile: laser returns closer than this (m) are ignored by the localizer'),
        DeclareLaunchArgument('localizer_profile', default_value='strict',
                              description="localizer:=slam: 'strict' (small, odometry-consistent corrections only) or 'default'"),
        DeclareLaunchArgument('spin_speed', default_value='0.3',
                              description='Turn-in-place speed for spin behaviours, rad/s (0 = same as max_turn)'),
        DeclareLaunchArgument('continue_map', default_value='',
                              description="mode:=slam: continue this pose graph (path without .posegraph) "
                                          "instead of a new map; robot parked on waypoints_file's START"),
        DeclareLaunchArgument('localizer', default_value='amcl',
                              description="mode:=nav localization: 'amcl', or 'slam' (slam_toolbox scan matching on <map>.posegraph)"),
        DeclareLaunchArgument('scan_time_offset', default_value='',
                              description='Seconds added to laser stamps by lab_bridge (default -0.060 on hardware, 0 in rehearsal)'),
        DeclareLaunchArgument('amcl_profile', default_value='',
                              description="'pal_real' (PAL's real-TIAGo AMCL tuning; default on hardware) or 'sim'"),
        DeclareLaunchArgument('waypoints_file', default_value='',
                              description="mode:=nav: AMCL starts at this file's START (required on hardware)"),
        DeclareLaunchArgument('params_file', default_value=DEFAULT_PARAMS,
                              description='Nav2 params (default: the patched nav_public_sim.yaml every sim result used)'),
        DeclareLaunchArgument('ns', default_value='lab', description='Private namespace for everything we run'),
        DeclareLaunchArgument('max_speed', default_value='0.25', description='Linear speed cap, m/s (hardware max 0.5)'),
        # 1.0 rad/s, not lower: at 0.5 rad/s the six-corner maze's tight C4/C5
        # turns stalled ("Failed to make progress", 11 recoveries, 300 s abort);
        # at 1.0 the identical run was clean (2026-11-07 rehearsals).
        DeclareLaunchArgument('max_turn', default_value='0.6', description='Turn-rate cap, rad/s (hardware max 1.0). 0.6 since 2026-11-08: turning on the spot at 1.0 blurred AMCL past the hardware localization stop'),
        DeclareLaunchArgument('rehearsal', default_value='false',
                              description="'true' only for a Gazebo rehearsal (skips the robot-connection check)"),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz on the private TF tree'),
        DeclareLaunchArgument('robot_domain', default_value='1',
                              description="Rehearsal only: the stand-in robot's domain (Gazebo shells use PAL's default, 1)"),
        OpaqueFunction(function=_launch_setup),
    ])
