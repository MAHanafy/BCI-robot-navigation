#!/usr/bin/env python3
"""
robot_preflight_check.py -- READ-ONLY inventory of the real TIAGo, run
from this machine before launching laptop-side navigation.

WHAT IT DOES NOT DO
-------------------
It never publishes a topic, never sets a parameter, never calls a service
that changes anything, and never logs in to the robot. It subscribes,
reads the ROS graph, and makes read-only queries (GetParameters,
ListControllers). Running it cannot move the robot or change its
configuration. (Like any ROS process it does briefly appear on the
network as a participant; its /rosout and parameter services are
disabled so even that footprint is minimal.)

WHAT IT ANSWERS
---------------
 1. Can this machine see the robot at all?          (DDS discovery)
 2. Is the robot's OWN navigation/localization up?   (must be stopped
    before ours starts: duplicate /amcl, /controller_server and two
    map->odom publishers is the failure mode)
 3. Are the topics the validated sim config expects really there?
       /scan_raw  LaserScan   (AMCL + both costmaps + slam_toolbox)
       /mobile_base_controller/odom  Odometry
       /cmd_vel   with twist_mux subscribed (where Nav2's output lands)
       /tf, /tf_static, and odom->base_footprint, laser frame -> base
 4. What does the real laser look like vs. sim? (sim: 0.05-10.0 m,
    +/-110 deg, 666 beams) -- range/FOV/beam count/valid %.
 5. Clock offset between robot and this machine (TF lookups fail with
    "extrapolation into the future" when this is large).
 6. twist_mux's navigation input: topic, timeout, priority (read-only).
 7. Controllers loaded in controller_manager (read-only list).
 8. If the robot's own costmaps ARE running: which filters they carry
    (the original plan's Phase 3 read-only keepout inventory).

Run it BEFORE starting anything on this machine -- if our own Nav2 is
already up, its nodes are indistinguishable by name from the robot's.

USAGE (in a hardware shell -- see hardware_shell.sh)
----------------------------------------------------
    python3 /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/robot_preflight_check.py
    ... --listen 10          # sample topics for 10 s instead of 6
    ... --out-dir /some/dir  # where the report is saved

Exit code: 0 = no FAIL items, 1 = at least one FAIL.
A copy of the report (text + JSON) is written to
/home/user/exchange/tiago_ws/hardware_checks/logs/ by default.
"""
import argparse
import json
import math
import os
import statistics
import subprocess
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

SCAN_TOPIC = '/scan_raw'
ODOM_TOPIC = '/mobile_base_controller/odom'
CMD_TOPIC = '/cmd_vel'

# Nodes whose presence means a navigation/localization stack is already
# running. Ours will start nodes with these exact names.
NAV_NODE_NAMES = {
    'amcl', 'map_server', 'map_saver', 'bt_navigator', 'controller_server',
    'planner_server', 'behavior_server', 'smoother_server',
    'velocity_smoother', 'waypoint_follower', 'slam_toolbox',
    'global_costmap', 'local_costmap', 'lifecycle_manager_navigation',
    'lifecycle_manager_localization', 'lifecycle_manager_slam',
    'costmap_filter_info_server', 'filter_mask_server',
    'lifecycle_manager_costmap_filters', 'experiment_coordinator',
}

SIM_BASELINE = {'range_min': 0.05, 'range_max': 10.0,
                'fov_deg': 220.0, 'beams': 666}

PASS, WARN, FAIL, INFO = 'PASS', 'WARN', 'FAIL', 'INFO'


class Report:
    def __init__(self):
        self.items = []

    def add(self, level, title, detail=''):
        self.items.append({'level': level, 'title': title, 'detail': detail})

    @property
    def failed(self):
        return any(i['level'] == FAIL for i in self.items)

    def render(self):
        out = []
        for i in self.items:
            out.append(f"[{i['level']:<4}] {i['title']}")
            if i['detail']:
                for line in i['detail'].rstrip().split('\n'):
                    out.append(f"         {line}")
        return '\n'.join(out)


class Sampler(Node):
    """Passive listener: scan, odom, tf, tf_static, clock."""

    def __init__(self):
        super().__init__('tiago_preflight_readonly',
                         enable_rosout=False,
                         start_parameter_services=False)
        self.scans, self.scan_rx, self.odoms, self.odom_rx = [], [], [], []
        self.tf_edges = {}          # (parent, child) -> count on /tf
        self.tf_static_edges = set()
        self.clock_msgs = 0

        self.create_subscription(LaserScan, SCAN_TOPIC, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self._on_tf,
                                 QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(
            TFMessage, '/tf_static', self._on_tf_static,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.cmd_msgs = 0
        self.create_subscription(Twist, CMD_TOPIC, self._on_cmd, 10)

    def _on_cmd(self, _m):
        self.cmd_msgs += 1

    def _on_scan(self, m):
        self.scans.append(m)
        self.scan_rx.append(time.time())

    def _on_odom(self, m):
        self.odoms.append(m)
        self.odom_rx.append(time.time())

    def _on_tf(self, m):
        for t in m.transforms:
            k = (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))
            self.tf_edges[k] = self.tf_edges.get(k, 0) + 1

    def _on_tf_static(self, m):
        for t in m.transforms:
            self.tf_static_edges.add((t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/')))

    def _on_clock(self, _m):
        self.clock_msgs += 1


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def rate(rx):
    if len(rx) < 2:
        return 0.0
    return (len(rx) - 1) / (rx[-1] - rx[0])


def local_nav_processes():
    """Nav-like processes running on THIS machine (in this container)."""
    hits = set()
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        for exe in ('amcl', 'bt_navigator', 'controller_server', 'planner_server',
                    'map_server', 'slam_toolbox', 'velocity_smoother'):
            if f'/{exe} ' in cmd or cmd.endswith(f'/{exe}'):
                hits.add(exe)
    return hits


def wifi_gateway(iface):
    try:
        out = subprocess.run(['ip', '-4', 'route', 'show', 'dev', iface],
                             capture_output=True, text=True, timeout=3).stdout
        for line in out.splitlines():
            parts = line.split()
            if parts[:1] == ['default'] and 'via' in parts:
                return parts[parts.index('via') + 1]
        # hotspot without a default route (never-default=yes): robot is
        # conventionally the .1 of the subnet
        for line in out.splitlines():
            if '/' in line.split()[0] and 'src' in line:
                net = line.split()[0].split('/')[0].split('.')
                return '.'.join(net[:3] + ['1'])
    except Exception:
        pass
    return None


def ping_stats(host):
    try:
        out = subprocess.run(['ping', '-c', '10', '-i', '0.2', '-W', '1', host],
                             capture_output=True, text=True, timeout=15).stdout
    except Exception as e:
        return None, f'ping unavailable ({e})'
    loss = next((l for l in out.splitlines() if 'packet loss' in l), '').strip()
    rtt = next((l for l in out.splitlines() if l.startswith('rtt') or 'round-trip' in l), '').strip()
    return loss, rtt


def get_params(node, target, names, timeout=3.0):
    cli = node.create_client(GetParameters, f'{target}/get_parameters')
    try:
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        req = GetParameters.Request()
        req.names = names
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            return None
        vals = {}
        for n, v in zip(names, fut.result().values):
            # ParameterValue: pick whichever field is set by type
            t = v.type
            vals[n] = {1: v.bool_value, 2: v.integer_value, 3: v.double_value,
                       4: v.string_value, 9: list(v.string_array_value)}.get(t)
        return vals
    finally:
        node.destroy_client(cli)


def list_controllers(node, timeout=3.0):
    try:
        from controller_manager_msgs.srv import ListControllers
    except ImportError:
        return None
    for cm in ('/controller_manager',):
        cli = node.create_client(ListControllers, f'{cm}/list_controllers')
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                continue
            fut = cli.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
            if fut.done() and fut.result() is not None:
                return [(c.name, c.state) for c in fut.result().controller]
        finally:
            node.destroy_client(cli)
    return None


def tf_path_exists(edges, frm, to):
    """Is there a parent chain from `frm` up to `to`?"""
    parent_of = {c: p for (p, c) in edges}
    cur, seen = frm, set()
    while cur and cur not in seen:
        if cur == to:
            return True
        seen.add(cur)
        cur = parent_of.get(cur)
    return False


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--listen', type=float, default=6.0, help='seconds to sample topics (default 6)')
    ap.add_argument('--discovery', type=float, default=6.0, help='seconds to wait for discovery (default 6)')
    ap.add_argument('--out-dir', default='/home/user/exchange/tiago_ws/hardware_checks/logs')
    ap.add_argument('--rehearsal', action='store_true',
                    help='checking a Gazebo stand-in on this machine: skip robot-connection checks')
    args = ap.parse_args()

    R = Report()
    facts = {'time': datetime.now().isoformat(timespec='seconds')}

    # ---- 0. environment --------------------------------------------------
    env = {k: os.environ.get(k, '') for k in
           ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'TIAGO_HARDWARE_ENV',
            'PAL_ROBOT_CONNECTED', 'TIAGO_ROBOT_IP')}
    facts['env'] = env
    iface = os.environ.get('TIAGO_WIFI_IFACE', 'wlp130s0f0')
    connected = '1' in (env['TIAGO_HARDWARE_ENV'], env['PAL_ROBOT_CONNECTED'])
    if args.rehearsal:
        R.add(INFO, f"REHEARSAL: checking a stand-in on this machine (domain {env['ROS_DOMAIN_ID']}); "
                    'robot-connection checks skipped')
    elif not connected:
        R.add(FAIL, 'This shell is not connected to the robot',
              "PAL's default DDS config is loopback-only. Use hardware_shell.sh, or\n"
              'source container_setup/hardware/hardware_env.sh, then re-run.')
    else:
        R.add(PASS, f"Connected DDS config: robot {env['TIAGO_ROBOT_IP'] or '?'} via {iface}, "
                    f"ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']}")

    if not args.rehearsal:
        robot = env['TIAGO_ROBOT_IP'] or wifi_gateway(iface)
        facts['robot_ip'] = robot
        if robot:
            loss, rtt = ping_stats(robot)
            facts['ping'] = {'loss': loss, 'rtt': rtt}
            lvl = PASS if loss and loss.split('%')[0].split()[-1] == '0' else WARN
            R.add(lvl, f'Wi-Fi link to robot ({robot} via {iface})', f'{loss}\n{rtt}')
        else:
            R.add(WARN, f'No IPv4 route on {iface}',
                  'Is the Wi-Fi joined to the robot hotspot? (host: nmcli connection up tiago-128-Hotspot)')

    rclpy.init()
    node = Sampler()
    try:
        # ---- 1. discovery ------------------------------------------------
        t0 = time.time()
        while time.time() - t0 < args.discovery:
            rclpy.spin_once(node, timeout_sec=0.2)
        nodes = [(n, ns) for n, ns in node.get_node_names_and_namespaces()
                 if n != node.get_name()]
        topics = dict(node.get_topic_names_and_types())
        facts['node_count'] = len(nodes)
        facts['nodes'] = sorted(f"{ns.rstrip('/')}/{n}" for n, ns in nodes)
        facts['topics'] = {t: ty for t, ty in sorted(topics.items())}
        if not nodes:
            R.add(FAIL, 'Discovery: no other ROS nodes visible',
                  'Robot on and booted? Wi-Fi joined? ROS_DOMAIN_ID really the robot\'s?\n'
                  '(wrong domain = silence, no error; see hardware_env.sh to re-detect)\n'
                  'Also: host firewall (ufw) blocking UDP 7400+?')
        else:
            R.add(PASS, f'Discovery: {len(nodes)} nodes, {len(topics)} topics visible')

        # ---- 2. what navigation is running? --------------------------------
        # Isolated design (2026-11-07): the robot's OWN nav/localization is
        # expected to be running and is left untouched; ours runs under /lab
        # on a private TF tree (launch/hardware_nav.launch.py, lab_bridge.py).
        robot_nav = sorted({n for n, ns_ in nodes if n in NAV_NODE_NAMES and not ns_.startswith('/lab')})
        lab_nav = sorted({f"{ns_.rstrip('/')}/{n}" for n, ns_ in nodes if ns_.startswith('/lab')})
        facts['robot_nav_nodes'] = robot_nav
        facts['lab_nodes'] = lab_nav
        if robot_nav:
            R.add(INFO, "Robot's own navigation is running (expected, left untouched): " + ', '.join(robot_nav),
                  'Ours runs isolated under /lab. Nobody may send goals to the robot\'s own\n'
                  'navigation (WebGUI / robot RViz) while ours runs: both feed /cmd_vel.')
        else:
            R.add(INFO, "Robot's own navigation is not running")
        if lab_nav:
            R.add(WARN, f'Our /lab stack is already running ({len(lab_nav)} nodes)',
                  'Fine if you launched it on purpose; otherwise stop it before starting a new one.')

        # ---- 3. topics the validated config expects -----------------------
        def has(topic, typ):
            # Count only OTHER publishers: this node's own subscriptions also
            # put the topic name in the graph (bug found on first real run).
            return typ in topics.get(topic, []) and node.count_publishers(topic) > 0

        for topic, typ in ((SCAN_TOPIC, 'sensor_msgs/msg/LaserScan'),
                           (ODOM_TOPIC, 'nav_msgs/msg/Odometry'),
                           ('/tf', 'tf2_msgs/msg/TFMessage'),
                           ('/tf_static', 'tf2_msgs/msg/TFMessage')):
            R.add(PASS if has(topic, typ) else FAIL, f'Topic {topic} ({typ.split("/")[-1]})',
                  '' if has(topic, typ) else 'Missing -- the sim-validated nav config reads this exact topic.')

        scans_all = sorted(t for t, ty in topics.items() if 'sensor_msgs/msg/LaserScan' in ty)
        facts['laser_topics'] = scans_all
        R.add(INFO, 'All LaserScan topics: ' + (', '.join(scans_all) or 'none'))

        cmd_subs = node.get_subscriptions_info_by_topic(CMD_TOPIC)
        cmd_pubs = node.get_publishers_info_by_topic(CMD_TOPIC)
        sub_names = sorted({s.node_name for s in cmd_subs})
        pub_names = sorted({p.node_name for p in cmd_pubs})
        facts['cmd_vel'] = {'subscribers': sub_names, 'publishers': pub_names}
        if 'twist_mux' in sub_names:
            R.add(PASS, f'{CMD_TOPIC} is read by twist_mux (Nav2 output will be muxed, joystick overrides)')
        elif sub_names:
            R.add(WARN, f'{CMD_TOPIC} subscribers: {", ".join(sub_names)} (no twist_mux)',
                  'Nav2 output would bypass the mux -- confirm the joystick can still override.')
        else:
            R.add(FAIL, f'Nothing subscribes to {CMD_TOPIC}',
                  'Nav2 publishes here; with no subscriber the robot would never move.')
        if pub_names:
            R.add(INFO, f'{CMD_TOPIC} publishers (normally idle): {", ".join(pub_names)}')

        for kw in ('emergency', 'estop', 'e_stop', 'bumper', 'battery', 'is_charging', 'joy_priority'):
            hits = sorted(t for t in topics if kw in t)
            if hits:
                facts.setdefault('safety_topics', []).extend(hits)
        if facts.get('safety_topics'):
            R.add(INFO, 'Safety-related topics: ' + ', '.join(sorted(set(facts['safety_topics']))))

        # ---- 4/5. sample the live data -----------------------------------
        t0 = time.time()
        while time.time() - t0 < args.listen:
            rclpy.spin_once(node, timeout_sec=0.1)

        sim_clock = node.clock_msgs > 0
        facts['sim_clock_detected'] = sim_clock
        facts['cmd_vel_msgs_during_listen'] = node.cmd_msgs
        if node.cmd_msgs and not lab_nav:
            R.add(FAIL, f'The robot is being driven right now: {node.cmd_msgs} {CMD_TOPIC} messages in {args.listen:.0f} s',
                  "Something (the robot's own navigation, a teleop tool) is commanding the base.\n"
                  'Find and stop that before launching ours.')
        elif not node.cmd_msgs:
            R.add(PASS, f'{CMD_TOPIC} is quiet (0 messages in {args.listen:.0f} s)')

        if node.scans:
            s = node.scans[-1]
            fov = math.degrees(s.angle_max - s.angle_min)
            valid = [sum(1 for r in m.ranges if math.isfinite(r) and m.range_min <= r <= m.range_max)
                     / max(1, len(m.ranges)) for m in node.scans]
            facts['laser'] = {
                'frame_id': s.header.frame_id, 'hz': round(rate(node.scan_rx), 2),
                'range_min': s.range_min, 'range_max': s.range_max,
                'fov_deg': round(fov, 1), 'beams': len(s.ranges),
                'valid_pct': round(100 * statistics.mean(valid), 1)}
            L = facts['laser']
            diffs = []
            if abs(L['range_max'] - SIM_BASELINE['range_max']) > 0.5:
                diffs.append(f"range_max {L['range_max']:.1f} m vs sim {SIM_BASELINE['range_max']:.1f}")
            if abs(L['fov_deg'] - SIM_BASELINE['fov_deg']) > 5:
                diffs.append(f"FOV {L['fov_deg']:.0f} deg vs sim {SIM_BASELINE['fov_deg']:.0f}")
            if L['beams'] != SIM_BASELINE['beams']:
                diffs.append(f"{L['beams']} beams vs sim {SIM_BASELINE['beams']}")
            R.add(PASS if L['hz'] > 5 else WARN,
                  f"Laser {SCAN_TOPIC}: {L['hz']} Hz, frame '{L['frame_id']}', "
                  f"{L['range_min']:.2f}-{L['range_max']:.1f} m, {L['fov_deg']:.0f} deg, "
                  f"{L['beams']} beams, {L['valid_pct']}% valid returns",
                  ('Differs from sim: ' + '; '.join(diffs)) if diffs else 'Matches the sim laser.')
            if L['valid_pct'] < 50:
                R.add(WARN, f"Only {L['valid_pct']}% of beams see anything from this pose",
                      'Open room: run diagnostics/laser_visibility_check.py at START, mid-legs, GOAL.')
        elif has(SCAN_TOPIC, 'sensor_msgs/msg/LaserScan'):
            R.add(FAIL, f'{SCAN_TOPIC} exists but no messages arrived in {args.listen:.0f} s')

        if node.odoms:
            o = node.odoms[-1]
            v = math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y)
            facts['odom'] = {'hz': round(rate(node.odom_rx), 2), 'frame_id': o.header.frame_id,
                             'child_frame_id': o.child_frame_id, 'speed': round(v, 3)}
            ok = o.header.frame_id.lstrip('/') == 'odom' and o.child_frame_id.lstrip('/') in (
                'base_footprint', 'base_link')
            R.add(PASS if ok else WARN,
                  f"Odometry: {facts['odom']['hz']} Hz, {o.header.frame_id} -> {o.child_frame_id}, "
                  f"speed {v:.3f} m/s")
        elif has(ODOM_TOPIC, 'nav_msgs/msg/Odometry'):
            R.add(FAIL, f'{ODOM_TOPIC} exists but no messages arrived')

        # TF
        edges = set(node.tf_edges) | node.tf_static_edges
        facts['tf_dynamic'] = sorted(f'{p}->{c}' for p, c in node.tf_edges)
        facts['tf_static_count'] = len(node.tf_static_edges)
        if ('map', 'odom') in node.tf_edges:
            R.add(INFO, "The robot's own localization publishes map -> odom on /tf",
                  'Expected. lab_bridge drops it from our private /lab/tf; ours never sees it.')
        else:
            R.add(INFO, 'No map -> odom on the robot /tf')
        odom_ok = tf_path_exists(edges, 'base_footprint', 'odom') or tf_path_exists(edges, 'base_link', 'odom')
        R.add(PASS if odom_ok else FAIL, 'TF odom -> base present' if odom_ok else 'TF odom -> base MISSING')
        if node.scans:
            lf = node.scans[-1].header.frame_id.lstrip('/')
            ok = tf_path_exists(edges, lf, 'base_link') or tf_path_exists(edges, lf, 'base_footprint')
            R.add(PASS if ok else FAIL, f"TF laser frame '{lf}' -> base " + ('present' if ok else 'MISSING'))

        # clock offset
        if sim_clock:
            R.add(INFO, '/clock is being published (simulation) -- clock-offset check skipped')
        else:
            offs = [rx - stamp_s(m.header) for m, rx in zip(node.scans, node.scan_rx)] + \
                   [rx - stamp_s(m.header) for m, rx in zip(node.odoms, node.odom_rx)]
            if offs:
                med, lo = statistics.median(offs), min(offs)
                facts['clock_offset_s'] = {'median': round(med, 4), 'min': round(lo, 4)}
                ahead = 'behind' if med > 0 else 'ahead of'
                R.add(INFO, f'Robot clock is {abs(med)/3600:.2f} h {ahead} this machine',
                      'Handled: our stack runs on robot time via lab_bridge (/lab/clock).')
                jitter = med - lo
                if jitter > 0.3:
                    R.add(WARN, f'Link latency spread {jitter*1000:.0f} ms', 'Wi-Fi is slow or congested.')
                else:
                    R.add(PASS, f'Link latency spread {jitter*1000:.0f} ms')

        # ---- 6. twist_mux (read-only) ------------------------------------
        mux = [(n, ns) for n, ns in nodes if n == 'twist_mux']
        if mux:
            n, ns = mux[0]
            path = f"{ns.rstrip('/')}/{n}"
            names = ['topics.navigation.topic', 'topics.navigation.timeout',
                     'topics.navigation.priority', 'topics.joystick.priority',
                     'locks.joystick.topic']
            vals = get_params(node, path, names)
            facts['twist_mux'] = vals
            if vals is None:
                R.add(WARN, 'twist_mux parameters unreadable (service did not answer)')
            else:
                R.add(INFO, 'twist_mux: ' + ', '.join(f'{k}={v}' for k, v in vals.items()))
                t = vals.get('topics.navigation.topic')
                if t and t.lstrip('/') != CMD_TOPIC.lstrip('/'):
                    R.add(FAIL, f"twist_mux navigation input is '{t}', not {CMD_TOPIC}",
                          'Nav2 output would go nowhere; remap velocity_smoother output to this topic.')

        # ---- 7. controllers (read-only) ----------------------------------
        ctrls = list_controllers(node)
        if ctrls is not None:
            facts['controllers'] = ctrls
            base = [s for n, s in ctrls if n == 'mobile_base_controller']
            R.add(PASS if base == ['active'] else WARN,
                  f"mobile_base_controller: {base[0] if base else 'not loaded'}",
                  'All controllers: ' + ', '.join(f'{n}({s})' for n, s in ctrls))

        # ---- 8. robot costmap filters, only if its nav is up --------------
        for cm in ('global_costmap', 'local_costmap'):
            cands = [f"{ns.rstrip('/')}/{n}" for n, ns in nodes if n == cm]
            for path in cands:
                vals = get_params(node, path, ['filters', 'plugins'])
                if vals is not None:
                    facts.setdefault('robot_costmaps', {})[path] = vals
                    R.add(INFO, f'{path}: plugins={vals.get("plugins")} filters={vals.get("filters") or "[] (NO keepout)"}')

    finally:
        node.destroy_node()
        rclpy.shutdown()

    text = ('=' * 66 + '\n TIAGo PRE-FLIGHT (read-only)   ' + facts['time'] + '\n' + '=' * 66 +
            '\n' + R.render() + '\n' + '-' * 66 + '\n' +
            (' RESULT: FAIL -- fix the FAIL items before launching navigation.'
             if R.failed else ' RESULT: no FAIL items.') + '\n')
    print('\n' + text)

    try:
        os.makedirs(args.out_dir, exist_ok=True)
        stem = os.path.join(args.out_dir, 'preflight_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
        with open(stem + '.txt', 'w') as f:
            f.write(text)
        with open(stem + '.json', 'w') as f:
            json.dump({'items': R.items, 'facts': facts}, f, indent=2, default=str)
        # docker exec runs as root; hand the files back to the workspace owner
        try:
            st = os.stat(os.path.dirname(os.path.abspath(args.out_dir)))
            for pth in (args.out_dir, stem + '.txt', stem + '.json'):
                os.chown(pth, st.st_uid, st.st_gid)
        except OSError:
            pass
        print(f' saved: {stem}.txt / .json')
    except OSError as e:
        print(f' (could not save report: {e})')

    return 1 if R.failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
