# where do laser misses come from? per 20-deg sector: hits, % within 10 cm, median range, and misses closer than the map wall (=unmapped object, e.g. a person)
import math, time, numpy as np, rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener
rclpy.init(args=['--ros-args','-r','/tf:=/lab/tf','-r','/tf_static:=/lab/tf_static','-r','/clock:=/lab/clock','-p','use_sim_time:=true'])
n = rclpy.create_node('lab_miss_sectors', enable_rosout=False); b = Buffer(); TransformListener(b, n); g = {}
n.create_subscription(OccupancyGrid, '/lab/map', lambda m: g.__setitem__('map', m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan_raw', lambda m: g.__setitem__('scan', m), 10)
t0 = time.time(); tf = None
while time.time() - t0 < 10 and tf is None:
    rclpy.spin_once(n, timeout_sec=0.1)
    if 'map' in g and 'scan' in g:
        try: tf = b.lookup_transform('map', g['scan'].header.frame_id, Time())
        except Exception: pass
m, s = g['map'], g['scan']; i = m.info
occ = np.array(m.data).reshape(i.height, i.width) >= 65; dist = distance_transform_edt(~occ) * i.resolution
q = tf.transform.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); tx, ty = tf.transform.translation.x, tf.transform.translation.y
rows = {}
for k, r in enumerate(s.ranges):
    if not (math.isfinite(r) and s.range_min < r < s.range_max and r > 0.18): continue
    a = s.angle_min + k*s.angle_increment
    cx = int((tx + r*math.cos(yaw+a) - i.origin.position.x)/i.resolution); cy = int((ty + r*math.sin(yaw+a) - i.origin.position.y)/i.resolution)
    d = dist[cy, cx] if 0 <= cx < i.width and 0 <= cy < i.height else 9.9
    rows.setdefault(int(math.degrees(a)//20)*20, []).append((r, d))
print(f'robot laser at ({tx:.2f},{ty:.2f}) facing {math.degrees(yaw):.0f} deg; sector = angle from straight ahead (+ = left)')
for sec in sorted(rows):
    v = np.array(rows[sec]); print(f'  {sec:+4d}..{sec+20:+4d}: {len(v):3d} hits, {100*np.mean(v[:,1]<0.10):3.0f}% within 10 cm, median range {np.median(v[:,0]):4.1f} m, median miss {np.median(v[:,1]):.2f} m')
