import math, time, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
rclpy.init(args=['--ros-args','-r','/tf:=/lab/tf','-r','/tf_static:=/lab/tf_static','-r','/clock:=/lab/clock','-p','use_sim_time:=true'])
n = rclpy.create_node('lab_pose_vs_tf', enable_rosout=False); b = Buffer(); TransformListener(b, n)
g = {}
n.create_subscription(PoseWithCovarianceStamped, '/lab/amcl_pose', lambda m: g.__setitem__('p', m),
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
yaw = lambda q: math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
t0 = time.time()
while time.time()-t0 < 6: rclpy.spin_once(n, timeout_sec=0.1)
p = g['p']; tf = b.lookup_transform('map', 'base_footprint', Time())
print(f"amcl_pose stamp {p.header.stamp.sec}.{p.header.stamp.nanosec//1000000:03d}  x {p.pose.pose.position.x:.3f} y {p.pose.pose.position.y:.3f} yaw {yaw(p.pose.pose.orientation):.1f}")
print(f"tf map->base   now {n.get_clock().now().nanoseconds/1e9:.3f}  x {tf.transform.translation.x:.3f} y {tf.transform.translation.y:.3f} yaw {yaw(tf.transform.rotation):.1f}")
for nm in ('resample_interval','update_min_a','update_min_d','alpha1','alpha2'):
    pass
