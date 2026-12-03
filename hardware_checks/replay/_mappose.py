import sqlite3, math, sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db=sqlite3.connect(sys.argv[1]); c=db.cursor()
tops={r[0]:(r[1],r[2]) for r in c.execute('select id,name,type from topics')}
print({v[0] for v in tops.values()})
t0,t1=float(sys.argv[2])*1e9,float(sys.argv[3])*1e9
want=[i for i,(n,ty) in tops.items() if n in ('/lab/tf','/lab/amcl_pose','/lab/pose')]
TF=get_message('tf2_msgs/msg/TFMessage')
last=0
try:
  for tid,ts,data in c.execute(f'select topic_id,timestamp,data from messages where topic_id in ({",".join(map(str,want))}) and timestamp between {t0} and {t1} order by timestamp'):
    n,ty=tops[tid]
    if n=='/lab/tf':
      m=deserialize_message(data,TF)
      for tr in m.transforms:
        if tr.header.frame_id=='map' and ts-last>0.5e9:
          q=tr.transform.rotation; y=math.degrees(2*math.atan2(q.z,q.w)); last=ts
          print(f"{ts/1e9:.1f} map->odom {tr.transform.translation.x:+.3f} {tr.transform.translation.y:+.3f} {y:+.1f}")
except sqlite3.DatabaseError as e: print('db',e)
