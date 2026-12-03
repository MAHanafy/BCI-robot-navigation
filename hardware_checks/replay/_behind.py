import sqlite3, math, sys, numpy as np
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
db=sqlite3.connect(sys.argv[1]); c=db.cursor()
tops={r[1]:r[0] for r in c.execute('select id,name from topics')}
T0,T1=float(sys.argv[2]),float(sys.argv[3])
SX,SY,H=-0.924,13.996,-2.78539
def y2(q): return 2*math.atan2(q.z,q.w)
def comp(a,b): return (a[0]+math.cos(a[2])*b[0]-math.sin(a[2])*b[1], a[1]+math.sin(a[2])*b[0]+math.cos(a[2])*b[1], a[2]+b[2])
mo=ob=None; marks=[]; last=None
q=f"select topic_id,timestamp,data from messages where topic_id in ({tops['/lab/tf']},{tops['/scan_raw']}) and timestamp between {T0*1e9} and {T1*1e9} order by timestamp"
try:
  for tid,ts,data in c.execute(q):
    if tid==tops['/lab/tf']:
        for t in deserialize_message(data,TFMessage).transforms:
            p=(t.transform.translation.x,t.transform.translation.y,y2(t.transform.rotation))
            if t.header.frame_id=='map': mo=p
            elif t.child_frame_id=='base_footprint': ob=p
    elif mo and ob:
        s=deserialize_message(data,LaserScan); rp=comp(mo,ob); last=(ts/1e9,rp)
        lp=comp(rp,(0.202,0,0))
        r=np.array(s.ranges); a=lp[2]+s.angle_min+s.angle_increment*np.arange(len(r))
        ok=np.isfinite(r)&(r>0.05)&(r<3.0)
        px=lp[0]+r[ok]*np.cos(a[ok]); py=lp[1]+r[ok]*np.sin(a[ok])
        for x,y in zip(px,py): marks.append((ts/1e9,x,y))
except sqlite3.DatabaseError as e: print('db',e)
t,rp=last
dx,dy=rp[0]-SX,rp[1]-SY
ra=dx*math.cos(H)+dy*math.sin(H); rs=-dx*math.sin(H)+dy*math.cos(H)
print(f'robot at stop t={t:.1f}: along {ra:.2f} m, side {rs:+.2f} m, heading off {math.degrees(math.atan2(math.sin(H-rp[2]),math.cos(H-rp[2]))):+.1f} deg')
hits={}
for ts,x,y in marks:
    dx,dy=x-SX,y-SY; a=dx*math.cos(H)+dy*math.sin(H); s=-dx*math.sin(H)+dy*math.cos(H)
    if abs(x-rp[0])<1.5 and abs(y-rp[1])<1.5 and a<ra+0.1 and a>ra-1.0 and abs(s-rs)<0.6:
        k=(round(a,1),round(s,1)); hits.setdefault(k,[]).append(ts)
for k in sorted(hits): print(f'hit along {k[0]:.1f} side {k[1]:+.1f}: {len(hits[k])} readings, first {min(hits[k]):.1f} last {max(hits[k]):.1f}')
print('total marks behind within 0.6 m of path:', sum(len(v) for v in hits.values()))
