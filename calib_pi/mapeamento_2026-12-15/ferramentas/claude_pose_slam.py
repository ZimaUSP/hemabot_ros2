import rclpy,sys,time,math
from rclpy.node import Node
from tf2_ros import Buffer,TransformListener
rclpy.init(); n=Node('pose_slam'); b=Buffer(); l=TransformListener(b,n); f=open(sys.argv[1],'w',buffering=1); f.write('t,alvo,x,y,yaw\n')
def g():
    for a in ('map','odom'):
        try: t=b.lookup_transform(a,'base_footprint',rclpy.time.Time())
        except Exception: continue
        q=t.transform.rotation;p=t.transform.translation
        f.write('%.3f,%s,%.4f,%.4f,%.5f\n'%(t.header.stamp.sec+t.header.stamp.nanosec*1e-9,a,p.x,p.y,2*math.atan2(q.z,q.w)))
n.create_timer(.1,g)
try: rclpy.spin(n)
except BaseException: pass
