import rclpy, time, math, statistics as st
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
rclpy.init(); n=Node('preflight'); S=[];O=[];I=[]
n.create_subscription(LaserScan,'/scan',S.append,Q); n.create_subscription(Odometry,'/odom',O.append,Q); n.create_subscription(Imu,'/imu_broadcaster/imu',I.append,Q)
b=Buffer(); l=TransformListener(b,n); t=time.time()
while time.time()-t<8: rclpy.spin_once(n,timeout_sec=0.1)
print(f'/scan {len(S)/8:.1f} Hz | /odom {len(O)/8:.1f} Hz | /imu {len(I)/8:.1f} Hz')
if O:
    v=[abs(o.twist.twist.linear.x) for o in O]; a,c=O[0].pose.pose.position,O[-1].pose.pose.position
    print('parado: |v| max %.4f m/s, deslocou %.4f m'%(max(v),math.hypot(a.x-c.x,a.y-c.y)))
if I: print('gyro z medio %.4f rad/s'%st.mean(i.angular_velocity.z for i in I))
for p,q in (('map','base_footprint'),('odom','base_footprint'),('base_footprint','lidar_link')):
    try: x=b.lookup_transform(p,q,rclpy.time.Time()).transform.translation; print('TF',p,q,'ok %.3f %.3f'%(x.x,x.y))
    except Exception as e: print('TF',p,q,'FALHOU',e)
for nome,s in (('+x',1),('-x',-1)):
    d=[]
    for m in S[-15:]:
        for i,r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min<=r<=m.range_max:
                a=m.angle_min+i*m.angle_increment; x,y=s*r*math.cos(a),r*math.sin(a)
                if x>0 and abs(y)<0.20: d.append(x)
    d.sort(); print(f'corredor {nome} (40 cm de largura): mais proximo '+(f'{d[0]:.2f} m, 5o pct {d[len(d)//20]:.2f} m, {len(d)} pontos' if d else 'nada visto'))
