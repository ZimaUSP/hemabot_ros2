import rclpy, time, sys, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
rclpy.init(); n=Node('mede_mapa'); M=[]; S=[]
n.create_subscription(OccupancyGrid,'/map',lambda m:M.append((time.time(),m)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan,'/scan',lambda m:S.append(m),qos_profile_sensor_data)
b=Buffer(); l=TransformListener(b,n); t=time.time()
while time.time()-t<22: rclpy.spin_once(n,timeout_sec=0.2)
print('scans',len(S),'| mapas recebidos',len(M))
for a,c in (('map','odom'),('base_footprint','lidar_link')):
    try:
        x=b.lookup_transform(a,c,rclpy.time.Time()).transform; print(f'TF {a}->{c}: x={x.translation.x:.3f} y={x.translation.y:.3f} z={x.translation.z:.3f} qz={x.rotation.z:.3f}')
    except Exception as e: print(f'TF {a}->{c}: FALHOU {e}')
if M:
    m=M[-1][1]; i=m.info; d=m.data
    print(f'mapa {i.width}x{i.height} celulas a {i.resolution:.2f} m | ocupadas {sum(v>=65 for v in d)} | livres {sum(0<=v<65 for v in d)} | desconhecidas {sum(v<0 for v in d)}')
    with open(sys.argv[1],'wb') as f:
        f.write(b'P5\n%d %d\n255\n'%(i.width,i.height))
        for y in range(i.height-1,-1,-1): f.write(bytes(205 if v<0 else 0 if v>=65 else 254 for v in d[y*i.width:(y+1)*i.width]))
