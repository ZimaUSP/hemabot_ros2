import rclpy,time,math,sys,numpy as np
from rclpy.node import Node
from rclpy.qos import *
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from scipy.ndimage import distance_transform_edt as edt
rclpy.init(); n=Node('acha_pose'); M=[];S=[];A=[]
tl=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(OccupancyGrid,'/map',M.append,tl); n.create_subscription(LaserScan,'/scan',S.append,qos_profile_sensor_data); n.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',A.append,tl)
pub=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',1)
def roda(t):
    f=time.time()+t
    while time.time()<f: rclpy.spin_once(n,timeout_sec=.1)
roda(6); assert M and len(S)>5,('sem dados',len(M),len(S))
m=M[-1]; g=np.array(m.data).reshape(m.info.height,m.info.width); r=m.info.resolution; ox,oy=m.info.origin.position.x,m.info.origin.position.y
dist=edt(g<65)*r; s=S[-1]; a=s.angle_min+np.arange(len(s.ranges))*s.angle_increment; B=np.array([x.ranges for x in S if len(x.ranges)==len(a)],float); B[~np.isfinite(B)]=np.nan
k=np.isfinite(B).sum(0)>=2; q=np.full(len(a),np.nan); q[k]=np.nanmedian(B[:,k],0); k=np.isfinite(q)&(q>.3)&(q<8); P=np.c_[q*np.cos(a),q*np.sin(a)][k]+[.063,.0095]
def sc(x,y,t,w,P=P):
    c,i=math.cos(t),math.sin(t); X=c*P[:,0]-i*P[:,1]+x; Y=i*P[:,0]+c*P[:,1]+y; u=np.floor((X-ox)/r).astype(int); v=np.floor((Y-oy)/r).astype(int); ok=(u>=0)&(v>=0)&(u<g.shape[1])&(v<g.shape[0]); d=np.full(len(P),1.); d[ok]=dist[v[ok],u[ok]]; return np.exp(-(d/w)**2).mean(),(d<=.15).mean()
vs,us=np.where((g>=0)&(g<25)); C=[(ox+(u+.5)*r,oy+(v+.5)*r) for u,v in zip(us,vs) if u%2==0 and v%2==0]
L=sorted(((sc(x,y,math.radians(t),.2,P[::3])[0],x,y,math.radians(t)) for x,y in C for t in range(-180,180,6)),reverse=True)
F=[]
for h in L[:25]:
    z=list(h[1:]);cur=sc(*z,.12)[0];st=[.1,.1,.05]
    while st[0]>.006:
        e=False
        for i in range(3):
            for sg in(1,-1):
                w=list(z);w[i]+=sg*st[i];c=sc(*w,.12)[0]
                if c>cur: cur,z,e=c,w,True
        if not e: st=[b/2 for b in st]
    F.append((cur,z))
F.sort(key=lambda f:-f[0]); b=F[0]; alt=[f for f in F if math.hypot(f[1][0]-b[1][0],f[1][1]-b[1][1])>.4 or abs(math.remainder(f[1][2]-b[1][2],2*math.pi))>.4]
fit=sc(*b[1],.12)[1]; print('posicao: x %.2f y %.2f rumo %.1f | nota %.2f, %.0f%% dos pontos a ate 15 cm da parede (%d pts)'%(b[1][0],b[1][1],math.degrees(b[1][2]),b[0],fit*100,len(P))); print('segunda opcao:','nota %.2f %s'%(alt[0][0],[round(v,2) for v in alt[0][1]]) if alt else 'nenhuma')
if '--define' in sys.argv and fit>.6 and (not alt or alt[0][0]<b[0]-.1):
    p=PoseWithCovarianceStamped(); p.header.frame_id='map'; p.header.stamp=n.get_clock().now().to_msg(); x,y,t=b[1]; p.pose.pose.position.x=x;p.pose.pose.position.y=y;p.pose.pose.orientation.z=math.sin(t/2);p.pose.pose.orientation.w=math.cos(t/2)
    p.pose.covariance[0]=p.pose.covariance[7]=.04;p.pose.covariance[35]=.03; pub.publish(p); roda(4)
    if A: o=A[-1].pose; print('AMCL: x %.2f y %.2f rumo %.1f | incerteza %.2f m'%(o.pose.position.x,o.pose.position.y,math.degrees(2*math.atan2(o.pose.orientation.z,o.pose.orientation.w)),math.sqrt(max(o.covariance[0],o.covariance[7]))))
    else: print('AMCL sem pose')
