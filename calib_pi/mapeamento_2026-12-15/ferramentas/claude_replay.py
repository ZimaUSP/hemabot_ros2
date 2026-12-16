import rclpy,sys,math,copy,time,json
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
V=[1000.0,0.2,0.05,0.01]; rclpy.init(); n=Node('replay'); pub=[n.create_publisher(Odometry,f'/rodas{i}',20) for i in range(4)]
log={i:[] for i in range(5)}; ult=[time.time()]
y=lambda m:2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w); T=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def w(m):
    ult[0]=time.time(); log[4].append((T(m),m.pose.pose.position.x,m.pose.pose.position.y,y(m)))
    for p,v in zip(pub,V): k=copy.deepcopy(m); k.twist.covariance[35]=v; p.publish(k)
n.create_subscription(Odometry,'/diff_controller/odom',w,Q)
for i in range(4): n.create_subscription(Odometry,f'/ekf{i}/out',lambda m,i=i:log[i].append((T(m),m.pose.pose.position.x,m.pose.pose.position.y,y(m))),Q)
t=time.time()
while len(log[4])<1 and time.time()-t<30 or log[4] and time.time()-ult[0]<3: rclpy.spin_once(n,timeout_sec=.1)
for i in range(5):
    s=log[i]; 
    if not s: print('EKF',i,'sem saida'); continue
    u=[s[0][3]]
    for a in s[1:]: u.append(u[-1]+math.remainder(a[3]-u[-1],2*math.pi))
    x,yy=s[-1][1]-s[0][1],s[-1][2]-s[0][2]; c,k=math.cos(u[0]),math.sin(u[0])
    print('%-16s x %+.2f y %+.2f giro acumulado %+7.1f (final %+.1f) n=%d'%('so rodas' if i==4 else 'EKF cov=%g'%V[i],c*x+k*yy,-k*x+c*yy,math.degrees(u[-1]-u[0]),math.degrees(math.remainder(u[-1]-u[0],2*math.pi)),len(s)))
json.dump(log,open(sys.argv[1],'w'))
