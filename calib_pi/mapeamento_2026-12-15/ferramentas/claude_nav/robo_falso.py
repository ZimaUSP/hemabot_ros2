# Robo simulado: integra /diff_controller/cmd_vel_unstamped e gera odom, TF, scan (raycast no mapa) e rodas.
import rclpy,math,sys,time,yaml,numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan,Imu,JointState
from tf2_ros import TransformBroadcaster
from PIL import Image
y=yaml.safe_load(open(sys.argv[1])); g=np.array(Image.open(sys.argv[1].replace('.yaml','.pgm')))[::-1]<90; r=y['resolution']; ox,oy=y['origin'][:2]
rclpy.init(); n=Node('robo_falso'); X=[.25,-.44,-.066]; o=[0.,0.,0.]; v=[0.,0.,0.]; w=[0.,0.]
P=n.create_publisher(Odometry,'/odom',10); S=n.create_publisher(LaserScan,'/scan',Q); I=n.create_publisher(Imu,'/imu_broadcaster/imu',10); J=n.create_publisher(JointState,'/joint_states',10); b=TransformBroadcaster(n)
def c(m): v[:]=[m.linear.x,max(-.3,min(.3,m.angular.z)),time.time()]
n.create_subscription(Twist,'/diff_controller/cmd_vel_unstamped',c,1); u=[0.,0.]
def passo():
    t=[v[0],v[1]] if time.time()-v[2]<.5 else [0,0]; u[0]+=max(-.05,min(.05,t[0]-u[0])); u[1]+=max(-.1,min(.1,t[1]-u[1])); d=.05
    for p in (X,o): p[0]+=u[0]*d*math.cos(p[2]); p[1]+=u[0]*d*math.sin(p[2]); p[2]+=u[1]*d
    w[0]+=(u[0]-u[1]*.0845)*d/.0332; w[1]+=(u[0]+u[1]*.0845)*d/.0332; s=n.get_clock().now().to_msg()
    m=Odometry(); m.header.stamp=s; m.header.frame_id='odom'; m.child_frame_id='base_footprint'; m.pose.pose.position.x,m.pose.pose.position.y=o[0],o[1]; m.pose.pose.orientation.z,m.pose.pose.orientation.w=math.sin(o[2]/2),math.cos(o[2]/2); m.twist.twist.linear.x,m.twist.twist.angular.z=float(u[0]),float(u[1]); P.publish(m)
    t=TransformStamped(); t.header=m.header; t.child_frame_id='base_footprint'; t.transform.translation.x,t.transform.translation.y=o[0],o[1]; t.transform.rotation=m.pose.pose.orientation; b.sendTransform(t)
    i=Imu(); i.header.stamp=s; i.header.frame_id='imu_link'; i.angular_velocity.z=-float(u[1]); I.publish(i)
    j=JointState(); j.header.stamp=s; j.name=['right_wheel_joint','left_wheel_joint']; j.position=list(map(float,w)); J.publish(j)
A=np.radians(np.arange(-179,181)); R=np.arange(.15,10,r/2)
def scan():
    a=X[2]+A; lx=X[0]+.063*math.cos(X[2])-.0095*math.sin(X[2]); ly=X[1]+.063*math.sin(X[2])+.0095*math.cos(X[2])
    i=((lx+np.outer(np.cos(a),R)-ox)/r).astype(int); k=((ly+np.outer(np.sin(a),R)-oy)/r).astype(int); f=(i>=0)&(k>=0)&(i<g.shape[1])&(k<g.shape[0]); h=np.zeros_like(f); h[f]=g[k[f],i[f]]
    q=np.where(h.any(1),R[h.argmax(1)],np.inf); m=LaserScan(); m.header.stamp=n.get_clock().now().to_msg(); m.header.frame_id='lidar_link'; m.angle_min=float(A[0]); m.angle_max=float(A[-1]); m.angle_increment=math.radians(1); m.range_min=.15; m.range_max=12.; m.scan_time=.13; m.ranges=[float(z) for z in q]; S.publish(m)
n.create_timer(.05,passo); n.create_timer(.13,scan)
try: rclpy.spin(n)
except BaseException: pass
print('robo simulado terminou em x %.2f y %.2f rumo %.1f'%(X[0],X[1],math.degrees(X[2])),flush=True)
