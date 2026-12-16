import rclpy,sys,math,time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,Buffer,TransformListener
rclpy.init(); n=Node('tfodom'); b=TransformBroadcaster(n); B=Buffer(); L=TransformListener(B,n); f=open(sys.argv[1],'w',buffering=1); f.write('t,alvo,x,y,yaw\n'); u=[time.time()+25]
def o(m):
    u[0]=time.time(); t=TransformStamped(); t.header=m.header; t.child_frame_id='base_footprint'; p=m.pose.pose; t.transform.translation.x=p.position.x; t.transform.translation.y=p.position.y; t.transform.rotation=p.orientation; b.sendTransform(t)
    try: k=B.lookup_transform('map','odom',rclpy.time.Time()).transform
    except Exception: return
    a=2*math.atan2(k.rotation.z,k.rotation.w); x,y=p.position.x,p.position.y
    f.write('%.3f,map,%.4f,%.4f,%.5f\n'%(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,k.translation.x+math.cos(a)*x-math.sin(a)*y,k.translation.y+math.sin(a)*x+math.cos(a)*y,a+2*math.atan2(p.orientation.z,p.orientation.w)))
n.create_subscription(Odometry,'/odom',o,Q)
while time.time()-u[0]<4: rclpy.spin_once(n,timeout_sec=.1)
