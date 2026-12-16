import rclpy,time,math,statistics as st
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
rclpy.init(); n=Node('deriva'); O=[];W=[];I=[];J=[]
y=lambda m:(time.time(),math.degrees(2*math.atan2(m.pose.pose.orientation.z,m.pose.pose.orientation.w)))
n.create_subscription(Odometry,'/odom',lambda m:O.append(y(m)),Q); n.create_subscription(Odometry,'/diff_controller/odom',lambda m:W.append(y(m)),Q)
n.create_subscription(Imu,'/imu_broadcaster/imu',lambda m:I.append(m.angular_velocity.z),Q); n.create_subscription(JointState,'/joint_states',J.append,Q)
t=time.time()
while time.time()-t<60: rclpy.spin_once(n,timeout_sec=0.1)
for k,L in (('EKF /odom',O),('so rodas',W)):
    if len(L)>1: print(f'{k}: rumo {L[0][1]:.2f} -> {L[-1][1]:.2f} graus em {L[-1][0]-L[0][0]:.0f} s = {(L[-1][1]-L[0][1])/(L[-1][0]-L[0][0])*60:.1f} graus/min')
if len(I)>1: print(f'gyro z bruto: media {math.degrees(st.mean(I))*60:.1f} graus/min, ruido {math.degrees(st.pstdev(I)):.2f} graus/s')
if J: print('rodas desde o inicio (rad):',dict(zip(J[-1].name,[round(p,3) for p in J[-1].position])))
