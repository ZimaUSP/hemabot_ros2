import rclpy,time,sys,os
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Imu
rclpy.init(); n=Node('aviso_imu'); pai=os.getppid(); u=[time.time()]; ruim=False
n.create_subscription(Imu,'/imu_broadcaster/imu',lambda m:u.__setitem__(0,time.time()),Q)
def d(s): sys.stdout.write('\r\n'+s+'\r\n'); sys.stdout.flush()
try:
    while os.getppid()==pai:
        rclpy.spin_once(n,timeout_sec=.1); f=time.time()-u[0]
        if f>.5 and not ruim: ruim=True; d('\a*** IMU SEM DADOS: SOLTE A TECLA E ESPERE ***')
        elif f<.2 and ruim: ruim=False; d('--- IMU voltou: espere 4 s e pode seguir ---')
except BaseException: pass
