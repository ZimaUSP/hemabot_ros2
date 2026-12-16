import os
# Envia UM destino a DIST metros a frente (frente = -x) e vigia a execucao. Exige parada_teclado liberada.
import rclpy,math,time,sys,signal
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data as Q
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from geometry_msgs.msg import PoseStamped,Twist
from sensor_msgs.msg import LaserScan,Imu,JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import Buffer,TransformListener
DIST=float(sys.argv[1]); SO_PLANO='--plano' in sys.argv; TMAX=DIST/.06+6
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO); n=Node('vai1m'); B=Buffer(); L=TransformListener(B,n); D={}; T={}
def sub(t,k,c,q=Q): n.create_subscription(t,c,lambda m:(D.__setitem__(k,m),T.__setitem__(k,time.time())),q)
sub(LaserScan,'scan','/scan');sub(Imu,'imu','/imu_broadcaster/imu');sub(JointState,'j','/joint_states');sub(Odometry,'odom','/odom');sub(Bool,'lib','/parada/liberado',1);sub(Twist,'cmd','/diff_controller/cmd_vel_unstamped',1)
Z=n.create_publisher(Twist,'/cmd_vel_joy',1); nav=ActionClient(n,NavigateToPose,'navigate_to_pose'); pl=ActionClient(n,ComputePathToPose,'compute_path_to_pose')
def gira(t):
    f=time.time()+t
    while time.time()<f: rclpy.spin_once(n,timeout_sec=.02)
def espera(f,t):
    e=time.time()+t
    while not f.done() and time.time()<e: rclpy.spin_once(n,timeout_sec=.05)
    return f.result() if f.done() else None
def pose(a='map'):
    q=B.lookup_transform(a,'base_footprint',rclpy.time.Time()).transform; return q.translation.x,q.translation.y,2*math.atan2(q.rotation.z,q.rotation.w)
def frente(m):
    d=sorted(-x*math.cos(m.angle_min+i*m.angle_increment) for i,x in enumerate(m.ranges) if math.isfinite(x) and x>=m.range_min and abs(x*math.sin(m.angle_min+i*m.angle_increment))<.14); d=[x for x in d if x>0]; return d[1] if len(d)>1 else 99.
def rodas(): return dict(zip(D['j'].name,D['j'].position))
def para(*_): raise KeyboardInterrupt
for s in(signal.SIGINT,signal.SIGTERM,signal.SIGHUP): signal.signal(s,para)
gira(4)
freshness = {'scan': .7, 'imu': .4, 'j': .5, 'odom': .5}
discovery_deadline = time.time() + 26
while any(k not in T or time.time()-T[k] > age for k,age in freshness.items()) and time.time() < discovery_deadline:
    gira(.1)
falta=[k for k,age in freshness.items() if k not in T or time.time()-T[k] > age]
if falta: sys.exit(f'sem dados: {falta}')
p=pose(); g=PoseStamped(); g.header.frame_id='map'; g.pose.position.x=p[0]-DIST*math.cos(p[2]); g.pose.position.y=p[1]-DIST*math.sin(p[2]); g.pose.orientation.z=math.sin(p[2]/2); g.pose.orientation.w=math.cos(p[2]/2)
print('partida x %.2f y %.2f rumo %.1f | destino x %.2f y %.2f | livre a frente %.2f m'%(*p[:2],math.degrees(p[2]),g.pose.position.x,g.pose.position.y,frente(D['scan'])),flush=True)
if not pl.wait_for_server(10): sys.exit('planejador fora do ar')
a=ComputePathToPose.Goal(); a.goal=g; h=espera(pl.send_goal_async(a),5); q=espera(h.get_result_async(),10) if h and h.accepted else None; pts=q.result.path.poses if q else []
if len(pts)<2: sys.exit('SEM ROTA')
c=[(x.pose.position.x,x.pose.position.y) for x in pts]; comp=sum(math.dist(u,w) for u,w in zip(c,c[1:])); desv=max(abs(-math.sin(p[2])*(x-p[0])+math.cos(p[2])*(y-p[1])) for x,y in c); print('rota: %.2f m, %d pontos, desvio lateral max %.0f cm'%(comp,len(c),100*desv),flush=True)
if comp>DIST*1.25 or desv>.25: sys.exit('rota nao e reta: nao vou executar')
if SO_PLANO: sys.exit(0)
if frente(D['scan'])<DIST+.35: sys.exit('sem espaco livre a frente')
if not nav.wait_for_server(10): sys.exit('navegador fora do ar')
print('READY TO ASK OPERATOR: sensors and route checked; waiting for confirmation in chat', flush=True)
chat_deadline = time.time()+600
while not os.path.exists('/home/hemabot/hemabot_ros2/calib_pi/nav2_2026-12-15_codex/tentativa_20261215_204950/operator_ready'):
    rclpy.spin_once(n, timeout_sec=.05)
    if time.time() > chat_deadline: sys.exit('operator did not confirm readiness')
    if any(time.time()-T[k] > age for k,age in freshness.items()): sys.exit('sensor data became stale while waiting for confirmation')
with open('/home/hemabot/hemabot_ros2/calib_pi/nav2_2026-12-15_codex/release_enabled', 'w') as release_file: release_file.write('operator confirmed readiness')
print('aguardando a parada ser liberada (tecla r)...',flush=True); e=time.time()+600
while not(D.get('lib') and D['lib'].data and time.time()-T['lib']<.5):
    rclpy.spin_once(n,timeout_sec=.05)
    if time.time()>e: sys.exit('nao foi liberada')
print('liberada: saindo em 3 s',flush=True); gira(3)
G=NavigateToPose.Goal(); G.pose=g; mot=None; h=None; w0=rodas(); o0=pose('odom'); t0=time.time(); mx=0; lat=0; gm=0; und={k:(v,t0) for k,v in w0.items() if 'wheel' in k}
try:
    h=espera(nav.send_goal_async(G),5)
    if not h or not h.accepted: mot='destino recusado'
    else: fr=h.get_result_async()
    while not mot:
        rclpy.spin_once(n,timeout_sec=.02); t=time.time(); o=pose('odom'); d=math.hypot(o[0]-o0[0],o[1]-o0[1]); mx=max(mx,d); lat=max(lat,abs(-math.sin(o0[2])*(o[0]-o0[0])+math.cos(o0[2])*(o[1]-o0[1]))); gm=max(gm,abs(math.degrees(math.remainder(o[2]-o0[2],2*math.pi)))); C=D.get('cmd'); manda=C is not None and t-T['cmd']<.3 and abs(C.linear.x)>.06
        if fr.done(): mot='CHEGOU' if fr.result().status==4 else 'navegacao desistiu (status %d)'%fr.result().status; break
        if not D['lib'].data or t-T['lib']>.4: mot='PARADA PELO TECLADO'
        elif t-T['imu']>.4: mot='IMU sem dados'
        elif t-T['scan']>.7 or t-T['odom']>.5: mot='sensor parou'
        elif frente(D['scan'])<.35: mot='obstaculo a frente %.2f m'%frente(D['scan'])
        elif d>DIST+.2: mot='passou do destino'
        elif abs(math.remainder(o[2]-o0[2],2*math.pi))>.6: mot='girou demais'
        elif t-t0>TMAX: mot='tempo esgotado'
        for k,x in rodas().items():
            if k in und and (abs(x-und[k][0])>.4 or not manda): und[k]=(x,t)
        z=[k for k,(x,s) in und.items() if t-s>1.5]
        if z and not mot: mot='roda sem contar %s'%z
except KeyboardInterrupt: mot='interrompido'
finally:
    if mot!='CHEGOU' and h and h.accepted: h.cancel_goal_async()
    e=time.time()+1.5
    while time.time()<e: Z.publish(Twist()); rclpy.spin_once(n,timeout_sec=.03)
gira(1.5); f=pose(); o=pose('odom'); w=rodas(); C=D.get('cmd')
print('RESULTADO: %s | %.1f s | odometria %.2f m (max %.2f, lateral max %.0f cm, giro max %.0f), giro %+.1f | erro ate o destino (AMCL) %.0f cm, rumo %+.1f'%(mot,time.time()-t0-3,math.hypot(o[0]-o0[0],o[1]-o0[1]),mx,100*lat,gm,math.degrees(math.remainder(o[2]-o0[2],2*math.pi)),100*math.hypot(f[0]-g.pose.position.x,f[1]-g.pose.position.y),math.degrees(math.remainder(f[2]-p[2],2*math.pi))),'| rodas',{k:round(w[k]-w0[k],1) for k in und},flush=True)
