import rclpy, time, math, json, signal
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
V=-0.12; DIST=1.0; TMAX=16.0; PERTO=0.40
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
n=Node('anda1m'); n.s=None;n.o=None;n.ts=n.to=0.0; reg=[]
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def fs(m): n.s=m;n.ts=time.time()
def fo(m): n.o=m;n.to=time.time()
n.create_subscription(LaserScan,'/scan',fs,Q); n.create_subscription(Odometry,'/odom',fo,Q)
J={}
def fj(m):
    for a,v in zip(m.name,m.position): J[a]=v/(2*math.pi/12)
n.create_subscription(JointState,'/joint_states',fj,Q); RW,LW='right_wheel_joint','left_wheel_joint'
pub=n.create_publisher(Twist,'/cmd_vel',10); b=Buffer(); l=TransformListener(b,n)
def cmd(v): t=Twist(); t.linear.x=float(v); pub.publish(t)
def para(*_): raise KeyboardInterrupt
for s in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP): signal.signal(s,para)
def corr(m,s):
    d=[]
    for i,r in enumerate(m.ranges):
        if math.isfinite(r) and m.range_min<=r<=m.range_max:
            a=m.angle_min+i*m.angle_increment; x=s*r*math.cos(a)
            if x>0 and abs(r*math.sin(a))<0.20: d.append(x)
    d.sort(); return d[1] if len(d)>1 else None
def pose(m): p=m.pose.pose; return p.position.x,p.position.y,yaw(p.orientation)
def mapa():
    try: t=b.lookup_transform('map','base_footprint',rclpy.time.Time()).transform; return t.translation.x,t.translation.y,yaw(t.rotation)
    except Exception: return None
def espera(T,guarda=None):
    t=time.time(); u=None
    while time.time()-t<T:
        rclpy.spin_once(n,timeout_sec=0.05)
        if guarda is not None and n.s is not None and n.s is not u: u=n.s; guarda.append([x if math.isfinite(x) else None for x in u.ranges])
antes=[];depois=[]; motivo='?'
espera(6,antes)
assert n.s and n.o and pub.get_subscription_count()>0,'sem sensores ou sem assinante'
p0=pose(n.o); m0=mapa(); c0={s:corr(n.s,s) for s in (1,-1)}; print('antes: odom',p0,'map',m0,'corredores',c0)
if (c0[-1] or 9)<1.6: raise SystemExit('sem espaco em -x, nao andei')
assert RW in J and LW in J,'sem joint_states'
t0=time.time(); d=0; j0=dict(J); ult={k:(J[k],t0) for k in (RW,LW)}; print('INICIO %.2f'%t0)
try:
    while True:
        cmd(V); rclpy.spin_once(n,timeout_sec=0.05); now=time.time(); p=pose(n.o); d=math.hypot(p[0]-p0[0],p[1]-p0[1])
        if d>=DIST: motivo='distancia'; break
        if now-t0>TMAX: motivo='tempo'; break
        if now-n.ts>0.7 or now-n.to>0.7: motivo='sensor parou'; break
        if now-t0>4 and d<0.05: motivo='nao andou'; break
        for k in (RW,LW):
            if abs(J[k]-ult[k][0])>=1: ult[k]=(J[k],now)
        parada=[k for k in (RW,LW) if now-ult[k][1]>(1.3 if ult[k][1]==t0 else 0.8)]
        if parada: motivo='RODA SEM CONTAR %s'%parada; break
        c={s:corr(n.s,s) for s in (1,-1)}
        if any(c[s] and c[s]<PERTO and (c0[s] is None or c[s]<c0[s]-0.05) for s in c): motivo='obstaculo %s'%c; break
        if abs(math.atan2(math.sin(p[2]-p0[2]),math.cos(p[2]-p0[2])))>0.6: motivo='girou demais'; break
        if not reg or now-t0-reg[-1][0]>0.5: reg.append([now-t0,d,c[1],c[-1],abs(J[RW]-j0[RW]),abs(J[LW]-j0[LW]),math.degrees(p[2]-p0[2])])
except KeyboardInterrupt: motivo='interrompido'
finally:
    t=time.time()
    while time.time()-t<1.0: cmd(0); time.sleep(0.05); rclpy.spin_once(n,timeout_sec=0)
print('parou por:',motivo,'| %.1f s | odom %.3f m'%(time.time()-1-t0,d))
print('FIM %.2f | total prog dir=%.0f esq=%.0f'%(time.time(),abs(J[RW]-j0[RW]),abs(J[LW]-j0[LW]))); espera(8,depois); p1=pose(n.o); m1=mapa(); print('depois: odom',p1,'map',m1,'corredores',{s:corr(n.s,s) for s in (1,-1)})
for r in reg: print('t=%.1f d=%.2f +x=%s -x=%s'%(r[0],r[1],*(f'{v:.2f}' if v else '-' for v in r[2:4])),'| prog dir=%.0f esq=%.0f | rumo %+.1f'%tuple(r[4:]))
json.dump(dict(antes=antes,depois=depois,amin=n.s.angle_min,ainc=n.s.angle_increment,p0=p0,p1=p1,m0=m0,m1=m1),open('/tmp/claude_anda1m.json','w'))
