import sys,json,math,rosbag2_py
from rclpy.serialization import deserialize_message as ds
from rosidl_runtime_py.utilities import get_message as gm
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1],storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
T={t.name:t.type for t in r.get_all_topics_and_types()}; y=lambda q:2*math.atan2(q.z,q.w)
o=dict(scan=[],odom=[],wheel=[],joint=[],imu=[],mo=[],ob=[],cmd=[],out=[])
while r.has_next():
    k,d,t=r.read_next(); t*=1e-9
    if k in('/map','/tf_static'): continue
    m=ds(d,gm(T[k]))
    if k=='/scan': o['scan'].append((t,m.angle_min,m.angle_increment,[round(x,3) if math.isfinite(x) else None for x in m.ranges]))
    elif k in('/odom','/diff_controller/odom'): p=m.pose.pose; o['odom' if k=='/odom' else 'wheel'].append((t,p.position.x,p.position.y,y(p.orientation)))
    elif k=='/joint_states': o['joint'].append((t,)+tuple(dict(zip(m.name,m.position))[j] for j in('right_wheel_joint','left_wheel_joint')))
    elif k=='/imu_broadcaster/imu': o['imu'].append((t,m.angular_velocity.z))
    elif k=='/cmd_vel': o['cmd'].append((t,m.linear.x,m.angular.z))
    elif k.endswith('unstamped'): o['out'].append((t,m.linear.x,m.angular.z))
    elif k=='/tf':
        for q in m.transforms:
            c=(q.header.frame_id,q.child_frame_id); v=(t,q.transform.translation.x,q.transform.translation.y,y(q.transform.rotation))
            if c==('map','odom'): o['mo'].append(v)
            elif c==('odom','base_footprint'): o['ob'].append(v)
json.dump(o,open(sys.argv[2],'w')); print({k:len(v) for k,v in o.items()})
