cd ~/hemabot_ros2; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91; MAP=$PWD/calib_pi/mapeamento_2026-12-15/mapa_volta3_5cm.yaml; P0=src/d_hospital_navigation2/config/nav2_params_minihema.yaml
v(){ python3 - $1 <<'P'
import sys
s=open('src/d_hospital_navigation2/config/nav2_params_minihema.yaml').read()
def r(a,b,n=1):
    global s; assert s.count(a)==n,(a,s.count(a)); s=s.replace(a,b)
k=sys.argv[1]
r('xy_goal_tolerance: 0.12','xy_goal_tolerance: 0.15',2)
if k in('T2','T3'): r('forward_point_distance: -0.1','forward_point_distance: -0.3',2); r('inflation_radius: 0.35','inflation_radius: 0.25',2)
if k=='T1': r('"GoalAlign", ',''); r('inflation_radius: 0.35','inflation_radius: 0.25',2)
if k=='T3': r('sim_time: 1.7','sim_time: 2.5'); r('max_vel_theta: 0.4','max_vel_theta: 0.25')
open(f'/tmp/claude_nav/{k}.yaml','w').write(s)
P
}
for k in $*; do [ -f /tmp/claude_nav/$k.yaml ] || v $k; PF=/tmp/claude_nav/$k.yaml; echo "######## $k"; G=()
 setsid python3 /tmp/claude_nav/robo_falso.py $MAP > /tmp/claude_falso.log 2>&1 & G+=($!)
 setsid ros2 run robot_state_publisher robot_state_publisher /tmp/claude_hema.urdf > /dev/null 2>&1 & G+=($!)
 setsid ros2 run twist_mux twist_mux --ros-args --params-file src/d_hospital_teleop/config/twist_mux.yaml -r /cmd_vel_out:=/diff_controller/cmd_vel_unstamped > /dev/null 2>&1 & G+=($!)
 setsid ros2 launch d_hospital_navigation2 localization_launch.py map:=$MAP use_sim_time:=false params_file:=$PF > /dev/null 2>&1 & G+=($!); sleep 9
 python3 /tmp/claude_acha_pose.py --define > /dev/null
 setsid ros2 launch d_hospital_navigation2 navigation_launch.py use_sim_time:=false params_file:=$PF > /tmp/claude_n_$k.log 2>&1 & G+=($!); sleep 14
 DUR=60 setsid python3 /tmp/claude_nav/pty_parada.py 6:r > /dev/null 2>&1 & G+=($!)
 timeout -s INT 60 python3 /tmp/claude_nav/vai1m.py 1.0 | grep -E "rota|RESULT|SEM"; grep -hE "ERROR" /tmp/claude_n_$k.log | cut -c1-150 | head -2
 for g in "${G[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 5; for g in "${G[@]}"; do kill -KILL -- -$g 2>/dev/null; done; tail -1 /tmp/claude_falso.log; done
