pgrep -f ros2_control_node && exit 1
cd ~/hemabot_ros2; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=85; O=$PWD/calib_pi/mapeamento_2026-12-15
sed 's/^    resolution: 0.1.*/    resolution: 0.05/' src/d_hospital_slam/config/mapper_params_mapping.yaml > /tmp/claude_map5.yaml; grep "^    resolution" /tmp/claude_map5.yaml
G=(); setsid ros2 run robot_state_publisher robot_state_publisher /tmp/claude_hema.urdf --ros-args -p use_sim_time:=true > /dev/null 2>&1 & G+=($!)
setsid ros2 launch d_hospital_slam online_async_launch.py use_sim_time:=true slam_params_file:=/tmp/claude_map5.yaml > /tmp/claude_s5.log 2>&1 & G+=($!)
python3 /tmp/claude_tfodom.py /tmp/claude_map5_pose.csv & sleep 4
setsid ros2 bag play $O/claude_volta_184825 --clock 50 -r 1.5 --start-offset 45 --topics /scan /odom > /tmp/claude_play.log 2>&1 & P=$!
sleep 98; ros2 run nav2_map_server map_saver_cli -f $O/mapa_volta3_5cm --ros-args -p save_map_timeout:=10.0 2>&1 | grep -E "saved|rror"
wait $P; for g in "${G[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 4; grep -E "resol|origin" $O/mapa_volta3_5cm.yaml; tail -1 /tmp/claude_map5_pose.csv
B=$(cat /tmp/claude_bag_nome)
python3 - <<'Q'
import yaml
for k in 'AC':
    p=yaml.safe_load(open(f'/tmp/claude_amcl_{k}.yaml')); yaml.safe_dump(p,open(f'/tmp/claude_amcl_{k}5.yaml','w'))
Q
i=85; for k in A5 C5; do i=$((i+1)); export ROS_DOMAIN_ID=$i; G=()
 setsid ros2 run robot_state_publisher robot_state_publisher /tmp/claude_hema.urdf --ros-args -p use_sim_time:=true > /dev/null 2>&1 & G+=($!)
 setsid ros2 launch d_hospital_navigation2 localization_launch.py map:=$O/mapa_volta3_5cm.yaml use_sim_time:=true params_file:=/tmp/claude_amcl_$k.yaml > /tmp/claude_amcl_$k.log 2>&1 & G+=($!)
 python3 /tmp/claude_tfodom.py /tmp/claude_amcl_$k.csv & P=$!; sleep 2
 timeout 75 ros2 bag play $B --clock 50 -r 1.5 --start-offset 132.7 --topics /scan /odom > /tmp/claude_play.log 2>&1
 wait $P; for g in "${G[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 3; echo "$k $(wc -l < /tmp/claude_amcl_$k.csv)"; done
