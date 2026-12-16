cd ~/hemabot_ros2; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
pgrep -f ros2_control_node && { echo "ja ha um controle rodando"; exit 1; }
: > /tmp/claude_pids
setsid nohup ros2 launch minihema_launch minihema_launch.py > /tmp/claude_bringup7.log 2>&1 < /dev/null & echo $! >> /tmp/claude_pids
sleep 12
setsid nohup ros2 launch d_hospital_navigation2 localization_launch.py map:=$HOME/hemabot_ros2/calib_pi/mapeamento_2026-12-15/mapa_volta3_1851.yaml use_sim_time:=false > /tmp/claude_loc.log 2>&1 < /dev/null & echo $! >> /tmp/claude_pids
sleep 6
B=/tmp/claude_volta_$(date +%H%M%S); echo $B > /tmp/claude_bag_nome
setsid nohup ros2 bag record -o $B /scan /odom /diff_controller/odom /imu_broadcaster/imu /joint_states /cmd_vel /amcl_pose /diff_controller/cmd_vel_unstamped /map > /tmp/claude_bag.log 2>&1 < /dev/null & echo $! >> /tmp/claude_pids
setsid nohup python3 /tmp/claude_pose_slam.py ${B}_pose.csv > /tmp/claude_pose.log 2>&1 < /dev/null & echo $! >> /tmp/claude_pids
sleep 4
python3 /tmp/claude_acha_pose.py --define; python3 /tmp/claude_preflight.py
timeout 10 ros2 control list_controllers
echo "--- gravacao"; tail -2 ${B}_pose.csv; grep -h "Gyro bias" /tmp/claude_bringup7.log; grep -cE "Subscribed to topic" /tmp/claude_bag.log; ls -d $B
grep -hE "ERROR|FATAL|died" /tmp/claude_bringup7.log /tmp/claude_loc.log /tmp/claude_bag.log | cut -c1-200 | head
cat /tmp/claude_pids; df -h / | tail -1; vcgencmd get_throttled
