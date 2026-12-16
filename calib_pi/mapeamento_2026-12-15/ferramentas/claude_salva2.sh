source /opt/ros/humble/setup.bash; source ~/hemabot_ros2/install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
O=~/hemabot_ros2/calib_pi/mapeamento_2026-12-15; N=$O/mapa_volta3_$(date +%H%M)
timeout 25 ros2 run nav2_map_server map_saver_cli -f $N --ros-args -p save_map_timeout:=10.0 2>&1 | grep -E "saved|ERROR|Failed"
timeout 25 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$N'}" 2>&1 | tail -1
ls -l $N.*; cat $N.yaml
for g in $(tac /tmp/claude_pids); do kill -INT -- -$g 2>/dev/null; done; sleep 9
for g in $(cat /tmp/claude_pids); do kill -0 -- -$g 2>/dev/null && { echo "forcando $g"; kill -KILL -- -$g; }; done
B=$(cat /tmp/claude_bag_nome); cp -r $B ${B}_pose.csv $O/; ros2 bag info $B 2>&1 | grep -E "Duration|Count" | sed -E "s/Type.*Count/Count/; s/\| Serial.*//"
cp /tmp/claude_slam7.log $O/slam_volta3.log; cp /tmp/claude_bringup7.log $O/bringup_volta3.log
grep -hE "ERROR|FATAL|stall|Moving without|dropping" /tmp/claude_bringup7.log /tmp/claude_slam7.log | cut -c1-170 | sort | uniq -c | sort -rn | head -6
ps -eo pid,comm | grep -E "ros2_control|rplidar|slam|ekf|yaw" || echo "tudo encerrado"; vcgencmd get_throttled; echo "NOME $N"; echo "BAG $B"
echo "IMU sem amostra: $(grep -ac "no fresh I2C" /tmp/claude_bringup7.log)"
