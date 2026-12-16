pgrep -x ros2_control_no && exit 1
cd ~/hemabot_ros2; source /opt/ros/humble/setup.bash
[ -f src/d_hospital_navigation2/config/nav2_params_minihema.yaml ] || python3 /tmp/claude_nav/gera.py
cp /tmp/claude_nav/parada_teclado.py src/minihema_launch/scripts/ && chmod +x src/minihema_launch/scripts/parada_teclado.py
grep -q parada_teclado src/minihema_launch/CMakeLists.txt || sed -i 's#scripts/yaw_hold.py DESTINATION#scripts/yaw_hold.py scripts/parada_teclado.py DESTINATION#' src/minihema_launch/CMakeLists.txt
colcon build --packages-select minihema_launch 2>&1 | tail -1; colcon build --symlink-install --packages-select d_hospital_navigation2 2>&1 | tail -1
source install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90; MAP=$PWD/calib_pi/mapeamento_2026-12-15/mapa_volta3_5cm.yaml; PF=$PWD/install/d_hospital_navigation2/share/d_hospital_navigation2/config/nav2_params_minihema.yaml
for c in "chega:DUR=50:8:r" "tecla:DUR=30:8:r 16:x" "queda:DUR=30:8:r 16:K"; do N=${c%%:*}; X=${c#*:}; DU=${X%%:*}; EV=${X#*:}; echo "######## $N"; G=()
 setsid python3 /tmp/claude_nav/robo_falso.py $MAP > /tmp/claude_falso_$N.log 2>&1 & G+=($!)
 setsid ros2 run robot_state_publisher robot_state_publisher /tmp/claude_hema.urdf > /dev/null 2>&1 & G+=($!)
 setsid ros2 run twist_mux twist_mux --ros-args --params-file src/d_hospital_teleop/config/twist_mux.yaml -r /cmd_vel_out:=/diff_controller/cmd_vel_unstamped > /tmp/claude_mux.log 2>&1 & G+=($!)
 setsid ros2 launch d_hospital_navigation2 localization_launch.py map:=$MAP use_sim_time:=false params_file:=$PF > /tmp/claude_l_$N.log 2>&1 & G+=($!); sleep 9
 python3 /tmp/claude_acha_pose.py --define
 setsid ros2 launch d_hospital_navigation2 navigation_launch.py use_sim_time:=false params_file:=$PF > /tmp/claude_n_$N.log 2>&1 & G+=($!); sleep 16
 env $DU setsid python3 /tmp/claude_nav/pty_parada.py $EV > /tmp/claude_pty.log 2>&1 & G+=($!)
 timeout -s INT 70 python3 /tmp/claude_nav/vai1m.py 1.0
 grep -hE "ERROR|FATAL|Managed nodes are active|WARN" /tmp/claude_n_$N.log | cut -c1-190 | sort | uniq -c | sort -rn | head -6
 for g in "${G[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 6; for g in "${G[@]}"; do kill -KILL -- -$g 2>/dev/null; done; cat /tmp/claude_falso_$N.log | tail -2; done
