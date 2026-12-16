cd ~/hemabot_ros2; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79
pgrep -f ros2_control_node && exit 1
xacro install/d_hospital_description/share/d_hospital_description/urdf/d_hospital.xacro > /tmp/claude_hema.urdf
for b in 183616 184825; do G=()
 setsid ros2 run robot_state_publisher robot_state_publisher /tmp/claude_hema.urdf --ros-args -p use_sim_time:=true > /tmp/claude_r.log 2>&1 & G+=($!)
 for i in 0 1 2 3; do setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node --params-file src/d_hospital_navigation2/config/ekf.yaml -p use_sim_time:=true -p publish_tf:=false -p odom0:=/rodas$i -p imu0:=/imu_broadcaster/imu -r /odometry/filtered:=/ekf$i/out > /tmp/claude_e$i.log 2>&1 & G+=($!); done
 sleep 5; echo "== volta $b"; python3 /tmp/claude_replay.py /tmp/claude_replay_$b.json & P=$!; sleep 3
 ros2 bag play calib_pi/mapeamento_2026-12-15/claude_volta_$b --clock 100 -r 2 --topics /diff_controller/odom /imu_broadcaster/imu > /tmp/claude_play.log 2>&1
 wait $P; for g in "${G[@]}"; do kill -INT -- -$g 2>/dev/null; done; sleep 2; done
tail -3 /tmp/claude_e2.log; ps -eo pid,comm | grep ekf || echo limpo
