source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
echo ">>> FRENTE = virgula (,)   RE = i   GIRAR = j / l   PARAR = k   SAIR = Ctrl+C"
python3 /tmp/claude_aviso_imu.py & A=$!
trap 'kill $A 2>/dev/null' EXIT
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5
