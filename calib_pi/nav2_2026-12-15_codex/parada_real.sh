#!/bin/bash
set -e
cd /home/hemabot/hemabot_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
echo 'HEMABOT .156 - PARADA REAL - aguarde a indicacao no chat antes de pressionar r'
echo 'Qualquer outra tecla bloqueia; mantenha esta janela visivel.'
exec python3 /home/hemabot/hemabot_ros2/calib_pi/nav2_2026-12-15_codex/parada_confirmada.py
