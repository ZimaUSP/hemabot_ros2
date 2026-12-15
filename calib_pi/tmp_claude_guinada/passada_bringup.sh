#!/bin/bash
# Uso: passada_bringup.sh A|C <n>  (A = yaw_hold desligado, C = ligado, limite 0,25)
source /opt/ros/humble/setup.bash; source ~/hemabot_ros2/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
case $1 in A) EN=false ;; C) EN=true ;; *) echo "modo inválido"; exit 1 ;; esac
ros2 param set /yaw_hold enabled $EN > /dev/null || { echo "ERRO ao configurar o yaw_hold"; exit 1; }
echo "yaw_hold enabled=$(ros2 param get /yaw_hold enabled | awk '{print $NF}') limit=$(ros2 param get /yaw_hold limit | awk '{print $NF}')"
F=bringup_${1}${2}_$(date +%H%M%S).csv
python3 teste_bringup.py $F 20
