#!/bin/bash
# Uso: passada_20.sh A|B|C <n>  (A = sem correção, B = limite 0,15, C = limite 0,25)
source /opt/ros/humble/setup.bash; source ~/hemabot_ros2/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
F=reta20_${1}${2}_$(date +%H%M%S).csv
case $1 in
  A) EXTRA="--sem-correcao"; LIM=0.15 ;;
  B) EXTRA="--limit 0.15"; LIM=0.15 ;;
  C) EXTRA="--limit 0.25"; LIM=0.25 ;;
  *) echo "modo inválido"; exit 1 ;;
esac
ros2 run minihema_launch apply_yaw_correction.py $F $EXTRA --seconds 28 > ${F%.csv}.log 2>&1 & NP=$!
python3 grava_odom.py ${F%.csv}_odom.csv 28 2>/dev/null & NO=$!
sleep 2
python3 perfil_guinada.py reta_20 > /dev/null
wait $NP; RC=$?; wait $NO; echo "passada $1$2 ($F) node exit=$RC"
python3 resumo_20.py $F $LIM ${F%.csv}_odom.csv
