#!/bin/bash
# Uso: passada_final.sh A|B <n>  (A = --sem-correcao, B = padrões do repositório)
source /opt/ros/humble/setup.bash; source ~/hemabot_ros2/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
F=final_${1}${2}_$(date +%H%M%S).csv
EXTRA=""; [ "$1" = A ] && EXTRA="--sem-correcao"
ros2 run minihema_launch apply_yaw_correction.py $F $EXTRA --seconds 18 > ${F%.csv}.log 2>&1 & NP=$!
sleep 2
python3 perfil_guinada.py reta_longa > /dev/null
wait $NP; echo "passada $1$2 ($F) node exit=$?"
python3 resumo_guinada.py $F 0.15
