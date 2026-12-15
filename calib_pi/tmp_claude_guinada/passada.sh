#!/bin/bash
# Uso: passada.sh A|B <n>   (A = sem correção, B = correção forte)
source /opt/ros/humble/setup.bash; source ~/hemabot_ros2/install/setup.bash
cd "$(dirname "$(readlink -f "$0")")"
F=forte_${1}${2}_$(date +%H%M%S).csv
EXTRA=""; [ "$1" = A ] && EXTRA="--sem-correcao"
python3 apply_forte.py $F $EXTRA --seconds 28 > ${F%.csv}.log 2>&1 & NP=$!
sleep 1.5
python3 perfil_guinada.py chao > /dev/null
wait $NP; echo "passada $1$2 ($F) node exit=$?"
python3 resumo_guinada.py $F 0.15
