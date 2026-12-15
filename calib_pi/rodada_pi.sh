#!/bin/bash
# Uso: rodada_pi.sh <kp> <ki> <nome>
# Troca os ganhos no xacro, sobe o bringup, roda os degraus no chão e derruba o bringup.
KP=$1; KI=$2; NOME=$3
REPO=~/hemabot_ros2
XACRO=$REPO/src/d_hospital_description/urdf/ros2_control.xacro
DIR=$REPO/calib_pi
source /opt/ros/humble/setup.bash; source $REPO/install/setup.bash
cd $DIR

if pgrep -f ros2_control_node > /dev/null; then echo "ERRO: já há um ros2_control_node rodando"; exit 1; fi
sed -i "s#<param name='speed_kp'>[^<]*</param>#<param name='speed_kp'>$KP</param>#; s#<param name='speed_ki'>[^<]*</param>#<param name='speed_ki'>$KI</param>#" $XACRO
grep -E "speed_k[pi]" $XACRO | tr -d '\t'

setsid ros2 launch minihema_launch minihema_launch.py > launch_$NOME.log 2>&1 < /dev/null &
LPID=$!
para_launch() {
  kill -INT -$LPID 2>/dev/null
  for i in $(seq 30); do pgrep -f ros2_control_node > /dev/null || break; sleep 0.5; done
  pkill -9 -f ros2_control_node 2>/dev/null
  kill -9 -$LPID 2>/dev/null
}
trap para_launch EXIT

for i in $(seq 60); do
  ros2 control list_controllers 2>/dev/null | grep -q "diff_controller.*active" && break
  sleep 1
done
if ! ros2 control list_controllers 2>/dev/null | grep -q "diff_controller.*active"; then
  echo "ERRO: diff_controller não ficou ativo"; tail -20 launch_$NOME.log; exit 1
fi
sleep 2
F=chao_${NOME}.csv
rm -f $F
python3 /tmp/claude_teste1/teste1_degrau.py $F chao | tail -1
python3 /tmp/claude_teste1/analisa_teste1.py $F
grep -ciE "stalled" launch_$NOME.log | sed 's/^/avisos de loop travado: /'
