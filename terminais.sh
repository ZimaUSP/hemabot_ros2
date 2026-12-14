#!/bin/bash
# abrir-terminais.sh
SESSAO="trabalho"

tmux new-session -d -s $SESSAO -n principal
tmux split-window -h -t $SESSAO          # divide na vertical
tmux split-window -v -t $SESSAO          # divide na horizontal
tmux new-window -t $SESSAO -n logs "tail -f /var/log/syslog"
tmux new-window -t $SESSAO -n monitor "htop"

tmux attach -t $SESSAO
