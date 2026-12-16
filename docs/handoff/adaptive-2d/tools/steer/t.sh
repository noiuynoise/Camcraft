#!/bin/bash
# t.sh <log name> <filter> [env...]: run the steer tests remotely; output in steer/logs
cd ~/git/Camcraft/.claude/worktrees/steer
L=$HOME/.local/share/camcraft-adaptive/steer/logs/$1.log; f=$2; shift 2
SIM_LOG=$L J=40 ~/.local/share/camcraft-adaptive/sim bash -c "mkdir -p target/steer; env $* cargo test --release --locked -p camcraft-motion --lib -- $f --nocapture" >/dev/null 2>&1
grep -E "^error|^test result|panicked|-->" -A3 $L | grep -v "zones/post" | head -${N:-30}
