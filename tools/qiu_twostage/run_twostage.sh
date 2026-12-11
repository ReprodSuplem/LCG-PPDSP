#!/usr/bin/env bash
# Two-stage method of Qiu et al. (EJOR 2017) transferred to the location-based PPDSP (Section VI-D7, Table VII).
# Usage: run_twostage.sh <instance_dir> <root> <k> [time_limit_s=3600]
# Stage 1 (qiu_stage1) enumerates routes; stage 2 (setpack.py, Gurobi) runs only if stage 1 finishes.
set -u
D=$1; NAME=$2; K=$3; TL=${4:-3600}; H=$(cd "$(dirname "$0")" && pwd)
[ -x "$H/qiu_stage1" ] || g++ -O3 -march=native -std=c++17 -o "$H/qiu_stage1" "$H/qiu_stage1.cpp" || exit 1
mkdir -p out
python3 "$H/export_inst.py" "$D" "$NAME" "$K" "out/${NAME}_k$K.txt" || exit 1
"$H/qiu_stage1" "out/${NAME}_k$K.txt" "$TL" "out/${NAME}_k$K.routes"
[ -s "out/${NAME}_k$K.routes" ] && python3 "$H/setpack.py" "out/${NAME}_k$K.txt" "out/${NAME}_k$K.routes" "$TL"
exit 0
