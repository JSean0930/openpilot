#!/bin/bash
# usage: run.sh <base_checkout> <new_checkout> <python> <out_dir> rlog.zst...
# Builds the MPC in both checkouts, replays the planner over the rlogs, prints the comparison.
set -e
HERE=$(cd "$(dirname "$0")" && pwd); B=$1; N=$2; PY=$3; O=$4; shift 4; mkdir -p $O
for R in $B $N; do bash $HERE/build.sh $R $PY; done
export DYLD_LIBRARY_PATH=$($PY -c "import acados;print(acados.LIB_DIR)") LD_LIBRARY_PATH=$($PY -c "import acados;print(acados.LIB_DIR)")
$PY $HERE/replay.py $B $O/base.npy "$@"
$PY $HERE/replay.py $N $O/new.npy "$@"
$PY $HERE/analyze.py $O/base.npy $O/new.npy | tee $O/replay_compare.txt
