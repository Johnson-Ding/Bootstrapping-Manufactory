#!/bin/sh
set -eu
N=$(cd "$(dirname "$0")" && pwd)
export N N1_CWD="$PWD"
F="$N/../n1_fusion25"
V="$N/../bh03i_vision_only"
S=$(cd "$N/../../../stage2-system0-finetune/stage2_system0" && pwd)
export F V S
EXTERNAL=$(cat "$N/EXTERNAL_ROOT")
test -d "$EXTERNAL/tmp"
export TMPDIR="$EXTERNAL/tmp" TORCHINDUCTOR_CACHE_DIR="$EXTERNAL/tmp/torch"
cd "$N/work"
. "$S/round2/env.sh"
export PYTHONPATH="$N:$F:$V/corrected:$N/../bh03i:$S/round3:$S:$S/round2"
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
case "$1" in
    -*|/*) exec "$P" -Bu "$@" ;;
    *) script=$1; shift; exec "$P" -Bu "$N/$script" "$@" ;;
esac
