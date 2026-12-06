#!/bin/bash
# OSRR replication demo for MOTBeyondPixels (ICRA 2018), headless, CPU-only.
# Runs the upstream MATLAB tracker (under GNU Octave) on KITTI tracking train
# sequences 0005 (all 297 frames) and 0001 (first 25 frames, the upstream demo
# range) with the RRC detections recovered from the repo's results/ files,
# then evaluates CLEAR-MOT (Car) with TrackEval against public KITTI labels.
set -euo pipefail
REPO=/opt/MOTBeyondPixels
KITTI=/opt/kitti
OUT=${OUT:-/tmp/bp_out}
SEQS=${SEQS:-"5 1"}
mkdir -p "$OUT"
status=PASS
for s in $SEQS; do
  sq=$(printf %04d "$s")
  echo "================ KITTI train sequence $sq ================"
  python3 $REPO/docker/prepare_inputs.py $REPO $KITTI "$s" "$OUT/in"
  nf=$(awk '{print $1}' "$OUT/in/det_$sq.txt" | sort -n | tail -1)
  D="$OUT/in/det_$sq.txt"; K="$OUT/in/K_$sq.txt"; M="$OUT/in/motion_$sq.txt"
  # name | weights [c33 c32 c22 ciou] | motion file
  runs=(
    "bp_3D3D+3D2D|[0.6 0.4 0 0]|$M"
    "bp_3D3D+3D2D_noEgoMotion|[0.6 0.4 0 0]|"
    "bp_3D3D_only|[1 0 0 0]|$M"
    "bp_3D2D_only|[0 1 0 0]|$M"
    "baseline_2D_IoU_hungarian|[0 0 0 1]|"
  )
  evalargs=("authors_released_result=$REPO/results/train/$sq.txt")
  for r in "${runs[@]}"; do
    IFS='|' read -r name w mf <<<"$r"
    octave-cli --no-gui -q --eval "addpath('$REPO/docker/octave'); addpath('$REPO/src'); addpath('$REPO/third_party'); bp_track('$D','$K','$mf',$w,'$OUT/${name}_$sq.txt')"
    evalargs+=("$name=$OUT/${name}_$sq.txt")
  done
  python3 $REPO/docker/run_eval.py $KITTI "$s" "$nf" "$OUT/eval_$sq" "${evalargs[@]}" | tee "$OUT/table_$sq.txt"
  # sanity: tracker output must cover every input detection
  nd=$(wc -l < "$D"); no=$(wc -l < "$OUT/bp_3D3D+3D2D_$sq.txt")
  [ "$nd" = "$no" ] || { echo "[demo] seq $sq: $no output rows != $nd detections"; status=FAIL; }
  python3 - "$OUT/table_$sq.txt" <<'PY' || status=FAIL
import sys
rows = {l.split()[0]: l.split() for l in open(sys.argv[1]) if l[:1].isalpha() and not l.startswith('run')}
a = float(rows['authors_released_result'][1]); b = float(rows['bp_3D3D+3D2D'][1])
print('[demo] MOTA authors_released=%.2f  octave_rerun(3D3D+3D2D)=%.2f  diff=%.2f' % (a, b, b - a))
sys.exit(0 if b > 0 and abs(b - a) <= 5.0 else 1)
PY
done
echo "[demo] RESULT: $status"
