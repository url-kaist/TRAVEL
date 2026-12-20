#!/usr/bin/env bash
# Headless TRAVEL demo: (1) the repository's pytest smoke tests, (2) the C++
# standalone example on one scan, (3) the optional KITTI regression test if
# the fixture is mounted, (4) ground-segmentation evaluation on labelled
# RELLIS-3D scans. Ends with "[demo] RESULT: PASS|FAIL".
set -uo pipefail

SRC=/opt/travel
BUILD=/opt/build
DATA=${DATA:-/data}
OUT_DIR=${OUT_DIR:-$(mktemp -d -t travel_demo.XXXXXX)}
export OUT_DIR
mkdir -p "$OUT_DIR"
status=0

echo "[demo] step 1: pytest python/tests"
if python3 -m pytest -q -p no:cacheprovider "$SRC/python/tests"; then
  echo "[demo] pytest: OK"
else
  echo "[demo] pytest: FAILED"; status=1
fi

if ! ls "$DATA"/*/velodyne/*.bin >/dev/null 2>&1; then
  DATA="$OUT_DIR/rellis"
  echo "[demo] no scans mounted at /data; fetching RELLIS-3D subset (stride ${STRIDE:-500}) into $DATA"
  python3 "$SRC/docker/fetch_rellis.py" "$DATA" --stride "${STRIDE:-500}" || status=1
fi

echo "[demo] step 2: C++ run_travel_kitti on one scan"
first=$(ls "$DATA"/*/velodyne/*.bin 2>/dev/null | head -n 1)
if [ -n "$first" ]; then
  mkdir -p "$OUT_DIR/cli_seq/velodyne" "$OUT_DIR/cli_out"
  ln -sf "$first" "$OUT_DIR/cli_seq/velodyne/000000.bin"
  "$BUILD/examples/run_travel_kitti" "$OUT_DIR/cli_seq" 0 "$OUT_DIR/cli_out" 2>&1 | grep -v "# of point clouds"
  if [ -s "$OUT_DIR/cli_out/0_ground.bin" ] && [ -s "$OUT_DIR/cli_out/0_nonground.bin" ] && [ -s "$OUT_DIR/cli_out/0_labeled.bin" ]; then
    echo "[demo] run_travel_kitti: OK ($first)"
  else
    echo "[demo] run_travel_kitti: FAILED"; status=1
  fi
else
  echo "[demo] run_travel_kitti: no scan available"; status=1
fi

FIXTURE=${KITTI_FIXTURE:-/fixtures/kitti00_000000.bin}
if [ -f "$FIXTURE" ]; then
  echo "[demo] step 3: KITTI regression (bit-compare against the committed gold dump)"
  if "$BUILD/tests/regression_kitti" "$FIXTURE" "$OUT_DIR/run_dump.bin" "$SRC/cpp/tests/data/kitti00_000000_gold.bin"; then
    echo "[demo] regression: OK"
  else
    echo "[demo] regression: FAILED"; status=1
  fi
else
  echo "[demo] step 3: KITTI regression skipped (fixture not mounted at $FIXTURE)"
fi

echo "[demo] step 4: ground segmentation evaluation on $DATA"
python3 "$SRC/docker/eval_rellis.py" "$DATA" \
  --min-precision "${MIN_PRECISION:-80}" --min-recall "${MIN_RECALL:-80}" > "$OUT_DIR/eval.log" 2>&1
eval_rc=$?
sed 's/^\[demo\] RESULT: /[demo] evaluation: /' "$OUT_DIR/eval.log"
summary=$(grep '^\[demo\] RESULT:' "$OUT_DIR/eval.log" | tail -n 1 | sed 's/^\[demo\] RESULT: [A-Z]* *//')
if [ "$status" -eq 0 ] && [ "$eval_rc" -eq 0 ]; then
  echo "[demo] RESULT: PASS $summary"
  exit 0
fi
echo "[demo] RESULT: FAIL $summary (earlier steps ok: $([ "$status" -eq 0 ] && echo yes || echo no))"
exit 1
