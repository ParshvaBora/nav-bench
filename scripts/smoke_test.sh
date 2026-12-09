#!/bin/bash
# End-to-end smoke test used by CI: bring up Gazebo + Nav2, drive 2 scenarios
# with MPPI in the static world, and fail unless at least one reaches its goal.
set -eu
OUT=/tmp/smoke/results.csv
rm -f "$OUT"
CONTROLLERS=${CONTROLLERS:-mppi} WORLDS=${WORLDS:-static} N=${N:-2} SEED=${SEED:-42} OUT=$OUT \
  TRACES=/tmp/smoke/traces LOGDIR=/tmp/smoke/logs TIMEOUT=${TIMEOUT:-180.0} \
  /ws/scripts/run_benchmark.sh
python3 - "$OUT" <<'PY'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
ok = sum(int(r["success"]) for r in rows)
for r in rows:
    print(r["controller"], r["world"], r["scenario"], r["status"], r["time_s"], "s")
print(f"smoke: {ok}/{len(rows)} succeeded")
sys.exit(0 if rows and ok >= 1 else 1)
PY
