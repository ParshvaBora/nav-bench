#!/bin/bash
# End-to-end smoke test used by CI: bring up Gazebo + Nav2, drive 2 scenarios in the
# static world with MPPI and with the repo's own C++ controller (Arc Pursuit), and fail
# unless every controller reaches at least one goal.
# Knobs use SMOKE_* names on purpose: `docker compose run bench` sets CONTROLLERS/WORLDS/N
# for the full benchmark, and inheriting those would turn the smoke test into a 3 h run.
#   SMOKE_CONTROLLERS="mppi arc" SMOKE_WORLDS=static SMOKE_N=2 scripts/smoke_test.sh
set -eu
OUT=/tmp/smoke/results.csv
rm -f "$OUT"
CONTROLLERS=${SMOKE_CONTROLLERS:-"mppi arc"} WORLDS=${SMOKE_WORLDS:-static} N=${SMOKE_N:-2} SEED=42 \
  FIRST=0 OUT=$OUT TRACES=/tmp/smoke/traces LOGDIR=/tmp/smoke/logs TIMEOUT=180.0 \
  /ws/scripts/run_benchmark.sh
python3 - "$OUT" <<'PY'
import collections, csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
ok = collections.Counter()
for r in rows:
    ok[r["controller"]] += int(r["success"])
    print(r["controller"], r["world"], r["scenario"], r["status"], r["time_s"], "s")
ctrls = sorted({r["controller"] for r in rows})
for c in ctrls:
    print(f"smoke: {c} {ok[c]}/{sum(r['controller'] == c for r in rows)} succeeded")
sys.exit(0 if rows and all(ok[c] >= 1 for c in ctrls) else 1)
PY
