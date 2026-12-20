#!/usr/bin/env bash
# Builds SmartEV and runs the three scenarios. Each run gets its own folder:
#   output/<scenario>/simulation_output.txt   terminal log
#   output/<scenario>/gps.csv                 GPS log (every 5 s)
#   output/<scenario>/dtc_report.txt          DTC report
#   output/<scenario>/telemetry.jsonl         dashboard telemetry
set -u -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")" || exit 1
make --no-print-directory || exit 1
BIN="$PWD/build/smartev"
status=0

run() {   # name, description, args...
    local name=$1 desc=$2; shift 2
    local dir="output/$name"
    rm -rf "$dir" && mkdir -p "$dir"
    echo "=== $desc: build/smartev $* ==="
    (cd "$dir" && "$BIN" "$@" --telemetry telemetry.jsonl > simulation_output.txt 2>&1)
    local rc=$?
    echo "    exit $rc -> $dir/ ($(tail -n +2 "$dir/gps.csv" | wc -l) GPS rows," \
         "$(grep -c DASHBOARD "$dir/simulation_output.txt") dashboard lines)"
    [ $rc -eq 0 ] || status=1
}

run normal_80      "Scenario 1: normal drive, 80 % charge"           --battery 80
run low_battery_21 "Scenario 2: low battery, 21 % charge"            --battery 21
run low_start_19   "Scenario 3: starts below 20 % (limited from t=0)" --battery 19

[ $status -eq 0 ] && echo "All scenarios completed." || echo "A scenario failed."
exit $status
