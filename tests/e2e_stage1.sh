#!/usr/bin/env bash
# End-to-end checks of `bash run.sh` for Stage 1 (assignment Missions 7 + plumbing).
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
fail=0
ok()  { echo "  ok   $1"; }
bad() { echo "  FAIL $1"; fail=1; }
check() { if eval "$2"; then ok "$1"; else bad "$1"; fi; }

rm -f logs/output.log logs/output.prev.log
bash run.sh > /tmp/e2e_out.txt 2>&1; rc=$?
LOG=logs/output.log

check "run.sh exits 0 (no chmod needed)"                 '[ $rc -eq 0 ]'
check "log file written"                                  '[ -s $LOG ]'
check "no compiler warnings printed"                      '! grep -qi "warning:" /tmp/e2e_out.txt'
check "controller started sensor child (two pids)"        'grep -Eq "controller pid=[0-9]+ started sensor simulator pid=[0-9]+" $LOG'
check "driver request 40 at t=0"                          'grep -q "^\[t=000\] DRIVER    request 40 km/h" $LOG'
check "driver request 90 at t=10"                         'grep -q "^\[t=010\] DRIVER    request 90 km/h" $LOG'
check "dashboard every 5 s (15 lines, t=0..70)"           '[ "$(grep -c DASHBOARD $LOG)" -eq 15 ]'
check "15 s: unknown ID 0x666 rejected"                   'grep -q "^\[t=015\] SECURITY  REJECT unknown CAN id 0x666" $LOG'
check "15 s: wrong length rejected"                       'grep -q "^\[t=015\] SECURITY  REJECT wrong length id 0x100: got 5, expected 2" $LOG'
check "16 s: flood of 8 speed frames reported"            'grep -q "^\[t=016\] SECURITY  FLOOD id 0x100: 8 frames" $LOG'
check "17 s: bad checksum rejected"                       'grep -q "^\[t=017\] SECURITY  REJECT bad checksum id 0x100" $LOG'
check "no security events outside 15..17 s"               '[ "$(grep SECURITY $LOG | grep -vcE "^\[t=01[567]\]")" -eq 0 ]'
check "dashboard shows CAN warning flags at 15 s"         'grep -q "t=015\] DASHBOARD.*CAN_UNKNOWN_ID|CAN_BAD_LENGTH" $LOG'
check "wake: STOPPED -> CRUISE, music PLAYING at t=0"     'grep -q "^\[t=000\] STATE     STOPPED -> CRUISE.*music PLAYING" $LOG'
check "overspeed warning raised once above 80 km/h"       '[ "$(grep -c "WARNING   OVERSPEED" $LOG)" -eq 1 ] && grep -q "t=020\] DASHBOARD.*warnings=OVERSPEED" $LOG'
check "dashboard shows 40 km/h region, then 90.0 km/h"    'grep -q "t=005\] DASHBOARD speed=39" $LOG && grep -q "t=070\] DASHBOARD speed=90.0" $LOG'
check "stub run never brakes (obstacle logic is stage 4)" '! grep -q "STATE     CRUISE -> BRAKE" $LOG'
check "lidar 18.00 m / camera 19.00 m reach controller"   'grep -q "t=020\] LIDAR     distance 18.00 m, closing 10.00 m/s" $LOG && grep -q "t=020\] CAMERA    distance 19.00 m" $LOG'
check "obstacle clear at 30 s"                            'grep -q "^\[t=030\] OBSTACLE" $LOG'
check "road closed frame forwarded at 25 s (B hook)"      'grep -q "^\[t=025\] B-STUB    road closed frame: row 4 col 7" $LOG'
check "sensor child exits 0"                              'grep -q "sensor simulator exited with status 0" $LOG'
check "summary: 1 unknown, 1 length, 1 checksum, 1 flood" 'grep -q "unknown_id=1 length=1 checksum=1 malformed=0) floods=1 flood_dropped=8" $LOG'

# previous log is kept
cp $LOG /tmp/e2e_first.log
bash run.sh --ticks 5 > /dev/null 2>&1
check "previous log kept as output.prev.log"              'cmp -s logs/output.prev.log /tmp/e2e_first.log'
check "--ticks 5 stops after t=5"                         '[ "$(grep -c DASHBOARD $LOG)" -eq 2 ]'

# battery argument (both syntaxes)
bash run.sh --battery 21 --ticks 1 2>&1 | grep -q "initial battery 21.00%" && ok "--battery 21" || bad "--battery 21"
bash run.sh --battery=55.5 --ticks 1 2>&1 | grep -q "initial battery 55.50%" && ok "--battery=55.5" || bad "--battery=55.5"
for a in "--battery 101" "--battery abc" "--battery" "--ticks 0" "--bogus"; do
    bash run.sh $a >/dev/null 2>&1; r=$?
    check "bad argument rejected: $a (exit 2)" '[ $r -eq 2 ]'
done

# no stray sensor process left behind
sleep 0.2
check "no leftover smartev processes"                      '! pgrep -x smartev >/dev/null'

# determinism: two runs give identical logs apart from pids
bash run.sh 2>&1 | sed 's/pid=[0-9]*/pid=N/g' > /tmp/e2e_r1.txt
bash run.sh 2>&1 | sed 's/pid=[0-9]*/pid=N/g' > /tmp/e2e_r2.txt
check "deterministic output across runs"                   'cmp -s /tmp/e2e_r1.txt /tmp/e2e_r2.txt'

# error handling: sensor child killed mid-run -> controller reports it and exits non-zero
./build/smartev --tick-ms 40 > /tmp/e2e_kill.txt 2>&1 &
cpid=$!
sleep 0.5
spid=$(pgrep -P $cpid | head -n1)
kill -9 "$spid" 2>/dev/null
wait $cpid; r=$?
check "killed sensor child -> controller exits 1"          '[ $r -eq 1 ]'
check "killed sensor child -> error reported, no hang"     'grep -Eq "ERROR     (sensor pipe closed unexpectedly|cannot sync sensor simulator)" /tmp/e2e_kill.txt'

[ $fail -eq 0 ] && echo "e2e_stage1: PASS" || echo "e2e_stage1: FAIL"
exit $fail
