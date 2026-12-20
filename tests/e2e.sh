#!/usr/bin/env bash
# End-to-end checks of `bash run.sh` (Missions 1, 2, 3, 7 + plumbing; Person B's stub is in use).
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
check "overspeed raised at 16 s (80.8 km/h) and again at 41 s after the obstacle stop" \
      '[ "$(grep -c "WARNING   OVERSPEED" $LOG)" -eq 2 ] && grep -q "^\[t=016\] WARNING   OVERSPEED" $LOG && grep -q "^\[t=041\] WARNING   OVERSPEED" $LOG'
check "no dashboard shows OVERSPEED at or below 80 km/h, all above-80 dashboards do" \
      '! awk "/DASHBOARD/{split(\$0,a,\"speed=\"); split(a[2],b,\" \"); w=(\$0 ~ /OVERSPEED/); if ((b[1]+0<=80 && w) || (b[1]+0>80 && !w)) bad=1} END{exit bad?0:1}" $LOG'
check "dashboard shows 40 km/h region, then 90.0 km/h"    'grep -q "t=005\] DASHBOARD speed=39" $LOG && grep -q "t=070\] DASHBOARD speed=90.0" $LOG'
check "lidar 18.00 m / camera 19.00 m reach controller"   'grep -q "t=020\] LIDAR     distance 18.00 m, closing 10.00 m/s" $LOG && grep -q "t=020\] CAMERA    distance 19.00 m" $LOG'
check "obstacle clear at 30 s"                            'grep -q "^\[t=030\] OBSTACLE" $LOG'
check "road closed frame forwarded at 25 s (B hook)"      'grep -q "^\[t=025\] B-STUB    road closed frame: row 4 col 7" $LOG'
check "sensor child exits 0"                              'grep -q "sensor simulator exited with status 0" $LOG'
check "summary: 1 unknown, 1 length, 1 checksum, 1 flood" 'grep -q "unknown_id=1 length=1 checksum=1 malformed=0) floods=1 flood_dropped=8" $LOG'

# ---- Mission 3: fusion, TTC, brake, mute, recovery (default 80 % run) -------------------
check "20 s: fused 18.20 m, TTC 1.82 s < 2.0 s -> BRAKE" \
      'grep -q "^\[t=020\] OBSTACLE  FUSION lidar 18.00 m (var 0.04) + camera 19.00 m (var 0.16) -> 18.20 m (var 0.032), closing 10.00 m/s, TTC 1.82 s < 2.0 s: BRAKE" $LOG'
check "20 s: CRUISE -> BRAKE from the obstacle, music MUTED" \
      'grep -q "^\[t=020\] STATE     CRUISE -> BRAKE (source: obstacle, target 0 km/h.*music MUTED" $LOG'
check "20 s dashboard: BRAKE, MUTED, OBSTACLE warning" \
      'grep -q "t=020\] DASHBOARD.*state=BRAKE media=MUTED warnings=OBSTACLE" $LOG'
check "BRAKE -> STOPPED before the 30 s clear, music back once standing" \
      'grep -Eq "^\[t=02[0-9]\] STATE     BRAKE -> STOPPED \(source: obstacle.*speed 0.0 km/h, music PLAYING" $LOG'
check "30 s: obstacle cleared, STOPPED -> CRUISE, music PLAYING" \
      'grep -q "^\[t=030\] OBSTACLE  obstacle cleared" $LOG && grep -q "^\[t=030\] STATE     STOPPED -> CRUISE.*music PLAYING" $LOG'
check "regeneration logged only while braking (t=20..27)" \
      '[ "$(grep -c "REGEN" $LOG)" -ge 5 ] && [ "$(grep REGEN $LOG | grep -cvE "^\[t=02[0-7]\]")" -eq 0 ]'
check "no low-battery warning in the 80 % run" \
      '! grep -q "LOW BATTERY" $LOG'

# ---- Mission 2: battery (default run) ---------------------------------------------------
check "coulomb counting: 79.44 % after the first driving tick" \
      'grep -q "t=000\] DASHBOARD.*battery=79.44%" $LOG'
check "battery drops at every 5 s dashboard (drain 0.56 %/tick beats regen)" \
      'awk "/DASHBOARD/{split(\$0,a,\"battery=\"); v=a[2]+0; if (n++ && v>=p) bad=1; p=v} END{exit bad?1:0}" $LOG'
check "final charge about 44.5 %" \
      'grep -Eq "t=070\] DASHBOARD.*battery=44\.[0-9][0-9]%" $LOG'

# ---- Mission 2: low-battery run, 21 % --------------------------------------------------
bash run.sh --battery 21 > /tmp/e2e_b21.txt 2>&1; rc21=$?
L21=logs/output.log
check "--battery 21 run exits 0"                          '[ $rc21 -eq 0 ]'
check "21 %: 20.44 % after t=0, LOW BATTERY at t=1 (19.89 %)" \
      'grep -q "t=000\] DASHBOARD.*battery=20.44%" $L21 && grep -q "^\[t=001\] WARNING   LOW BATTERY: charge 19.89% < 20%, speed limited to 30 km/h" $L21'
check "21 %: SLOW because of low-battery, target 30 km/h"  'grep -q "^\[t=002\] STATE     CRUISE -> SLOW (source: low-battery, target 30 km/h" $L21'
check "21 %: exactly one low-battery warning (no flapping)" '[ "$(grep -c "LOW BATTERY" $L21)" -eq 1 ]'
check "21 %: no speed above 30.0 km/h anywhere in the log" \
      '[ -z "$(grep -oE "speed[= ][0-9]+\.[0-9]" $L21 | sed -E "s/speed[= ]//" | awk "\$1>30.0")" ]'
check "21 %: dashboards from 5 s on show SLOW + LOW_BATTERY while driving" \
      'grep -q "t=010\] DASHBOARD speed=29.9.*state=SLOW.*warnings=LOW_BATTERY" $L21 && grep -q "t=040\] DASHBOARD speed=30.0.*state=SLOW.*LOW_BATTERY" $L21'
check "21 %: pack empty (0 %): BATTERY EMPTY warning, braked to a stop and held to 70 s" \
      'grep -q "^\[t=046\] WARNING   BATTERY EMPTY" $L21 && grep -q "STATE     SLOW -> BRAKE (source: battery-empty" $L21 && grep -q "BRAKE -> STOPPED (source: battery-empty" $L21 && grep -q "t=070\] DASHBOARD speed=0.0 km/h.*state=STOPPED.*BATTERY_EMPTY" $L21'
check "21 %: 30 km/h reached and held (30.0)"              'grep -q "t=040\] DASHBOARD speed=30.0" $L21'
check "21 %: obstacle still handled at 20 s"                'grep -q "^\[t=020\] OBSTACLE  FUSION" $L21 && grep -q "^\[t=020\] STATE     SLOW -> BRAKE (source: obstacle" $L21'
check "21 %: driver request stays 90 but speed is capped"  'grep -q "t=010\] DRIVER    request 90 km/h" $L21'
bash run.sh --battery 19 --ticks 3 > /tmp/e2e_b19.txt 2>&1
check "19 %: limited from t=0 (flag set at start)"          'grep -q "^\[t=000\] WARNING   LOW BATTERY: charge 18.44% < 20%" logs/output.log'
bash run.sh --battery 20 --ticks 3 > /tmp/e2e_b20.txt 2>&1
check "20 %: not low at start, low after the first driving tick" 'grep -q "^\[t=000\] WARNING   LOW BATTERY: charge 19.44%" logs/output.log'
bash run.sh --battery 100 --ticks 70 > /tmp/e2e_b100.txt 2>&1
check "100 %: never above 100 %"                            '! grep -oE "battery=[0-9.]+" logs/output.log | sed s/battery=// | awk "\$1>100.0" | grep -q .'
rm -f logs/output.log; bash run.sh > /dev/null 2>&1      # restore the default-run log for the checks below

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

[ $fail -eq 0 ] && echo "e2e: PASS" || echo "e2e: FAIL"
exit $fail
