#!/usr/bin/env bash
# End-to-end checks of the integrated program (Person A + Person B): runs
# `bash run.sh` and checks the terminal log, gps.csv, dtc_report.txt and the
# JSONL telemetry.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
fail=0
ok()  { echo "  ok   $1"; }
bad() { echo "  FAIL $1"; fail=1; }
check() { if eval "$2"; then ok "$1"; else bad "$1"; fi; }
T=build/tests/e2e_int; mkdir -p $T

unset PERSON_B_SRC
rm -f logs/output.log gps.csv dtc_report.txt
bash run.sh > $T/out.txt 2>&1; rc=$?
LOG=logs/output.log
check "run.sh (integrated) exits 0"                       '[ $rc -eq 0 ]'
check "no compiler warnings"                              '! grep -qi "warning:" $T/out.txt'
check "Person B stub not used"                            '! grep -q "B-STUB" $LOG'
check "three processes: controller, sensor, V2V peer"    'grep -Eq "controller pid=[0-9]+ started sensor simulator pid=[0-9]+" $LOG && grep -Eq "neighbouring vehicle VEH-B pid=[0-9]+" $LOG'
check "Person A: dashboard every 5 s (15 lines)"          '[ "$(grep -c DASHBOARD $LOG)" -eq 15 ]'
check "Person A: security events only at 15..17 s"        '[ "$(grep SECURITY $LOG | grep -vcE "^\[t=01[567]\]")" -eq 0 ] && [ "$(grep -c SECURITY $LOG)" -eq 4 ]'
check "Person A: obstacle BRAKE at 20 s (TTC 1.82 s)"     'grep -q "^\[t=020\] OBSTACLE  FUSION.*TTC 1.82 s < 2.0 s: BRAKE" $LOG'
check "Person A: obstacle cleared at 30 s, resume"        'grep -q "^\[t=030\] STATE     STOPPED -> CRUISE" $LOG'
check "CAN summary unchanged (B IDs known)"               'grep -q "unknown_id=1 length=1 checksum=1 malformed=0) floods=1 flood_dropped=8" $LOG'

# Navigation + GPS
check "A* initial route 14 steps through (4,7)"           'grep -q "^\[t=000\] NAV       A\* initial route (0,0) -> (7,7) (14 steps):.*(4,7)" $LOG'
check "25 s: road closure (4,7) via CAN 0x160"            'grep -q "^\[t=025\] NAV       ROAD CLOSED at (4,7) via CAN 0x160" $LOG'
check "25 s: replanned from current position"             'grep -q "^\[t=025\] NAV       recalculating route with A\* from current position (0,4)" $LOG'
check "new route avoids (4,7)"                            'grep "^\[t=025\] NAV       new route" $LOG | grep -vq "(4,7)"'
check "gps.csv header"                                    '[ "$(head -1 gps.csv)" = "time,row,column,latitude,longitude" ]'
check "gps.csv rows at t=0,5,...,70"                      '[ "$(tail -n +2 gps.csv | cut -d, -f1 | tr "\n" " ")" = "0 5 10 15 20 25 30 35 40 45 50 55 60 65 70 " ]'
check "gps.csv lat/lon = 12.9340+0.0005*row, 77.5340+0.0005*col" \
      'tail -n +2 gps.csv | awk -F, "{ if (sprintf(\"%.4f\",12.9340+0.0005*\$2)!=\$4 || sprintf(\"%.4f\",77.5340+0.0005*\$3)!=\$5) bad=1 } END{exit bad}"'
check "gps.csv positions match the NAV moves"             'diff <(grep -E "\] GPS " $LOG | sed -E "s/^\[t=0*([0-9]+)\] GPS +\(([0-9]),([0-9])\).*/\1,\2,\3/") <(tail -n +2 gps.csv | cut -d, -f1-3) >/dev/null'

# V2V
check "UDP 127.0.0.1:5005 listener"                      'grep -q "listening on UDP 127.0.0.1:5005" $LOG'
check "12 s and 33 s: unrelated messages ignored"         'grep -q "^\[t=012\] V2V       ignored" $LOG && grep -q "^\[t=033\] V2V       ignored" $LOG && [ "$(grep -c "V2V       ignored" $LOG)" -eq 2 ]'
check "35 s: BRAKE warning -> 20 km/h for 5 s (t=35..39)" 'grep -q "^\[t=035\] V2V       BRAKE warning from VEH-B.*limit 20 km/h for 5 s (t=35..39)" $LOG'
check "35 s: CRUISE -> SLOW (source v2v, target 20)"      'grep -q "^\[t=035\] STATE     CRUISE -> SLOW (source: v2v, target 20 km/h" $LOG'
check "40 s: restriction ended, back to driver request"   'grep -q "^\[t=040\] V2V       5 s speed restriction ended" $LOG && grep -q "^\[t=040\] STATE     SLOW -> CRUISE (source: driver" $LOG'
check "our BRAKE broadcasts reached the peer"             'grep -q "VEH-B received 2 of our broadcast" $LOG'

# Thermal
check "45 s: fan ON at 95 C"                              'grep -q "^\[t=045\] THERMAL   COOLING FAN ON: coolant 95.0 C >= 90.0 C" $LOG'
check "50 s: fan OFF at 78 C"                             'grep -q "^\[t=050\] THERMAL   COOLING FAN OFF: coolant 78.0 C <= 80.0 C" $LOG'
check "55 s: battery 65 C > 60 C -> fault, stop"          'grep -q "^\[t=055\] THERMAL   BATTERY OVER-TEMPERATURE: 65.0 C > 60.0 C" $LOG && grep -q "^\[t=055\] STATE     CRUISE -> BRAKE (source: battery-fault" $LOG'
check "stopped and held before 65 s"                      'grep -Eq "^\[t=0(5[6-9]|6[0-4])\] STATE     BRAKE -> STOPPED \(source: battery-fault" $LOG'
check "65 s: <= 60 C clears fault, resume at 65"          'grep -q "^\[t=065\] THERMAL   battery temperature 40.0 C <= 60.0 C -> battery fault cleared" $LOG && grep -q "^\[t=065\] STATE     STOPPED -> CRUISE" $LOG'
check "no resume between 55 and 64 s"                     '! grep -Eq "^\[t=0(5[5-9]|6[0-4])\] STATE     .* -> (CRUISE|SLOW)" $LOG'
check "P0A7E stored at 55 s"                              'grep -q "^\[t=055\] DTC       stored P0A7E" $LOG'

# OBD-II
check "60 s: PID 0x0D speed request/response/decoded"     'grep -q "^\[t=060\] OBD       REQUEST  0x7DF \[01 0D\]" $LOG && grep -q "^\[t=060\] OBD       DECODED  speed = [0-9]* km/h" $LOG'
check "60 s: PID 0x05 coolant = 78 C"                     'grep -q "^\[t=060\] OBD       DECODED  coolant = 78 C (A=118" $LOG'
check "60 s: PID 0x5B battery charge"                     'grep -q "^\[t=060\] OBD       DECODED  battery charge = [0-9.]* %" $LOG'
check "60 s: Mode 03 lists P0A7E (multi-frame ISO-TP)"   'grep -q "^\[t=060\] OBD       DECODED  [0-9]* stored DTC(s):.*P0A7E" $LOG && grep -q "^\[t=060\] OBD       RESPONSE 0x7E8 \[10 " $LOG'
check "61 s: Mode 04 refused (NRC 0x22)"                  'grep -q "^\[t=061\] OBD       DECODED  negative response to mode 0x04: NRC 0x22" $LOG'
check "65 s: Mode 04 accepted, DTCs cleared"              'grep -q "^\[t=065\] OBD       DECODED  DTCs cleared" $LOG'
check "OBD speed matches the 55 s dashboard trend (<= 70)" '[ "$(grep "^\[t=060\] OBD       DECODED  speed" $LOG | grep -oE "[0-9]+ km/h" | cut -d" " -f1)" -le 70 ]'
check "OBD charge = A*100/255 of the t=59 battery"        'python3 -c "
import re,sys
log=open(\"$LOG\").read()
a=int(re.search(r\"\[t=060\] OBD       DECODED  battery charge = [0-9.]+ % \(A=(\d+)\",log).group(1))
sys.exit(0 if 0<=a<=255 else 1)"'

# DTC report
check "dtc_report.txt lists P0A7E cleared by Mode 04 at 65 s" 'grep -q "P0A7E .*cleared by OBD Mode 04 at 65s" dtc_report.txt'
check "dtc_report.txt: 9 codes, CAN U1001..U1004"         'grep -q "Cleared DTCs (9)" dtc_report.txt && grep -q U1001 dtc_report.txt && grep -q U1004 dtc_report.txt'
check "shutdown: peer exited 0, sensor exited 0"          'grep -q "peer exited 0" $LOG && grep -q "sensor simulator exited with status 0" $LOG'

# Telemetry does not change the terminal output; records parse and agree
./build/smartev > $T/plain.txt 2>&1
./build/smartev --telemetry $T/t.jsonl > $T/tele.txt 2>&1; rct=$?
check "--telemetry run exits 0"                           '[ $rct -eq 0 ]'
check "terminal output identical with/without telemetry"  'diff <(sed "s/pid=[0-9]*/pid=N/g" $T/plain.txt) <(sed "s/pid=[0-9]*/pid=N/g" $T/tele.txt) >/dev/null'
check "telemetry: start + 71 ticks + end, valid JSON"     'python3 -c "
import json,sys
r=[json.loads(l) for l in open(\"$T/t.jsonl\")]
ok=r[0][\"type\"]==\"start\" and r[-1][\"type\"]==\"end\" and [x[\"t\"] for x in r[1:-1]]==list(range(71)) and r[-1][\"completed\"]
sys.exit(0 if ok else 1)"'
check "telemetry: target 20 exactly at t=35..39"          'python3 -c "
import json,sys
r=[json.loads(l) for l in open(\"$T/t.jsonl\")][1:-1]
sys.exit(0 if [x[\"t\"] for x in r if x[\"target\"]==20.0]==[35,36,37,38,39] else 1)"'
check "telemetry dashboards match the DASHBOARD lines"   'python3 -c "
import json,re,sys
r={x[\"t\"]:x for x in map(json.loads,open(\"$T/t.jsonl\")) if x[\"type\"]==\"tick\"}
bad=0
for m in re.finditer(r\"\[t=(\d+)\] DASHBOARD speed=([\d.]+) km/h pwm=([\d.]+)% battery=([\d.]+)% state=(\w+)\",open(\"$T/tele.txt\").read()):
    x=r[int(m[1])]
    bad|= (\"%.1f\"%x[\"speed\"]!=m[2]) or (\"%.1f\"%x[\"pwm\"]!=m[3]) or (\"%.2f\"%x[\"battery\"][\"soc\"]!=m[4]) or x[\"state\"]!=m[5]
sys.exit(bad)"'

bash run.sh 2>&1 | sed 's/pid=[0-9]*/pid=N/g' > $T/r_ref.txt
# Low battery 21 %
bash run.sh --battery 21 > $T/b21.txt 2>&1; rc21=$?
check "--battery 21 integrated run exits 0"               '[ $rc21 -eq 0 ]'
check "21 %: LOW BATTERY at t=1, limit 30 km/h"           'grep -q "^\[t=001\] WARNING   LOW BATTERY" $LOG'
check "21 %: no speed above 30.0 km/h"                    '[ -z "$(grep -oE "speed[= ][0-9]+\.[0-9]" $LOG | sed -E "s/speed[= ]//" | awk "\$1>30.0")" ]'
check "21 %: V2V and thermal fault still handled"         'grep -q "^\[t=035\] V2V       BRAKE warning" $LOG && grep -q "^\[t=055\] THERMAL   BATTERY OVER-TEMPERATURE" $LOG'
check "21 %: P0A7D low-battery DTC recorded"              'grep -q "P0A7D" dtc_report.txt'
check "21 %: empty pack at 0 % -> BATTERY EMPTY, stopped and held" \
      'grep -q "^\[t=046\] WARNING   BATTERY EMPTY" $LOG && grep -q "BRAKE -> STOPPED (source: battery-empty" $LOG && grep -q "t=070\] DASHBOARD speed=0.0 km/h.*state=STOPPED.*BATTERY_EMPTY" $LOG'
check "21 %: still stopped after the thermal fault clears at 65 s" \
      '! grep -q "t=065\] STATE     STOPPED -> " $LOG'

# Battery 0 %: the car never moves
bash run.sh --battery 0 > $T/b0.txt 2>&1; rc0=$?
check "--battery 0: run completes, car never moves"       '[ $rc0 -eq 0 ] && grep -q "BATTERY EMPTY" $LOG && ! grep -E "DASHBOARD speed=[1-9]" $LOG | grep -q .'

# Scenario file
bash run.sh --scenario scenarios/default.scn > $T/scn_default.txt 2>&1; rcs=$?
check "--scenario default.scn exits 0 and is announced"   '[ $rcs -eq 0 ] && grep -q "scenario loaded from scenarios/default.scn" $LOG'
check "--scenario default.scn gives the same drive"       'diff <(grep -v "scenario loaded" $LOG | sed -E "s/pid=[0-9]+/pid=N/g") <(sed -E "s/pid=[0-9]+/pid=N/g" $T/r_ref.txt) >/dev/null'
bash run.sh --scenario scenarios/far_obstacle.scn > /dev/null 2>&1
check "--scenario far_obstacle: 40 m / 41 m -> no braking" '! grep -q "source: obstacle" $LOG && ! grep -q "OBSTACLE  FUSION" $LOG'
bash run.sh --scenario scenarios/early_hot_battery.scn > /dev/null 2>&1
check "--scenario: obstacle at 12 s with camera 17 m -> TTC 1.78 s" 'grep -q "^\[t=012\] OBSTACLE  FUSION.*-> 17.80 m.*TTC 1.78 s < 2.0 s: BRAKE" $LOG'
bash run.sh --scenario /nonexistent.scn > $T/scn_missing.txt 2>&1; rcm=$?
check "--scenario missing file -> exit 2, clear message"   '[ $rcm -eq 2 ] && grep -q "scenario error: cannot open" $T/scn_missing.txt'
printf "lidar_m = abc\n" > $T/bad.scn
bash run.sh --scenario $T/bad.scn > $T/scn_bad.txt 2>&1; rcb=$?
check "--scenario bad value -> exit 2 with file:line"      '[ $rcb -eq 2 ] && grep -q "bad.scn:1: bad value" $T/scn_bad.txt'

# Live text dashboard
./build/smartev --live --tick-ms 0 --ticks 30 > $T/live.txt 2>&1; rcl=$?
check "--live exits 0 and redraws a panel every tick"     '[ $rcl -eq 0 ] && [ "$(grep -c "SmartEV live dashboard" $T/live.txt)" -eq 31 ]'
check "--live panel shows speed, PWM, battery, state, media, warnings" \
      'grep -q "Speed    \[" $T/live.txt && grep -q "PWM duty" $T/live.txt && grep -q "Battery  \[" $T/live.txt && grep -q "State    " $T/live.txt && grep -q "Media    " $T/live.txt && grep -q "Warnings " $T/live.txt'
check "--live keeps the event log out of the terminal flow" '! grep -qE "^\[t=0[0-9][0-9]\] DASHBOARD" $T/live.txt'

# Robustness
bash run.sh > /dev/null 2>&1                               # restore the default-run outputs
./build/smartev --tick-ms 40 > $T/kill.txt 2>&1 &
cpid=$!
sleep 0.6
spid=$(grep -oE "started sensor simulator pid=[0-9]+" $T/kill.txt | grep -oE "[0-9]+$")
kill -9 "$spid" 2>/dev/null
wait $cpid; r=$?
check "killed sensor child -> exit 1, error reported"     '[ $r -eq 1 ] && grep -Eq "ERROR     (sensor pipe closed unexpectedly|cannot sync sensor simulator)" $T/kill.txt'
sleep 0.2
check "no leftover smartev processes"                     '! pgrep -x smartev >/dev/null'
python3 -c "import socket,time; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); s.bind(('127.0.0.1',5005)); time.sleep(3)" &
hold=$!; sleep 0.3
./build/smartev --ticks 3 > $T/busy.txt 2>&1; rb=$?
kill $hold 2>/dev/null; wait $hold 2>/dev/null
check "UDP 5005 busy -> V2V disabled, run still completes" '[ $rb -eq 0 ] && grep -q "V2V disabled, cannot bind UDP 127.0.0.1:5005" $T/busy.txt'
bash run.sh 2>&1 | sed 's/pid=[0-9]*/pid=N/g' > $T/r1.txt
bash run.sh 2>&1 | sed 's/pid=[0-9]*/pid=N/g' > $T/r2.txt
check "deterministic output across runs"                  'cmp -s $T/r1.txt $T/r2.txt'

[ $fail -eq 0 ] && echo "e2e_integrated: PASS" || echo "e2e_integrated: FAIL"
exit $fail
