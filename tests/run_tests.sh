#!/usr/bin/env bash
# Builds and runs every Person A test (unit, mock integration, end-to-end).
# Usage: bash tests/run_tests.sh      (all inside WSL/Linux, no chmod needed)
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
mkdir -p build/tests
CFLAGS="-Wall -Wextra -std=c11 -Iinclude -Itests"
SRC=src
core_no_main() { ls $SRC/*.c | grep -v '/main.c$'; }
status=0

build_run() {   # name, sources...
    local name=$1; shift
    gcc $CFLAGS -o build/tests/$name "$@" || { echo "BUILD FAIL: $name"; status=1; return; }
    ./build/tests/$name > build/tests/$name.out 2>&1; local rc=$?
    grep -E "^test_|FAIL" build/tests/$name.out
    [ $rc -eq 0 ] || status=1
}

build_run test_can_frame      tests/test_can_frame.c $SRC/can_frame.c
build_run test_security       tests/test_security.c  $SRC/can_security.c $SRC/can_dispatch.c $SRC/can_frame.c
build_run test_dispatch       tests/test_dispatch.c  $SRC/can_dispatch.c $SRC/can_frame.c
build_run test_scheduler      tests/test_scheduler.c $SRC/scheduler.c
build_run test_sensor_script  tests/test_sensor_script.c $SRC/sensor_sim.c $SRC/can_frame.c
build_run test_vehicle        tests/test_vehicle.c   $SRC/vehicle.c $SRC/warnings.c
build_run test_pid            tests/test_pid.c       $SRC/pid.c $SRC/motor.c -lm
build_run test_arbitration    tests/test_arbitration.c $SRC/arbitration.c
build_run test_media          tests/test_media.c     $SRC/media.c
build_run test_drive          tests/test_drive.c     $SRC/drive.c $SRC/pid.c $SRC/motor.c $SRC/arbitration.c $SRC/media.c $SRC/vehicle.c $SRC/warnings.c $SRC/logging.c -lm
build_run test_battery        tests/test_battery.c   $SRC/battery.c $SRC/arbitration.c $SRC/vehicle.c $SRC/warnings.c $SRC/logging.c -lm
build_run test_obstacle       tests/test_obstacle.c  $SRC/obstacle.c $SRC/vehicle.c $SRC/warnings.c $SRC/logging.c -lm
build_run test_missions       tests/test_missions.c  $SRC/drive.c $SRC/pid.c $SRC/motor.c $SRC/arbitration.c $SRC/media.c $SRC/vehicle.c $SRC/warnings.c $SRC/logging.c $SRC/battery.c $SRC/obstacle.c -lm
build_run test_controller_integration tests/test_controller_integration.c tests/mocks/personb_mock.c $(core_no_main) -lm

bash tests/e2e.sh || status=1

[ $status -eq 0 ] && echo "ALL TESTS PASSED" || echo "SOME TESTS FAILED"
exit $status
