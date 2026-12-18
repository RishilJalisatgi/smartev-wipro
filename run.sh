#!/usr/bin/env bash
# SmartEV - compile and run. Usage:  bash run.sh [--battery PCT] [--ticks N] [--tick-ms MS]
# Compiles with gcc -Wall -Wextra -std=c11, runs the controller (which forks the
# sensor simulator), prints to the terminal and saves the output to
# logs/output.log. The previous log is kept as logs/output.prev.log.
#
# Person B: build with your own module via
#   PERSON_B_SRC="path/to/b1.c path/to/b2.c" bash run.sh
set -u -o pipefail
cd "$(dirname "${BASH_SOURCE[0]}")" || exit 1

mkdir -p build logs
if [ -f logs/output.log ]; then
    mv -f logs/output.log logs/output.prev.log
fi

PERSON_B_SRC="${PERSON_B_SRC:-integration/stub/personb_stub.c}"

# shellcheck disable=SC2086  # PERSON_B_SRC is a space-separated file list
gcc -Wall -Wextra -std=c11 -Iinclude -o build/smartev src/*.c $PERSON_B_SRC -lm || {
    echo "run.sh: compilation failed" >&2
    exit 1
}

./build/smartev "$@" 2>&1 | tee logs/output.log
exit "${PIPESTATUS[0]}"
