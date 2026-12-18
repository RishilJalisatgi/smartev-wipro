#!/bin/sh
# Launch the SmartEV dashboard on http://127.0.0.1:5050/
#   sh dashboard/run_dashboard.sh            (from the project root)
#   PORT=8080 sh dashboard/run_dashboard.sh  (other port)
# Creates a Python virtualenv (default ~/.venvs/smartev-dashboard) with Flask
# on first use, builds ./smartev with make if needed, then starts the server.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
VENV="${SMARTEV_VENV:-$HOME/.venvs/smartev-dashboard}"
PORT="${PORT:-5050}"

if [ ! -x "$VENV/bin/python" ] || ! "$VENV/bin/python" -c "import flask" 2>/dev/null; then
    echo "[dashboard] creating virtualenv in $VENV"
    if ! python3 -m venv "$VENV" 2>/dev/null; then
        # Ubuntu without python3-venv/ensurepip: create without pip, then bootstrap pip
        python3 -m venv --without-pip "$VENV"
        curl -sSfL https://bootstrap.pypa.io/get-pip.py -o "$VENV/get-pip.py"
        "$VENV/bin/python" "$VENV/get-pip.py" -q
    fi
    "$VENV/bin/python" -m pip install -q -r "$HERE/requirements.txt"
fi

echo "[dashboard] building smartev (make)"
make -C "$ROOT" --no-print-directory

cd "$HERE"
exec "$VENV/bin/python" app.py --port "$PORT" "$@"
