"""
SmartEV dashboard backend (Flask).

The C program build/smartev is the only vehicle controller. This server just:
  * starts it in its own run directory with
        --battery <pct> --telemetry telemetry.jsonl --tick-ms <ms>
  * tails the JSON Lines telemetry it writes and streams every record to the
    browser with Server-Sent Events (SSE)
  * pauses / resumes it with SIGSTOP / SIGCONT on its process group (the
    controller, the sensor-simulator child and the V2V neighbouring-vehicle
    child stop together, so their lock-step pipe protocols are unaffected)
  * stops it on reset, and reports crashes, stalls and completion.

Nothing in here computes vehicle values.
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import socket
import subprocess
import threading
import time
import uuid
from pathlib import Path

from flask import Flask, Response, abort, jsonify, render_template, request, send_file

import verify as verify_mod

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
BINARY = Path(os.environ.get("SMARTEV_BINARY", ROOT / "build" / "smartev"))
# Run folders live on the Linux filesystem by default: reading a file that is still
# being written on /mnt/c (drvfs, possibly OneDrive-synced) can fail with ENODATA.
RUNS_DIR = Path(os.environ.get("SMARTEV_RUNS_DIR",
                               Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state"))
                               / "smartev-dashboard" / "runs"))
KEEP_RUNS = 10
V2V_PORT = 5005                       # must match V2V_PORT in src/personb/v2v.h
TELEMETRY = "telemetry.jsonl"

SCENARIOS = {
    "normal":    {"label": "Normal drive - 80 % charge", "args": ["--battery", "80"]},
    "low":       {"label": "Low battery - 21 % charge", "args": ["--battery", "21"]},
    "low_start": {"label": "Starts below 20 % - 19 % charge", "args": ["--battery", "19"]},
}
TICK_SPEEDS = [100, 250, 500, 1000]   # ms per simulated second
DEFAULT_TICK_MS = 500
RUN_FILES = {"gps.csv", "dtc_report.txt", "simulation_output.txt", TELEMETRY, "stderr.txt"}


class Busy(Exception):
    pass


def v2v_port_free() -> bool:
    """True if UDP 127.0.0.1:5005 can be bound (no other SmartEV is running)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", V2V_PORT))
        return True
    except OSError:
        return False
    finally:
        s.close()


def binary_info() -> dict:
    info = {"path": str(BINARY), "exists": BINARY.exists(), "stale": False}
    if info["exists"]:
        bin_m = BINARY.stat().st_mtime
        srcs = [p for pat in ("src/*.c", "src/personb/*.[ch]", "include/*.h") for p in ROOT.glob(pat)]
        info["stale"] = any(p.stat().st_mtime > bin_m for p in srcs)
    return info


class SimManager:
    def __init__(self) -> None:
        self.cond = threading.Condition()
        self._reset_fields()

    def _reset_fields(self) -> None:
        self.run_id: str | None = None
        self.records: list[dict] = []
        self.status = "idle"          # idle | running | paused | completed | crashed | stopped
        self.message = ""
        self.scenario: str | None = None
        self.tick_ms = DEFAULT_TICK_MS
        self.proc: subprocess.Popen | None = None
        self.run_dir: Path | None = None
        self.returncode: int | None = None
        self.stalled = False
        self.status_version = 0
        self.parse_errors = 0
        self.command = ""

    # ---------- helpers (call with self.cond held) ----------
    def _bump(self) -> None:
        self.status_version += 1
        self.cond.notify_all()

    def snapshot(self) -> dict:
        return {
            "run_id": self.run_id, "status": self.status, "message": self.message,
            "scenario": self.scenario, "tick_ms": self.tick_ms, "records": len(self.records),
            "returncode": self.returncode, "stalled": self.stalled,
            "pid": self.proc.pid if self.proc else None,
            "run_dir": str(self.run_dir) if self.run_dir else None,
            "parse_errors": self.parse_errors, "command": self.command,
        }

    # ---------- control ----------
    def start(self, scenario: str, tick_ms: int) -> dict:
        if scenario not in SCENARIOS:
            raise ValueError(f"unknown scenario '{scenario}'")
        if tick_ms not in TICK_SPEEDS:
            raise ValueError(f"tick_ms must be one of {TICK_SPEEDS}")
        b = binary_info()
        if not b["exists"]:
            raise FileNotFoundError(f"{BINARY} not found - run 'make' in {ROOT}")
        with self.cond:
            if self.status in ("running", "paused"):
                raise Busy("a simulation is already running - pause or reset it first")
            if not v2v_port_free():
                raise Busy(f"UDP 127.0.0.1:{V2V_PORT} is in use - another SmartEV "
                           "simulation is running (e.g. from a terminal)")
            self._reset_fields()
            self.run_id = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
            self.scenario, self.tick_ms = scenario, tick_ms
            self.run_dir = RUNS_DIR / f"{self.run_id}_{scenario}"
            self.run_dir.mkdir(parents=True)
            cmd = [str(BINARY), *SCENARIOS[scenario]["args"], "--telemetry", TELEMETRY,
                   "--tick-ms", str(tick_ms)]
            out = open(self.run_dir / "simulation_output.txt", "wb")
            err = open(self.run_dir / "stderr.txt", "wb")
            try:
                self.proc = subprocess.Popen(cmd, cwd=self.run_dir, stdout=out, stderr=err,
                                             stdin=subprocess.DEVNULL, start_new_session=True)
            finally:
                out.close()
                err.close()
            self.status = "running"
            self.command = " ".join(["build/smartev", *cmd[1:]])
            self.message = "started: " + self.command
            if b["stale"]:
                self.message += " (warning: binary older than sources - run make)"
            self._bump()
            threading.Thread(target=self._reader, args=(self.run_id, self.proc, self.run_dir),
                             daemon=True).start()
        self._prune_runs()
        return self.snapshot()

    def _signal(self, sig: int) -> None:
        if self.proc and self.proc.poll() is None:
            os.killpg(self.proc.pid, sig)

    def pause(self) -> dict:
        with self.cond:
            if self.status != "running":
                raise Busy("simulation is not running")
            self._signal(signal.SIGSTOP)
            self.status, self.message = "paused", "paused (SIGSTOP to process group)"
            self._bump()
            return self.snapshot()

    def resume(self) -> dict:
        with self.cond:
            if self.status != "paused":
                raise Busy("simulation is not paused")
            self._signal(signal.SIGCONT)
            self.status, self.message = "running", "resumed"
            self._bump()
            return self.snapshot()

    def stop_process(self) -> None:
        p = self.proc
        if p and p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGCONT)
                os.killpg(p.pid, signal.SIGTERM)
                p.wait(timeout=3)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait(timeout=3)

    def reset(self) -> dict:
        with self.cond:
            self.stop_process()
            self._reset_fields()
            self.message = "reset"
            self._bump()
            return self.snapshot()

    # ---------- telemetry reader ----------
    def _ingest(self, run_id: str, line: bytes) -> bool:
        """Parse one JSONL line and publish it. Returns False if the run was reset."""
        line = line.strip()
        with self.cond:
            if self.run_id != run_id:
                return False
            if not line:
                return True
            try:
                rec = json.loads(line)
            except (json.JSONDecodeError, UnicodeDecodeError):
                self.parse_errors += 1
                return True
            rec["_seq"] = len(self.records)
            self.records.append(rec)
            if self.stalled:
                self.stalled = False
                self._bump()
            self.cond.notify_all()
        return True

    def _reader(self, run_id: str, proc: subprocess.Popen, run_dir: Path) -> None:
        """Tail telemetry.jsonl by byte offset; always ends in _finish()."""
        reader_error = None
        try:
            self._read_loop(run_id, proc, run_dir / TELEMETRY)
        except Exception as e:                       # never leave a run unreaped
            reader_error = f"{type(e).__name__}: {e}"
        finally:
            self._finish(run_id, proc, run_dir, reader_error)

    def _read_loop(self, run_id: str, proc: subprocess.Popen, path: Path) -> None:
        offset, buf, last_rx, exited_drains = 0, b"", time.time(), 0
        while True:
            data = b""
            try:
                with open(path, "rb") as f:          # reopen each poll: robust on drvfs/9p
                    f.seek(offset)
                    data = f.read(1 << 16)
            except OSError:                          # not created yet / transient read error
                data = b""
            if data:
                offset += len(data)
                buf += data
                *lines, buf = buf.split(b"\n")
                for ln in lines:
                    if not self._ingest(run_id, ln):
                        return
                last_rx = time.time()
                continue
            if proc.poll() is not None:
                exited_drains += 1
                if exited_drains >= 3:               # a few empty reads after exit: done
                    if buf.strip():
                        self._ingest(run_id, buf)
                    return
                time.sleep(0.05)
                continue
            with self.cond:
                if self.run_id != run_id:
                    return
                limit = max(5.0, 8 * self.tick_ms / 1000)
                if self.status == "paused":
                    last_rx = time.time()
                elif self.status == "running" and not self.stalled and time.time() - last_rx > limit:
                    self.stalled = True
                    self.message = f"no telemetry for {limit:.0f} s - simulation may be stalled"
                    self._bump()
            time.sleep(0.05)

    def _finish(self, run_id: str, proc: subprocess.Popen, run_dir: Path,
                reader_error: str | None = None) -> None:
        rc = proc.wait()
        with self.cond:
            if self.run_id != run_id:
                return
            self.returncode = rc
            end = next((r for r in reversed(self.records) if r.get("type") == "end"), None)
            ticks = sum(1 for r in self.records if r.get("type") == "tick")
            if reader_error:
                self.status = "crashed"
                self.message = f"dashboard telemetry reader failed: {reader_error} (exit code {rc})"
            elif rc == 0 and end and end.get("completed"):
                self.status = "completed"
                self.message = f"completed: {ticks} ticks, exit code 0"
            else:
                why = []
                if rc < 0:
                    why.append(f"killed by signal {-rc} ({signal.Signals(-rc).name})")
                elif rc != 0:
                    why.append(f"exit code {rc}")
                if not end:
                    why.append("no end-of-run telemetry record")
                if not self.records:
                    why.append("no telemetry received")
                try:
                    tail = (run_dir / "stderr.txt").read_text(errors="replace").strip()[-300:]
                except OSError:
                    tail = ""
                if tail:
                    why.append("stderr: " + tail)
                self.status = "crashed"
                self.message = f"simulation ended abnormally after {ticks} ticks: " + "; ".join(why)
            self.stalled = False
            self._bump()

    def _prune_runs(self) -> None:
        if not RUNS_DIR.exists():
            return
        runs = sorted((p for p in RUNS_DIR.iterdir() if p.is_dir()), key=lambda p: p.name)
        for old in runs[:-KEEP_RUNS]:
            if self.run_dir and old == self.run_dir:
                continue
            shutil.rmtree(old, ignore_errors=True)


sim = SimManager()
app = Flask(__name__)


def err(msg: str, code: int):
    return jsonify({"error": msg, "state": sim.snapshot()}), code


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/config")
def config():
    return jsonify({
        "scenarios": [{"id": k, "label": v["label"],
                       "command": " ".join(["build/smartev", *v["args"]])} for k, v in SCENARIOS.items()],
        "tick_speeds": TICK_SPEEDS, "default_tick_ms": DEFAULT_TICK_MS,
        "binary": binary_info(), "v2v_port_free": v2v_port_free(),
    })


@app.get("/api/status")
def status():
    with sim.cond:
        return jsonify(sim.snapshot())


@app.post("/api/start")
def start():
    body = request.get_json(silent=True) or {}
    try:
        return jsonify(sim.start(body.get("scenario", "normal"),
                                 int(body.get("tick_ms", DEFAULT_TICK_MS))))
    except Busy as e:
        return err(str(e), 409)
    except (ValueError, TypeError) as e:
        return err(str(e), 400)
    except FileNotFoundError as e:
        return err(str(e), 500)


@app.post("/api/pause")
def pause():
    try:
        return jsonify(sim.pause())
    except Busy as e:
        return err(str(e), 409)


@app.post("/api/resume")
def resume():
    try:
        return jsonify(sim.resume())
    except Busy as e:
        return err(str(e), 409)


@app.post("/api/reset")
def reset():
    return jsonify(sim.reset())


@app.get("/api/stream")
def stream():
    """SSE: replays the current run from the start (or from Last-Event-ID), then live."""
    last = request.headers.get("Last-Event-ID") or request.args.get("last", "")
    want_run, _, seq = last.partition(":")
    try:
        start_seq = int(seq) + 1
    except ValueError:
        start_seq = 0

    def gen():
        with sim.cond:
            run = sim.run_id
            nxt = start_seq if (want_run and want_run == run) else 0
            seen_ver = -1
        yield "retry: 1500\n\n"
        while True:
            out = []
            with sim.cond:
                if sim.run_id != run:                       # new run or reset
                    run, nxt = sim.run_id, 0
                    seen_ver = -1
                if sim.status_version == seen_ver and nxt >= len(sim.records):
                    sim.cond.wait(timeout=15)
                if sim.run_id != run:
                    continue
                if sim.status_version != seen_ver:
                    seen_ver = sim.status_version
                    out.append(f"event: status\ndata: {json.dumps(sim.snapshot())}\n\n")
                while nxt < len(sim.records):
                    rec = sim.records[nxt]
                    out.append(f"event: record\nid: {run}:{nxt}\ndata: {json.dumps(rec)}\n\n")
                    nxt += 1
            yield "".join(out) if out else ": keep-alive\n\n"

    return Response(gen(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


@app.get("/api/files/<name>")
def run_file(name: str):
    with sim.cond:
        rd = sim.run_dir
    if name not in RUN_FILES or rd is None:
        abort(404)
    p = rd / name
    if not p.exists():
        abort(404)
    return send_file(p, mimetype="text/plain")


@app.get("/api/verify")
def verify_run():
    with sim.cond:
        rd, status_ = sim.run_dir, sim.status
    if rd is None:
        return err("no run to verify", 404)
    if status_ in ("running", "paused"):
        return err("wait until the simulation has finished", 409)
    return jsonify(verify_mod.verify_run_dir(rd))


if __name__ == "__main__":
    import atexit
    import argparse

    ap = argparse.ArgumentParser(description="SmartEV dashboard")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5050)
    a = ap.parse_args()
    atexit.register(sim.stop_process)
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda *_: (sim.stop_process(), os._exit(0)))
    print(f" * SmartEV dashboard: http://{a.host}:{a.port}/  (binary: {BINARY})")
    app.run(host=a.host, port=a.port, threaded=True, debug=False, use_reloader=False)
