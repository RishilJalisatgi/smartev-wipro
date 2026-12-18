"""
End-to-end test of the dashboard backend against the real build/smartev binary.

Start the dashboard first (sh dashboard/run_dashboard.sh), then:
    python3 dashboard/tests/test_dashboard_api.py [http://127.0.0.1:5050]

Uses only the Python standard library.
"""
from __future__ import annotations

import json
import os
import signal
import socket
import sys
import threading
import time
import urllib.error
import urllib.request

BASE = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:5050"
results: list[tuple[bool, str]] = []


def check(ok: bool, name: str) -> None:
    results.append((bool(ok), name))
    print(("PASS " if ok else "FAIL ") + name, flush=True)


def call(method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
    req = urllib.request.Request(BASE + path, method=method,
                                 data=json.dumps(body or {}).encode() if method == "POST" else None,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def status() -> dict:
    return call("GET", "/api/status")[1]


def wait_status(want: set[str], timeout: float) -> dict:
    end = time.time() + timeout
    while time.time() < end:
        s = status()
        if s["status"] in want:
            return s
        time.sleep(0.1)
    return status()


class SSE(threading.Thread):
    """Collects 'record' events from /api/stream."""
    def __init__(self, last_id: str | None = None):
        super().__init__(daemon=True)
        self.records: list[dict] = []
        self.ids: list[str] = []
        self.last_id = last_id
        self.stop = False

    def run(self) -> None:
        h = {"Last-Event-ID": self.last_id} if self.last_id else {}
        req = urllib.request.Request(BASE + "/api/stream", headers=h)
        with urllib.request.urlopen(req, timeout=60) as r:
            ev, data, eid = None, [], None
            for raw in r:
                if self.stop:
                    return
                line = raw.decode().rstrip("\n")
                if line.startswith("event:"):
                    ev = line[6:].strip()
                elif line.startswith("data:"):
                    data.append(line[5:].strip())
                elif line.startswith("id:"):
                    eid = line[3:].strip()
                elif line == "":
                    if ev == "record":
                        self.records.append(json.loads("\n".join(data)))
                        self.ids.append(eid)
                    ev, data, eid = None, [], None


def proc_state(pid: int) -> str:
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0]
    except OSError:
        return "gone"


def main() -> None:
    call("POST", "/api/reset")

    # ---- 1. start + single-instance guard
    code, s = call("POST", "/api/start", {"scenario": "normal", "tick_ms": 100})
    check(code == 200 and s["status"] == "running", "start normal scenario (100 ms/tick)")
    code, _ = call("POST", "/api/start", {"scenario": "low", "tick_ms": 100})
    check(code == 409, "second start while running is refused (409)")
    pid = s["pid"]

    sse = SSE()
    sse.start()
    time.sleep(1.5)

    # ---- 2. pause really stops the C processes, resume continues
    code, _ = call("POST", "/api/pause")
    time.sleep(0.4)
    n0 = status()["records"]
    st0 = next((r for r in sse.records if r.get("type") == "start"), {})
    kids = [st0.get("sensor_pid"), st0.get("peer_pid")]
    check(code == 200 and proc_state(pid) == "T", f"pause: controller process stopped (state {proc_state(pid)})")
    check(all(k and proc_state(k) == "T" for k in kids),
          f"pause: sensor simulator and V2V peer stopped too ({[proc_state(k) for k in kids if k]})")
    time.sleep(1.5)
    check(status()["records"] == n0, f"no telemetry while paused ({n0} records)")
    code, _ = call("POST", "/api/resume")
    time.sleep(0.6)
    check(code == 200 and status()["records"] > n0, "resume: telemetry continues")

    # ---- 3. SSE reconnect with Last-Event-ID resumes without duplicates
    sse.stop = True
    mid = sse.ids[-1]
    sse2 = SSE(last_id=mid)
    sse2.start()

    s = wait_status({"completed", "crashed"}, 30)
    check(s["status"] == "completed" and s["returncode"] == 0, f"run completes ({s['message']})")
    time.sleep(0.5)
    first = sse.records[: sse.ids.index(mid) + 1]
    got = first + sse2.records
    with open(os.path.join(s["run_dir"], "telemetry.jsonl")) as f:
        file_recs = [json.loads(l) for l in f if l.strip()]
    strip = [{k: v for k, v in r.items() if k != "_seq"} for r in got]
    check(strip == file_recs, f"SSE delivered exactly telemetry.jsonl after reconnect ({len(got)} records, "
                              f"ticks {sum(r['type'] == 'tick' for r in got)})")

    code, v = call("GET", "/api/verify")
    check(code == 200 and v["passed"] == v["total"], f"normal: telemetry matches C output files ({v['passed']}/{v['total']})")

    # ---- 4. reset mid-run kills the whole process group
    call("POST", "/api/start", {"scenario": "normal", "tick_ms": 250})
    time.sleep(1.0)
    pid = status()["pid"]
    call("POST", "/api/reset")
    time.sleep(0.5)
    s = status()
    check(s["status"] == "idle" and proc_state(pid) in ("gone", "Z"), "reset stops the running simulation")

    # ---- 5. crash detection (process killed externally)
    call("POST", "/api/start", {"scenario": "normal", "tick_ms": 250})
    time.sleep(1.0)
    pid = status()["pid"]
    os.killpg(pid, signal.SIGKILL)
    s = wait_status({"crashed", "completed"}, 10)
    check(s["status"] == "crashed" and "SIGKILL" in s["message"], f"crash detected: {s['message'][:90]}")
    call("POST", "/api/reset")

    # ---- 6. refuse to start when another SmartEV holds UDP 5005
    blocker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    blocker.bind(("127.0.0.1", 5005))
    code, j = call("POST", "/api/start", {"scenario": "normal", "tick_ms": 100})
    blocker.close()
    check(code == 409 and "5005" in j["error"], "start refused while UDP 5005 is in use")

    # ---- 7. other scenarios complete and verify
    for sc in ("low", "low_start"):
        call("POST", "/api/start", {"scenario": sc, "tick_ms": 100})
        s = wait_status({"completed", "crashed"}, 30)
        code, v = call("GET", "/api/verify")
        check(s["status"] == "completed" and v["passed"] == v["total"],
              f"{sc}: completes and telemetry matches C output ({v['passed']}/{v['total']})")
        call("POST", "/api/reset")

    # ---- 8. bad input
    code, _ = call("POST", "/api/start", {"scenario": "nope"})
    check(code == 400, "unknown scenario rejected (400)")

    ok = sum(r[0] for r in results)
    print(f"\n{ok}/{len(results)} dashboard API checks passed")
    sys.exit(0 if ok == len(results) else 1)


if __name__ == "__main__":
    main()
