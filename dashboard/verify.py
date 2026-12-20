"""
Cross-check one run's JSON telemetry against the C program's own outputs:
the terminal log (simulation_output.txt), gps.csv and dtc_report.txt.

This is a verification tool only: the dashboard never parses terminal text to
display values, it uses telemetry.jsonl. Here the terminal text and the files
are the independent reference the telemetry must agree with.

    python3 verify.py <run_dir>
"""
from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path

LINE_RE = re.compile(r"^\[t=(\d{3})\] (.{9}) (.*)$", re.M)
DASH_RE = re.compile(r"^\[t=(\d+)\] DASHBOARD speed=([\d.]+) km/h pwm=([\d.]+)% battery=([\d.]+)% "
                     r"state=(\w+) media=(\w+) warnings=(\S+)$", re.M)
STATE_RE = re.compile(r"^\[t=(\d+)\] STATE     \w+ -> (\w+) \(source: ([\w-]+), target (\d+) km/h, "
                      r"speed ([\d.]+) km/h, music (\w+)\)$", re.M)
DTC_RE = re.compile(r"^  ([PCBU][0-9A-F]{4}) +(.+?) +(\d+)s +(\d+)s +(\d+)  (.+)$", re.M)
SUMMARY_RE = re.compile(r"CAN frames seen=(\d+) accepted=(\d+) rejected\(unknown_id=(\d+) length=(\d+) "
                        r"checksum=(\d+) malformed=(\d+)\) floods=(\d+) flood_dropped=(\d+)")


def verify_run_dir(run_dir: str | Path) -> dict:
    rd = Path(run_dir)
    checks: list[dict] = []

    def check(name: str, ok: bool, detail: str = "") -> None:
        checks.append({"name": name, "pass": bool(ok), "detail": detail})

    try:
        recs = [json.loads(l) for l in (rd / "telemetry.jsonl").read_text().splitlines() if l.strip()]
        out = (rd / "simulation_output.txt").read_text(errors="replace")
    except (OSError, json.JSONDecodeError) as e:
        check("telemetry.jsonl and simulation_output.txt readable", False, str(e))
        return {"run_dir": str(rd), "passed": 0, "total": 1, "checks": checks}
    ticks = [r for r in recs if r["type"] == "tick"]
    by_t = {t["t"]: t for t in ticks}
    start = next((r for r in recs if r["type"] == "start"), None)
    end = next((r for r in recs if r["type"] == "end"), None)
    check("start and end records present", start is not None and end is not None)
    check("one tick record per simulated second", [t["t"] for t in ticks] == list(range(len(ticks))),
          f"{len(ticks)} ticks")

    # ---- every timestamped terminal line == the events of that tick, in order
    # (lines printed during start-up, before the controller's "[boot" lines, precede telemetry)
    boot = out.find("\n[boot   ] initial battery")
    drive = out[out.find("\n", boot + 1):] if boot >= 0 else out
    term_in_run = [(int(m[1]), m[2].rstrip(), m[3]) for m in LINE_RE.finditer(drive)]
    tel = [(e["t"], e["tag"], e["msg"]) for t in ticks for e in t["events"]]
    dropped = sum(t.get("events_dropped", 0) for t in ticks)
    first_bad = next((f"terminal {a} vs telemetry {b}" for a, b in zip(term_in_run, tel) if a != b), "")
    check("every terminal log line of the drive == telemetry event (tag, text, order)",
          term_in_run == tel and dropped == 0, first_bad or f"{len(tel)} lines compared")

    # ---- 5 s dashboard lines vs the tick records
    bad = []
    dash = list(DASH_RE.finditer(out))
    for m in dash:
        t = by_t.get(int(m[1]))
        if t is None:
            bad.append(f"t={m[1]}: no tick record")
            continue
        names = "|".join(t["warnings"]["names"]) or "NONE"
        exp = (m[2], m[3], m[4], m[5], m[6], m[7])
        got = (f"{t['speed']:.1f}", f"{t['pwm']:.1f}", f"{t['battery']['soc']:.2f}", t["state"], t["media"], names)
        if exp != got:
            bad.append(f"t={m[1]}: terminal {exp} vs telemetry {got}")
    check("telemetry == every DASHBOARD line (speed, PWM, battery, state, media, warnings)",
          not bad and len(dash) > 0, "; ".join(bad[:2]) or f"{len(dash)} dashboards compared")

    # ---- state transitions (state, arbitration source, target, speed, media)
    bad = []
    trans = list(STATE_RE.finditer(out))
    for m in trans:
        t = by_t.get(int(m[1]))
        if t is None:
            continue
        exp = (m[2], m[3], m[4], m[5], m[6])
        got = (t["state"], t["source"], f"{t['target']:.0f}", f"{t['speed']:.1f}", t["media"])
        if exp != got:
            bad.append(f"t={m[1]}: terminal {exp} vs telemetry {got}")
    check("telemetry == every STATE transition (state, source, target, speed, music)",
          not bad and len(trans) > 0, "; ".join(bad[:2]) or f"{len(trans)} transitions")

    # ---- gps.csv vs telemetry
    try:
        rows = list(csv.reader((rd / "gps.csv").open()))
        tel_rows = [[str(t["t"]), str(t["gps"]["row"]), str(t["gps"]["col"]), t["gps"]["lat"], t["gps"]["lon"]]
                    for t in ticks if t.get("gps")]
        check("gps.csv header", rows[0] == ["time", "row", "column", "latitude", "longitude"])
        check("gps.csv rows == telemetry GPS samples (time, row, column, lat, lon)", rows[1:] == tel_rows,
              f"{len(tel_rows)} rows" if rows[1:] == tel_rows else f"csv {rows[1:3]} vs {tel_rows[:2]}")
    except (OSError, IndexError) as e:
        check("gps.csv readable", False, str(e))

    # ---- dtc_report.txt vs final DTC lists
    try:
        rep = [(m[1], m[3], m[4], m[5], m[6]) for m in DTC_RE.finditer((rd / "dtc_report.txt").read_text())]

        def status(d: dict) -> str:
            if d["status"] == "cleared":
                return f"cleared by OBD Mode 04 at {d['cleared_at']}s"
            return "active" if d["active"] else f"stored (inactive since {d['inactive_since']}s)"
        dt = (end or {}).get("dtcs", {"stored": [], "cleared": []})
        tel_d = [(d["code"], str(d["first"]), str(d["last"]), str(d["count"]), status(d))
                 for d in dt["stored"] + dt["cleared"]]
        check("dtc_report.txt == telemetry DTC lists (code, first, last, count, status)",
              rep == tel_d and len(rep) > 0, f"{len(rep)} codes" if rep == tel_d else f"report {rep[:2]} vs telemetry {tel_d[:2]}")
    except OSError as e:
        check("dtc_report.txt readable", False, str(e))

    # ---- OBD decoded text vs terminal
    obd = [o["decoded"] for t in ticks for o in t["obd"]]
    term_obd = re.findall(r"^\[t=\d+\] OBD       DECODED  (.*)$", out, re.M)
    check("OBD-II responses == terminal DECODED lines", obd == term_obd and len(obd) > 0, f"{len(obd)} responses")

    # ---- route recalculations
    rep_t = [int(m) for m in re.findall(r"^\[t=(\d+)\] NAV       recalculating", out, re.M)]
    rep_e = [t["t"] for i, t in enumerate(ticks) if t["nav"]["replans"] > (ticks[i - 1]["nav"]["replans"] if i else 0)]
    check("route recalculation ticks match terminal", rep_t == rep_e and len(rep_e) > 0, f"{rep_e}")

    # ---- CAN security summary
    m = SUMMARY_RE.search(out)
    can = (end or {}).get("can", {})
    got = [can.get(k) for k in ("seen", "accepted", "rejected_unknown_id", "rejected_length",
                                 "rejected_checksum", "rejected_malformed", "flood_events", "flood_dropped")]
    check("CAN security counters == terminal summary line", m is not None and [int(x) for x in m.groups()] == got,
          f"{got}")

    passed = sum(c["pass"] for c in checks)
    return {"run_dir": str(rd), "passed": passed, "total": len(checks), "checks": checks}


if __name__ == "__main__":
    res = verify_run_dir(sys.argv[1])
    for c in res["checks"]:
        print(("PASS " if c["pass"] else "FAIL ") + c["name"] + (f"  [{c['detail']}]" if c["detail"] else ""))
    print(f"{res['passed']}/{res['total']} checks passed")
    sys.exit(0 if res["passed"] == res["total"] else 1)
