"""Side-by-side check of UAV-X runs: the same mission with the team's internal radio and with ns-3.

    python3 validation/compare_runs.py BASELINE_DIR NS3_DIR [MORE_DIRS...] [--md out.md]

Each directory is a run directory with the referee's summary.json (Gazebo SITL run from
run_level.sh, or a model-in-the-loop run from tools/model_loop/run.py). The first directory is
the baseline. The ns-3 integration is judged OK when, for every other run:

  * the mission ran to its normal end (all UAVs finished),
  * every referee check that passed in the baseline also passes there,
  * every PoI report that reached the GCS did so within the 10 s rule.

Checks that already fail in the baseline are the swarm's own open issues, not the radio's; they
are listed but do not count against ns-3.
Python 3 standard library only.
"""
from __future__ import annotations

import json
import os
import sys


def load(run: str) -> dict:
    with open(os.path.join(run, "summary.json"), encoding="utf-8") as fh:
        s = json.load(fh)
    label = os.path.basename(os.path.normpath(run))
    hj = os.path.join(run, "harness.json")
    if os.path.isfile(hj):
        with open(hj, encoding="utf-8") as fh:
            label = json.load(fh).get("label") or label
    return {"dir": run, "label": label, "s": s}


def comm(s: dict) -> dict:
    m = s.get("metrics", {})
    c = m.get("communication", {}) or {}
    lat = c.get("poi_report_latency_s", {}) or {}
    net = m.get("network", {}) or {}
    return {
        "end reason": s.get("end_reason"),
        "mission completion rate": m.get("mission_completion_rate"),
        "PoI reports at GCS": lat.get("count"),
        "reports within 10 s": lat.get("within_10s"),
        "report latency mean / max (s)": f"{lat.get('mean')} / {lat.get('max')}",
        "unicast PDR (all / clean)": f"{_r(c.get('unicast_pdr'))} / {_r(c.get('clean_unicast_pdr'))}",
        "STATUS PDR UAV->GCS": c.get("status_pdr_uav_to_gcs"),
        "link latency mean / p95 (ms)": f"{c.get('link_latency_ms_mean')} / {c.get('link_latency_ms_p95')}",
        "connectivity availability": c.get("connectivity_availability"),
        "route down s (unexpected)": f"{net.get('route_down_s')} ({net.get('unexpected_route_down_s')})",
        "link lost events": c.get("link_lost_events"),
        "sim time / wall time (s)": f"{m.get('sim_time_s')} / {m.get('wall_time_s')}",
    }


def _r(v):
    return None if v is None else round(float(v), 4)


def main(argv: list[str]) -> int:
    md_out = None
    if "--md" in argv:
        i = argv.index("--md")
        md_out = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    if len(argv) < 2:
        print(__doc__)
        return 2
    runs = [load(d) for d in argv]
    base = runs[0]
    lines = ["| | " + " | ".join(r["label"] for r in runs) + " |",
             "|---|" + "---|" * len(runs)]
    checks = [c["check"] for c in base["s"]["criteria"]]
    for r in runs[1:]:
        checks += [c["check"] for c in r["s"]["criteria"] if c["check"] not in checks]
    by = [{c["check"]: c for c in r["s"]["criteria"]} for r in runs]
    for ch in checks:
        cells = []
        for b in by:
            c = b.get(ch)
            cells.append("-" if c is None else f"{'PASS' if c['pass'] else 'FAIL'}: {c['value']}")
        lines.append(f"| {ch} | " + " | ".join(str(x).replace('|', '/') for x in cells) + " |")
    lines += ["", "| communication | " + " | ".join(r["label"] for r in runs) + " |",
              "|---|" + "---|" * len(runs)]
    cm = [comm(r["s"]) for r in runs]
    for k in cm[0]:
        lines.append(f"| {k} | " + " | ".join(str(c[k]) for c in cm) + " |")

    verdict_ok = True
    notes = []
    base_pass = {c["check"] for c in base["s"]["criteria"] if c["pass"]}
    for r, b in zip(runs[1:], by[1:]):
        s = r["s"]
        problems = []
        if s.get("end_reason") != base["s"].get("end_reason"):
            problems.append(f"ended with '{s.get('end_reason')}' (baseline '{base['s'].get('end_reason')}')")
        for ch in sorted(base_pass):
            c = b.get(ch)
            if c is not None and not c["pass"]:
                problems.append(f"'{ch}' passed in the baseline but fails: {c['value']}")
        lat = (s.get("metrics", {}).get("communication", {}) or {}).get("poi_report_latency_s", {}) or {}
        if lat.get("count") and lat.get("within_10s") != lat.get("count"):
            problems.append(f"only {lat.get('within_10s')}/{lat.get('count')} reports within 10 s")
        if problems:
            verdict_ok = False
            notes.append(f"**{r['label']}: DIFFERS from {base['label']}**")
            notes += [f"  - {p}" for p in problems]
        else:
            notes.append(f"**{r['label']}: OK** - every check that passes in {base['label']} passes, "
                         f"reports {lat.get('within_10s')}/{lat.get('count')} within 10 s (max {lat.get('max')} s).")
    base_fail = [c["check"] for c in base["s"]["criteria"] if not c["pass"]]
    if base_fail:
        notes.append("")
        notes.append(f"Already failing in {base['label']} (swarm issues, not counted against ns-3): "
                     + "; ".join(base_fail))
    text = "\n".join(notes + ["", *lines]) + "\n"
    print(text)
    if md_out:
        with open(md_out, "w", encoding="utf-8") as fh:
            fh.write(text)
    return 0 if verdict_ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
