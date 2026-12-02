#!/usr/bin/env python3
"""Turn a Gazebo run of UAVX_PROJECT_S2 into ns-3 trace-replay input for uavx-stack.

The referee (mission_monitor) writes, per run directory:
    timeseries.csv  2 Hz per UAV: t, uav, east_m, north_m, up_m, ...
    events.jsonl    every event: POI_DETECTED (uav, poi_id, detect_t), DISTURBANCE (kind, target), ...

Usage:
    python3 convert_run.py <run_dir> <out_prefix>
    ./ns3 run "uavx-stack --positions=<out_prefix>_positions.csv --events=<out_prefix>_events.csv"

Writes <out_prefix>_positions.csv (t,node,x,y,z), <out_prefix>_events.csv (t,type,node,poi)
and <out_prefix>_poi_ids.csv (the integer id used for each PoI name).
"""
import csv
import json
import os
import re
import sys


def node_of(uav: str) -> int:
    m = re.fullmatch(r"uav(\d+)", str(uav))
    return int(m.group(1)) if m else -1


def main(run_dir: str, prefix: str) -> None:
    with open(os.path.join(run_dir, "timeseries.csv"), newline="") as fh, \
            open(prefix + "_positions.csv", "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["t", "node", "x", "y", "z"])
        rows = 0
        for r in csv.DictReader(fh):
            n = node_of(r["uav"])
            if n > 0:
                w.writerow([r["t"], n, r["east_m"], r["north_m"], r["up_m"]])
                rows += 1
    poi_ids: dict[str, int] = {}
    events = []
    t0 = 0.0
    ev_path = os.path.join(run_dir, "events.jsonl")
    if os.path.isfile(ev_path):
        with open(ev_path) as fh:
            for line in fh:
                try:
                    e = json.loads(line)
                except ValueError:
                    continue
                kind = e.get("type")
                if kind == "POI_DETECTED":
                    name = str(e.get("poi_id"))
                    if name not in poi_ids:
                        poi_ids[name] = len(poi_ids)
                    t = float(e.get("detect_t", e.get("t", 0.0)))
                    events.append((t, "detect", node_of(e.get("uav", e.get("src"))), poi_ids[name]))
                elif kind == "DISTURBANCE" and e.get("kind") == "uav_failure":
                    events.append((float(e.get("t", 0.0)), "kill", node_of(e.get("target")), -1))
    with open(prefix + "_events.csv", "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["t", "type", "node", "poi"])
        for ev in sorted(events):
            w.writerow([f"{ev[0]:.3f}", ev[1], ev[2], ev[3]])
    with open(prefix + "_poi_ids.csv", "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["poi", "name"])
        for name, i in poi_ids.items():
            w.writerow([i, name])
    print(f"{rows} position rows, {len(events)} events, {len(poi_ids)} PoIs -> {prefix}_*.csv")
    print("Note: timestamps in timeseries.csv and events.jsonl must share one clock (both are sim time).")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
