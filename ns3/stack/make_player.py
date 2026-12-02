#!/usr/bin/env python3
"""Turn a uavx-stack --viz=1 run into a self-contained HTML playback page.

Usage: python3 make_player.py <outDir>/<run>_viz.csv [out.html] [--title "..."]
The matching <run>_reports.csv next to it is read for latencies and hop counts.
"""
import csv, json, math, os, sys

args = [a for a in sys.argv[1:]]
title = "UAV-X swarm comms: ns-3 simulation"
if "--title" in args:
    i = args.index("--title"); title = args[i + 1]; del args[i:i + 2]
viz = args[0]
out = args[1] if len(args) > 1 else viz.replace("_viz.csv", "_player.html")
run = os.path.basename(viz).replace("_viz.csv", "")
here = os.path.dirname(os.path.abspath(__file__))

meta, targets, frames, rx, detects, kills, outages = {}, [], {}, [], [], [], []
surveyors, assigns = [], []
meta2, dist, ctr = {}, [], []
SHOW = {"POI_REPORT", "ACK", "POI_CONFIRMED", "TASKS", "TASK_DONE", "STATUS"}
with open(viz) as f:
    for row in csv.reader(f):
        if not row or row[0].startswith("#"):
            continue
        k = row[0]
        if k == "meta":
            it = iter(row[1:]); meta = {a: b for a, b in zip(it, it)}
        elif k == "meta2":
            it = iter(row[1:]); meta2 = {a: b for a, b in zip(it, it)}
        elif k == "dist":
            dist.append(row[1:])
        elif k == "ctr":
            ctr.append([float(row[1])] + [int(x) for x in row[2:]])
        elif k == "surveyors":
            surveyors = [int(x) for x in row[1:] if x]
        elif k == "assign":
            assigns.append([float(row[1]), int(row[2]), int(row[3]), int(row[4]), float(row[5]), float(row[6])])
        elif k == "target":
            targets.append(dict(i=int(row[1]), name=row[2], x=float(row[3]), y=float(row[4]),
                                appear=float(row[5]), skipped=row[6] == "1", relays=int(row[7])))
        elif k == "nh":
            t = int(round(float(row[1])))
            n = int(row[2])
            cost = row[4]
            frames.setdefault(t, {})[n] = [int(row[3]), int(row[6]), round(float(row[7]), 1),
                                           round(float(row[8]), 1), int(row[5]),
                                           None if cost == "inf" else float(cost), round(float(row[9]), 1),
                                           int(row[10]) if len(row) > 10 else 0,
                                           float(row[11]) if len(row) > 11 and row[11] else None]
        elif k == "rx" and row[2] in SHOW:
            rx.append([float(row[1]), row[2], int(row[3]), int(row[4]), int(row[5]), int(row[6]),
                       int(row[7]), int(row[8])])
        elif k == "detect":
            detects.append([float(row[1]), int(row[2]), int(row[3])])
        elif k == "kill":
            kills.append([float(row[1]), int(row[2])])
        elif k == "outage":
            outages.append([float(row[1]), int(row[2]), int(row[3])])

reports = {}
rp = viz.replace("_viz.csv", "_reports.csv")
if os.path.exists(rp):
    with open(rp) as f:
        for r in csv.DictReader(f):
            def num(v):
                try:
                    x = float(v); return None if math.isnan(x) else x
                except ValueError:
                    return None
            reports[int(r["poi"])] = dict(lat=num(r["report_latency_s"]), hops=num(r["report_hops"]),
                                          ack=num(r["ack_rtt_s"]), status=r["status"],
                                          attempts=num(r["attempts"]))

nn = int(meta.get("nuav", 14)) + 1
T = sorted(frames)
# positions/routes as arrays indexed [second][node]
P = []
for t in range(0, T[-1] + 1):
    fr = frames.get(t) or frames[max(x for x in T if x <= t)]
    P.append([fr.get(n, [-1, 0, 0, 0, 0, None, 0]) for n in range(nn)])

data = dict(run=run, title=title, meta=meta, targets=targets, P=P, rx=rx, detects=detects, kills=kills,
            outages=outages, reports=reports, nn=nn, surveyors=surveyors, assigns=assigns, meta2=meta2, dist=dist, ctr=ctr)
tpl = open(os.path.join(here, "player_template.html"), encoding="utf-8").read()
html = tpl.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":")))
open(out, "w", encoding="utf-8").write(html)
print(f"wrote {out} ({os.path.getsize(out)/1e6:.1f} MB): {len(P)} s, {len(rx)} hop receptions, "
      f"{len(detects)} detections, {len(kills)} kills")
