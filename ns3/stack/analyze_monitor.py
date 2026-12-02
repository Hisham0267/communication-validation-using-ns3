#!/usr/bin/env python3
"""Tables for the disturbance monitor and the ETX vs min-hop comparison.

Usage: python3 analyze_monitor.py /mnt/d/uavx-ns3/monitor-results > results.md
"""
import glob, math, os, statistics as stt, sys
import pandas as pd

root = sys.argv[1]
PHASES = [("Baseline (no disturbance)", 30, 150), ("Interference zone on lane A", 150, 250),
          ("After interference", 250, 300), ("Relay U2 dies (lane A cut)", 300, 400),
          ("Lane B relay U10 radio outage (30 s)", 400, 430), ("Recovered", 430, 480),
          ("Bit errors 1e-4 everywhere", 480, 560), ("Clean again", 560, 600)]


def reports(d, tag_filter):
    out = []
    for f in glob.glob(os.path.join(d, "*_reports.csv")):
        name = os.path.basename(f)
        if not tag_filter(name):
            continue
        df = pd.read_csv(f)
        df["run"] = name
        out.append(df)
    return pd.concat(out) if out else pd.DataFrame()


def fmt_lat(v):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return "-"
    return f"{v*1000:.0f} ms" if v < 1 else f"{v:.1f} s"


def phase_table(df):
    rows = []
    for name, a, b in PHASES:
        p = df[(df.detect_s >= a) & (df.detect_s < b)]
        n = len(p)
        lat = p.report_latency_s.dropna()
        ok = int((lat <= 10).sum())
        rows.append((name, f"{a}-{b} s", n, f"{ok}/{n} ({100*ok/max(n,1):.0f}%)",
                     fmt_lat(lat.median() if len(lat) else None), fmt_lat(lat.max() if len(lat) else None),
                     f"{p.attempts.mean():.1f}" if n else "-"))
    return rows


def md(headers, rows):
    s = "| " + " | ".join(headers) + " |\n|" + "|".join(["---"] * len(headers)) + "|\n"
    for r in rows:
        s += "| " + " | ".join(str(x) for x in r) + " |\n"
    return s


out = ["# UAV-X comms under disturbance (ns-3, 10 seeds)\n"]
tl = os.path.join(root, "timeline")
summ = pd.read_csv(os.path.join(tl, "summary.csv"))
for metric, label in (("etx", "Your stack: ETX router"), ("hop", "Same stack, min-hop routing (what AODV/OLSR/DSDV use)")):
    df = reports(tl, lambda n: ("_hop" in n) == (metric == "hop"))
    out.append(f"\n## Disturbance timeline: {label}\n")
    out.append(md(["Phase", "Time", "Reports", "At GCS within 10 s", "Median latency", "Worst latency", "Send attempts"],
                  phase_table(df)))
    s = summ[summ.run.str.contains("_hop") == (metric == "hop")]
    out.append(f"\nUnicast STATUS delivery {100*s.ustatus_pdr.mean():.1f}%, route changes per run {s.route_changes.mean():.0f}, "
               f"route recovery after U2 dies: median {s.recovery_s.median():.1f} s (worst {s.recovery_s.max():.1f} s).\n")

# interference sweep
jam = pd.read_csv(os.path.join(root, "jam", "summary.csv"))
jam["metric"] = jam.run.str.contains("_hop").map({True: "min-hop", False: "ETX"})
jam["jamber"] = jam.run.str.extract(r"_jam([0-9e.\-]+)")[0].astype(float)
rows = []
for (jb, m), g in jam.groupby(["jamber", "metric"]):
    rows.append((f"{jb:g}", m, f"{int(g.within_10s.sum())}/{int(g.detected.sum())} ({100*g.within_10s.sum()/g.detected.sum():.0f}%)",
                 fmt_lat(g.report_lat_median_s.median()), fmt_lat(g.report_lat_p95_s.median()),
                 f"{100*g.ustatus_pdr.mean():.1f}%", f"{g.retx.mean():.0f}", f"{g.route_changes.mean():.0f}"))
out.append("\n## Interference zone on the shortest lane (60-540 s), ETX vs min-hop\n")
out.append(md(["Zone bit error rate", "Routing", "Reports within 10 s", "Median latency", "p95 latency",
               "Unicast STATUS delivery", "Retransmissions/run", "Route changes/run"], rows))

# gc1 mission
g1 = pd.read_csv(os.path.join(root, "gc1", "summary.csv"))
g1["metric"] = g1.run.str.contains("_hop").map({True: "min-hop", False: "ETX"})
rows = []
for (tag, m), g in g1.groupby(["tag", "metric"]):
    rows.append((tag, m, f"{int(g.within_10s.sum())}/{int(g.detected.sum())}", fmt_lat(g.report_lat_median_s.median()),
                 fmt_lat(g.report_lat_max_s.max()), f"{100*g.ustatus_pdr.mean():.1f}%", f"{g.route_changes.mean():.0f}"))
out.append("\n## gc1 mission (14 UAVs, relay chain), ETX vs min-hop\n")
out.append(md(["Case", "Routing", "Reports within 10 s", "Median latency", "Worst latency", "Unicast STATUS delivery",
               "Route changes/run"], rows))
print("".join(out))
