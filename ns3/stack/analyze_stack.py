#!/usr/bin/env python3
"""Tables + figures for uavx-stack runs.  Usage: python3 analyze_stack.py uavx-stack-results"""
import glob
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

OUT = sys.argv[1] if len(sys.argv) > 1 else "uavx-stack-results"
S = pd.read_csv(os.path.join(OUT, "summary.csv"))
S["case"] = S.tag + S.ber.map(lambda b: "" if b == 0 else f" (BER {b:g})")

R = []
for f in glob.glob(os.path.join(OUT, "*_reports.csv")):
    d = pd.read_csv(f)
    d["run"] = os.path.basename(f)[: -len("_reports.csv")]
    R.append(d)
R = pd.concat(R).merge(S[["run", "case"]], on="run")
R = R[R.detect_s.notna()]

LABEL = {
    "clean": "Clean run",
    "clean_nooracle": "Clean, routers without radio_net's link view",
    "outage": "15 s radio outage of a mid-chain relay during T10's report",
    "kill_T1": "Relay killed 1 s before a PoI is found (repo relay assignment)",
    "kill_T1_fixed": "Same, assignment ordered as relay_plan.py's docstring says",
    "kill_T10": "Relay killed 1 s before T10 is found (needs all 13 relays)",
    "ber (BER 1e-05)": "Bit errors 1e-5",
    "ber (BER 0.0001)": "Bit errors 1e-4",
    "ber (BER 0.0003)": "Bit errors 3e-4",
    "ber_smallbeacon (BER 0.0001)": "Bit errors 1e-4, 100 B beacons",
    "ber_smallbeacon (BER 0.0003)": "Bit errors 3e-4, 100 B beacons",
}
rows = []
for case, g in S.groupby("case"):
    r = R[R.case == case]
    lat = r.report_latency_s.dropna()
    rows.append({
        "Case": LABEL.get(case, case),
        "Runs": len(g),
        "PoI reports ≤10 s": f"{int((r.report_latency_s <= 10).sum())}/{len(r)}",
        "Median latency": f"{1000 * lat.median():.0f} ms" if lat.median() < 1 else f"{lat.median():.1f} s",
        "Worst latency": f"{lat.max():.2f} s",
        "Unicast STATUS PDR": f"{100 * g.ustatus_pdr.mean():.1f}%",
        "UAV route-up time": f"{100 * g.uav_route_up_frac.mean():.1f}%",
        "Route changes / run": int(g.route_changes.mean()),
        "Recovery after kill": "" if g.recovery_s.isna().all() else f"{g.recovery_s.median():.0f} s",
        "_order": list(LABEL).index(case) if case in LABEL else 99,
    })
T = pd.DataFrame(rows).sort_values("_order").drop(columns="_order")
hop = S[S.tag == "clean"][["lat_1hop_ms", "lat_7hop_ms", "lat_13hop_ms", "lat_14hop_ms"]].median()
with open(os.path.join(OUT, "results.md"), "w") as f:
    f.write("## Team stack in ns-3 (gc1, 14 UAVs, 10 seeds each)\n\n")
    f.write(T.to_markdown(index=False))
    f.write("\n\nMedian one-way latency of a first-attempt unicast frame in the clean runs: "
            + ", ".join(f"{c.split('_')[1]} {v:.1f} ms" for c, v in hop.items()) + "\n")
print(open(os.path.join(OUT, "results.md")).read())

# Figure: report latency per case (log scale), 10 s line
fig, ax = plt.subplots(figsize=(9, 4.8))
cases = [c for c in LABEL if c in set(R.case)]
for i, c in enumerate(cases):
    v = R[R.case == c].report_latency_s.dropna().clip(lower=1e-3)
    ax.scatter(v, [i] * len(v), alpha=0.5, s=18, color="#c92a2a" if False else "#2a6fdb")
    ax.scatter(v[v > 10], [i] * int((v > 10).sum()), alpha=0.7, s=18, color="#c92a2a")
ax.axvline(10, color="#c92a2a", ls="--", lw=1)
ax.text(10.5, -0.6, "10 s rule", color="#c92a2a", fontsize=8)
ax.set_xscale("log")
ax.set_yticks(range(len(cases)))
ax.set_yticklabels([LABEL[c] for c in cases], fontsize=8)
ax.invert_yaxis()
ax.set_xlabel("PoI report latency, detection → GCS [s] (each dot = one PoI)")
ax.set_title("UAV-X team stack in ns-3: POI_REPORT delivery", fontsize=11)
ax.grid(alpha=0.3, axis="x")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_stack_report_latency.png"), dpi=150)

# Figure: plan map of the clean seed-1 run
pos = pd.read_csv(os.path.join(OUT, "clean_gc1_n14_s1_positions.csv"))
rep = pd.read_csv(os.path.join(OUT, "clean_gc1_n14_s1_reports.csv"))
fig, ax = plt.subplots(figsize=(6.5, 6))
ax.add_patch(plt.Rectangle((-500, -500), 1000, 1000, fill=False, ec="k"))
for n, d in pos[pos.node > 0].groupby("node"):
    ax.plot(d.x, d.y, lw=0.6, alpha=0.6, color="#e07b00" if n == 14 else "#2a6fdb")
ax.plot(-609, -26, "ks", ms=8, label="GCS mast")
for _, r in rep.iterrows():
    ax.plot(r.x, r.y, "*", ms=12, color="#2f9e44")
    ax.annotate(f"{r['name']} ({int(r.relays_needed)} relays)", (r.x, r.y), xytext=(4, 4), textcoords="offset points", fontsize=7)
ax.plot([], [], color="#2a6fdb", label="Relays (13)")
ax.plot([], [], color="#e07b00", label="Surveyor")
ax.set_aspect("equal")
ax.legend(fontsize=8, loc="upper left")
ax.set_title("Built-in gc1 plan, seed 1", fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig_stack_plan_seed1.png"), dpi=150)
print("figures written")
