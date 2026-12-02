"""Test helper: replay a recorded ns-3 bridge log as if it were live (writes <prefix>_live.json at 2 Hz).

Usage: python replay_live.py <bridge_log_prefix> [speed]
"""
import csv, json, os, sys, time
from collections import defaultdict

prefix = sys.argv[1]
speed = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
pos = defaultdict(list)
for r in csv.DictReader(open(prefix + "_positions.csv")):
    pos[float(r["t"])].append((r["node"], float(r["x"]), float(r["y"]), float(r["z"])))
links = defaultdict(list)
for r in csv.DictReader(open(prefix + "_links.csv")):
    links[float(r["t"])].append(r)
out = prefix.replace("ns3bridge_", "ns3bridge_replaytest_") + "_live.json"
nodes, cur, q = {}, {}, 0
times = sorted(set(pos) | set(links))
last = -1
for t in times:
    for n, x, y, z in pos.get(t, []):
        nodes[n] = [x, y, z]
    for r in links.get(t, []):
        cur[(r["a"], r["b"])] = [r["a"], r["b"], float(r["pdr"]), float(r["snr_db"]), float(r["dist_m"])]
        q += 1
    if t - last >= 0.5:
        last = t
        tmp = out + ".tmp"
        json.dump({"t": t, "queries": q, "model": "ns-3 LogDistance+Range, NIST OfdmRate6Mbps (replay test)", "r_comm": 100,
                   "nodes": nodes, "links": list(cur.values())}, open(tmp, "w"))
        os.replace(tmp, out)
        time.sleep(0.5 / speed)
print("done", out)
