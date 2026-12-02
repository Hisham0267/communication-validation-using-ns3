#!/usr/bin/env python3
"""Replay a Gazebo SITL run that used the ns-3 radio, packet by packet, in uavx-stack.

Inputs:
  <bridge_log>_positions.csv  written by the uavx-bridge during the run (t,node,x,y,z with node
                              names gcs, uav1, ...), i.e. the exact Gazebo positions ns-3 saw
  <run_dir>/events.jsonl      the referee's events (POI_DETECTED, DISTURBANCE uav_failure)

Writes <out>_positions.csv and <out>_events.csv for
  uavx-stack --positions=<out>_positions.csv --events=<out>_events.csv --nUav=N
and prints the exact command (with N and the GCS position).

Usage: python3 convert_gazebo_ns3.py <bridge_log_prefix> <run_dir> <out_prefix>
"""
import csv, json, os, re, sys


def node_of(name):
    if name == "gcs":
        return 0
    m = re.fullmatch(r"uav(\d+)", str(name))
    return int(m.group(1)) if m else -1


def main(bridge, run_dir, out):
    rows, nmax, gcs = [], 0, None
    with open(bridge + "_positions.csv", newline="") as fh:
        for r in csv.DictReader(fh):
            n = node_of(r["node"])
            if n < 0:
                continue
            try:   # a run stopped mid-write can leave a cut-off last line
                float(r["t"]); float(r["x"]); float(r["y"]); float(r["z"])
            except (TypeError, ValueError):
                continue
            nmax = max(nmax, n)
            if n == 0 and gcs is None:
                gcs = (float(r["x"]), float(r["y"]))
            rows.append((float(r["t"]), n, r["x"], r["y"], r["z"]))
    rows.sort()
    with open(out + "_positions.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "node", "x", "y", "z"])
        for r in rows:
            w.writerow(r)
    poi_ids, events, poi_pos = {}, [], {}
    ev = os.path.join(run_dir, "events.jsonl")
    if os.path.isfile(ev):
        for line in open(ev):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get("type") == "POI_APPEARED" and e.get("true_pos"):
                name = str(e.get("poi_id"))
                poi_ids.setdefault(name, len(poi_ids))
                poi_pos[name] = (float(e["true_pos"][0]), float(e["true_pos"][1]), float(e.get("mission_t", e.get("t", 0))))
            elif e.get("type") == "POI_DETECTED":
                name = str(e.get("poi_id"))
                poi_ids.setdefault(name, len(poi_ids))
                events.append((float(e.get("detect_t", e.get("t", 0))), "detect", node_of(e.get("uav", e.get("src"))), poi_ids[name]))
            elif e.get("type") in ("DISTURBANCE", "RADIO_IMPAIRMENT") and e.get("kind") == "uav_failure":
                events.append((float(e.get("t", 0)), "kill", node_of(e.get("target")), -1))
    with open(out + "_events.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "type", "node", "poi"])
        for e in sorted(events):
            w.writerow([f"{e[0]:.3f}", e[1], e[2], e[3]])
    with open(out + "_pois.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["poi", "name", "x", "y", "appear"])
        for name, i in sorted(poi_ids.items(), key=lambda kv: kv[1]):
            x, y, a = poi_pos.get(name, (float("nan"), float("nan"), 0.0))
            if x == x:
                w.writerow([i, name, x, y, a])
    gx, gy = gcs or (-615.0, 0.0)
    dist_args, dist_notes = disturbance_args(bridge + "_disturbances.jsonl")
    print(f"{len(rows)} positions for {nmax} UAVs + GCS at ({gx:.1f}, {gy:.1f}), {len(events)} events, PoIs {list(poi_ids)}"
          + (f", disturbances: {'; '.join(dist_notes)}" if dist_notes else ", no disturbances"))
    print(f"uavx-stack --positions={out}_positions.csv --events={out}_events.csv --pois={out}_pois.csv --nUav={nmax} --gcsX={gx} --gcsY={gy}"
          + "".join(" " + a for a in dist_args))


def disturbance_args(path, frame_bits=4480):
    """Map the disturbances the bridge saw (from the Gazebo control panel) onto uavx-stack options.

    uavx-stack has one window of each kind, so the first outage, jamming zone and BER / packet-loss
    period are replayed (UAV failures come from events.jsonl as kills)."""
    if not os.path.isfile(path):
        return [], []
    snaps = []
    for line in open(path):
        try:
            snaps.append(json.loads(line))
        except ValueError:
            pass
    if not snaps:
        return [], []

    def window(pred):
        start = end = None
        for s in snaps:
            on = pred(s["state"])
            if on and start is None:
                start = s["t"]
            elif not on and start is not None:
                end = s["t"]
                break
        if start is not None and end is None:
            end = start + 3600
        return start, end

    args, notes = [], []
    first_out = next((s["state"]["outage"] for s in snaps if s["state"].get("outage")), None)
    if first_out:
        target = [n for n in first_out if n not in snaps[-1]["state"].get("failed", [])] or first_out
        uav = target[0]
        st, en = window(lambda s: uav in s.get("outage", []))
        if node_of(uav) > 0:
            args += [f"--outageUav={node_of(uav)}", f"--outageStart={st:.1f}", f"--outageDur={en - st:.1f}"]
            notes.append(f"comm outage {uav} {st:.0f}-{en:.0f} s")
    jam = next((s["state"]["jamming"][0] for s in snaps if s["state"].get("jamming")), None)
    if jam:
        st, en = window(lambda s: bool(s.get("jamming")))
        c = jam["center_m"]
        args += [f"--jamX={c[0]:.1f}", f"--jamY={c[1]:.1f}", f"--jamR={jam['radius_m']:.1f}",
                 f"--jamStart={st:.1f}", f"--jamEnd={en:.1f}", "--jamBer=3e-4"]
        notes.append(f"jamming r={jam['radius_m']:.0f} m at ({c[0]:.0f}, {c[1]:.0f}) {st:.0f}-{en:.0f} s")

    def ber_now(s):
        b = max([float(v) for v in s.get("ber", {}).values()] or [0.0])
        loss = max([float(v) for v in s.get("packet_loss", {}).values()] or [0.0])
        if loss > 0:   # packet loss L as the bit error rate that destroys the same share of frames
            b = max(b, 1 - (1 - min(loss, 0.999)) ** (1.0 / frame_bits))
        return b
    bs = [(s["t"], ber_now(s["state"])) for s in snaps]
    peak = max((b for _, b in bs), default=0.0)
    if peak > 0:
        st, en = window(lambda s: ber_now(s) > 0)
        args += [f"--ber={peak:.3g}", f"--berStart={st:.1f}", f"--berEnd={en:.1f}"]
        notes.append(f"bit errors / packet loss (BER {peak:.2g}) {st:.0f}-{en:.0f} s")
    return args, notes


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
