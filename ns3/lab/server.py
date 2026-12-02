"""UAV-X Lab: a small local web page to run the team's comms stack in ns-3 with disturbances.

Start it with "UAV-X Lab.bat" (or: python server.py). It listens on http://127.0.0.1:8770 only.
Each run calls the ns-3 program inside WSL (Ubuntu-22.04), writes everything to
lab\\runs\\<run id>\\, builds the live playback page with charts, and can open
the same run in NetAnim.
"""
import json, os, re, subprocess, sys, time, glob, threading, webbrowser
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")
# Where ns-3 and the Gazebo run scripts live. Override with environment variables if yours differ.
HOME_WIN = os.environ.get("UAVX_HOME", r"D:\uavx-ns3")          # Windows view of the folder
HOME_WSL = os.environ.get("UAVX_HOME_WSL", "/mnt/d/uavx-ns3")    # the same folder seen from WSL
NS3_WSL = os.environ.get("UAVX_NS3_WSL", HOME_WSL + "/ns-3.44")
STACK = os.path.join(HOME_WIN, "ns-3.44", "scratch", "uavx-stack")
BIN = NS3_WSL + "/build/scratch/uavx-stack/ns3.44-uavx-stack-optimized"
NETANIM = os.environ.get("UAVX_NETANIM_WSL", HOME_WSL + "/netanim-3.109/build/bin/netanim")
DISTRO = os.environ.get("UAVX_WSL_DISTRO", "Ubuntu-22.04")
PORT = 8770
os.makedirs(RUNS, exist_ok=True)
LOCK = threading.Lock()


def wslpath(p):
    p = os.path.abspath(p)
    return "/mnt/" + p[0].lower() + p[2:].replace("\\", "/")


def num(v, lo, hi, default):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return min(hi, max(lo, x))


SCEN = {
    "monitor": ["--plan=monitor", "--simTime=600"],
    "chain": [],
    "assign": ["--plan=assign", "--nSurveyors=7"],
}


def build_args(q):
    scen = q.get("scenario") if q.get("scenario") in SCEN else "monitor"
    args = list(SCEN[scen])
    args.append("--metric=" + ("hop" if q.get("routing") == "hop" else "etx"))
    args.append("--seed=%d" % int(num(q.get("seed"), 1, 1000, 1)))
    if q.get("kill"):
        args += ["--killUav=%d" % int(num(q.get("killUav"), 1, 14, 2)), "--killTime=%g" % num(q.get("killTime"), 0, 2700, 300)]
    if q.get("outage"):
        args += ["--outageUav=%d" % int(num(q.get("outageUav"), 1, 14, 10)),
                 "--outageStart=%g" % num(q.get("outageStart"), 0, 2700, 400),
                 "--outageDur=%g" % num(q.get("outageDur"), 1, 600, 30)]
    if q.get("jam"):
        args += ["--jamX=%g" % num(q.get("jamX"), -2000, 2000, -317), "--jamY=%g" % num(q.get("jamY"), -2000, 2000, 0),
                 "--jamR=%g" % num(q.get("jamR"), 10, 500, 70), "--jamStart=%g" % num(q.get("jamStart"), 0, 2700, 150),
                 "--jamEnd=%g" % num(q.get("jamEnd"), 0, 2700, 250), "--jamBer=%g" % num(q.get("jamBer"), 1e-6, 1e-2, 3e-4)]
    if q.get("ber"):
        args += ["--ber=%g" % num(q.get("berRate"), 1e-6, 1e-2, 1e-4), "--berStart=%g" % num(q.get("berStart"), 0, 2700, 480),
                 "--berEnd=%g" % num(q.get("berEnd"), 0, 2700, 560)]
    # fleet and mission settings (the monitor keeps its fixed 14-UAV two-lane layout)
    args.append("--rComm=%g" % num(q.get("rComm"), 30, 300, 100))
    if scen != "monitor":
        n = int(num(q.get("nUav"), 2, 30, 14))
        args.append("--nUav=%d" % n)
        if scen == "assign":
            args = [a for a in args if not a.startswith("--nSurveyors")]
            args.append("--nSurveyors=%d" % int(num(q.get("nSurveyors"), 1, n - 1, min(7, n - 1))))
        args.append("--nTargets=%d" % int(num(q.get("nTargets"), 0, 30, 9)))
        args.append("--speed=%g" % num(q.get("speed"), 2, 25, 10))
        mt = num(q.get("missionTime"), 120, 3000, 2600)
        args += ["--missionTime=%g" % mt, "--simTime=%g" % (mt + 100)]
    return scen, args


def run_one(q, routing):
    q = dict(q, routing=routing)
    scen, args = build_args(q)
    rid = time.strftime("%H%M%S") + "_" + scen + "_" + ("minhop" if routing == "hop" else "etx")
    out = os.path.join(RUNS, rid)
    os.makedirs(out, exist_ok=True)
    cmd = ["wsl", "-d", DISTRO, "--", BIN] + args + ["--viz=1", "--anim=1", "--tag=lab", "--outDir=" + wslpath(out)]
    t0 = time.time()
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=900)
    line = [l for l in (p.stdout or "").splitlines() if l.startswith("Run ")]
    viz = glob.glob(os.path.join(out, "*_viz.csv"))
    if p.returncode != 0 or not viz:
        return {"ok": False, "error": (p.stderr or p.stdout or "ns-3 failed")[-2000:], "cmd": " ".join(cmd)}
    title = {"monitor": "Disturbance monitor", "chain": "gc1 mission, relay chain", "assign": "gc1 mission, 7 surveyors + 7 relays"}[scen]
    title += " · " + ("min-hop routing" if routing == "hop" else "ETX routing (team stack)")
    subprocess.run([sys.executable, "-I", os.path.join(STACK, "make_player.py"), viz[0], os.path.join(out, "player.html"),
                    "--title", title], capture_output=True, text=True, timeout=300)
    summ = {}
    sp = os.path.join(out, "summary.csv")
    if os.path.exists(sp):
        rows = open(sp).read().splitlines()
        if len(rows) >= 2:
            summ = dict(zip(rows[0].split(","), rows[1].split(",")))
    return {"ok": True, "id": rid, "routing": routing, "player": "/runs/%s/player.html" % rid, "summary": summ,
            "line": line[0] if line else "", "seconds": round(time.time() - t0, 1), "cmd": " ".join(args)}


# ---------------------------------------------------------------- live Gazebo SITL + ns-3
GZ_RUNS = os.path.join(HOME_WIN, "gz_runs")
PANEL_URL = os.environ.get("UAVX_PANEL_URL", "http://127.0.0.1:8089")   # the run's control_panel.py
GZ_SCRIPT = HOME_WSL + "/gz_ns3_run.sh"
STOP_SCRIPT = HOME_WSL + "/stop_gz.sh"
GZ_PROC = {"p": None, "level": None, "started": None}


def _newest(pattern):
    files = glob.glob(os.path.join(GZ_RUNS, pattern))
    return max(files, key=os.path.getmtime) if files else None


def live_state():
    """Latest ns-3 bridge snapshot + the referee's events of the newest Gazebo run."""
    out = {"running": bool(GZ_PROC["p"] and GZ_PROC["p"].poll() is None), "level": GZ_PROC["level"]}
    # run_level.sh writes current_run.json when it starts the ns-3 radio for any run
    cur = {}
    try:
        cur = json.load(open(os.path.join(GZ_RUNS, "current_run.json")))
    except (OSError, ValueError):
        pass
    lj = _newest("ns3bridge_*_live.json")
    if cur.get("bridge_log") and os.path.exists(cur["bridge_log"] + "_live.json"):
        cand = cur["bridge_log"] + "_live.json"
        if not lj or os.path.getmtime(cand) >= os.path.getmtime(lj):
            lj = cand
    if lj:
        try:
            out["ns3"] = json.load(open(lj))
            out["ns3_age_s"] = round(time.time() - os.path.getmtime(lj), 1)
        except (ValueError, OSError):
            pass
    runs = [d for d in glob.glob(os.path.join(GZ_RUNS, "*")) if os.path.isdir(d)]
    if cur.get("run_dir") and os.path.isdir(cur["run_dir"]):
        runs.append(cur["run_dir"])
    if not runs:
        return out
    run = max(runs, key=os.path.getmtime)
    if "ns3_age_s" in out and out["ns3_age_s"] < 5 and not out["running"]:
        out["running"] = True   # a run started from a terminal (run_level.sh) is live too
    out["run"] = os.path.basename(run)
    pois, uavs, feed = {}, {}, []
    ev = os.path.join(run, "events.jsonl")
    if os.path.exists(ev):
        for line in open(ev, encoding="utf-8", errors="replace"):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            k, t = e.get("type"), e.get("t")
            if k == "POI_APPEARED":
                p = pois.setdefault(e["poi_id"], {})
                p.update(pos=e.get("true_pos"), appeared=e.get("mission_t", t), status="waiting", priority=e.get("priority"))
            elif k == "POI_DETECTED":
                p = pois.setdefault(e["poi_id"], {})
                p.update(status="detected", by=e.get("uav"), detect_t=e.get("detect_t", t), estimate=e.get("estimate"))
            elif k == "REPORT_ACKED":
                p = pois.setdefault(e.get("poi"), {})
                p.update(status="reported", latency_s=e.get("latency_s"), hops=e.get("hops"))
            elif k == "STATE":
                uavs[e.get("src")] = e.get("state")
            if k in ("POI_APPEARED", "POI_DETECTED", "REPORT_ACKED", "SURVEYOR_DISPATCHED", "RELAY_ON_STATION",
                     "ROUTE_CHANGED", "LINK_LOST", "LINK_RESTORED", "RADIO_IMPAIRMENT", "DISTURBANCE", "UAV_LOST",
                     "AIRBORNE", "TASK_DONE", "MISSION_CLOCK_START", "CHAIN_PLANNED") or (k == "STATE" and e.get("state") in ("TAKEOFF", "RETURN", "LANDED", "HOLD")):
                feed.append({"t": t, "type": k, "src": e.get("src"), "text": _ev_text(e)})
    out.update(pois=pois, uav_states=uavs, feed=feed[-40:])
    sj = os.path.join(run, "summary.json")
    if os.path.exists(sj):
        try:
            s = json.load(open(sj))
            out["verdict"] = {"pass": s.get("pass"), "results": s.get("results", s.get("criteria", []))}
        except (ValueError, OSError):
            pass
    return out


def _ev_text(e):
    k = e.get("type")
    if k == "POI_APPEARED":
        return f"PoI {e.get('poi_id')} appeared at {e.get('true_pos')}"
    if k == "POI_DETECTED":
        return f"{e.get('uav')} found PoI {e.get('poi_id')} (estimate {e.get('estimate')})"
    if k == "REPORT_ACKED":
        return f"report of {e.get('poi')} reached the GCS in {e.get('latency_s')} s over {e.get('hops')} hop(s)"
    if k == "STATE":
        return f"{e.get('src')} {e.get('prev', '')} -> {e.get('state')}"
    keep = {kk: v for kk, v in e.items() if kk not in ("t", "src", "type")}
    return f"{k} " + ", ".join(f"{kk}={v}" for kk, v in list(keep.items())[:4])


def gz_start(level, gui):
    if GZ_PROC["p"] and GZ_PROC["p"].poll() is None:
        return {"ok": False, "error": "a Gazebo run is already going"}
    level = level if level in ("4", "5", "gc1") else "4"
    # the live view is already open here, so run_level.sh need not open another tab
    args = ["wsl", "-d", DISTRO, "--", "env", "UAVX_NS3_VIEW=0", "bash", GZ_SCRIPT, level, "--no-pov"] + (["--gui"] if gui else [])
    if level in ("5", "gc1"):
        args.append("--realtime")
    log = open(os.path.join(GZ_RUNS, "lab_gazebo_console.log"), "w")
    GZ_PROC.update(p=subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                      creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)),
                   level=level, started=time.time())
    return {"ok": True}


def gz_netanim(run=None):
    """Replay a finished Gazebo run packet by packet in ns-3 and open it in NetAnim (ns-3's own viewer)."""
    runs = sorted(d for d in os.listdir(GZ_RUNS) if os.path.isdir(os.path.join(GZ_RUNS, d))
                  and os.path.exists(os.path.join(GZ_RUNS, d, "summary.json")))
    if run:
        runs = [r for r in runs if r == run]
    if not runs:
        return {"ok": False, "error": "no finished Gazebo run yet"}
    run = runs[-1]
    level = run.rsplit("_", 2)[0]
    stamp = "_".join(run.rsplit("_", 2)[1:])
    brs = sorted(os.path.basename(p)[:-len("_positions.csv")] for p in glob.glob(os.path.join(GZ_RUNS, "ns3bridge_%s_*_positions.csv" % level)))
    brs = [b for b in brs if b.split("_", 2)[2] <= stamp]
    if not brs:
        return {"ok": False, "error": "no ns-3 bridge log for " + run}
    out = os.path.join(HOME_WIN, "gz_replay", run)
    xml = glob.glob(os.path.join(out, "*_anim.xml"))
    if not xml:
        subprocess.run(["wsl", "-d", DISTRO, "--", "bash", HOME_WSL + "/replay_one.sh", run, brs[-1]],
                       capture_output=True, timeout=900)
        xml = glob.glob(os.path.join(out, "*_anim.xml"))
    if not xml:
        return {"ok": False, "error": "ns-3 replay failed"}
    subprocess.Popen(["wsl", "-d", DISTRO, "--", NETANIM, wslpath(xml[0])],
                     creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    return {"ok": True, "run": run, "player": "/gzreplay/%s/player.html" % run}


def gz_stop():
    subprocess.run(["wsl", "-d", DISTRO, "--", "bash", STOP_SCRIPT], capture_output=True, timeout=120)
    return {"ok": True}


class H(SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        if self.path.startswith("/live/state"):
            return self._json(live_state())
        if self.path.startswith("/gzrun/") or self.path.startswith("/gzreplay/"):
            # files of a Gazebo run (PoI images) or of its ns-3 replay (player.html)
            base = GZ_RUNS if self.path.startswith("/gzrun/") else os.path.join(HOME_WIN, "gz_replay")
            rel = self.path.split("/", 2)[2].split("?")[0]
            full = os.path.abspath(os.path.join(base, *rel.split("/")))
            if not full.startswith(os.path.abspath(base)) or not os.path.isfile(full):
                return self._json({"ok": False}, 404)
            data = open(full, "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "image/png" if full.endswith(".png") else "text/html")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        return super().do_GET()

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            q = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"ok": False, "error": "bad request"}, 400)
        if self.path == "/run":
            with LOCK:
                res = [run_one(q, q.get("routing", "etx"))]
                if q.get("compare"):
                    res.append(run_one(q, "hop" if q.get("routing") != "hop" else "etx"))
            return self._json({"ok": all(r["ok"] for r in res), "runs": res})
        if self.path == "/netanim":
            rid = re.sub(r"[^0-9A-Za-z_]", "", str(q.get("id", "")))
            xml = glob.glob(os.path.join(RUNS, rid, "*_anim.xml"))
            if not xml:
                return self._json({"ok": False, "error": "no NetAnim file for this run"})
            subprocess.Popen(["wsl", "-d", DISTRO, "--", NETANIM, wslpath(xml[0])],
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            return self._json({"ok": True})
        if self.path == "/gazebo/start":
            return self._json(gz_start(str(q.get("level", "4")), bool(q.get("gui"))))
        if self.path == "/inject":
            # forward to the run's own control panel (control_panel.py, port 8089): it is the one
            # door into a run, so Gazebo, the referee and the ns-3 radio all see the disturbance
            import urllib.request, urllib.error
            req = urllib.request.Request(PANEL_URL + "/api/inject", data=json.dumps(q).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
            try:
                with urllib.request.urlopen(req, timeout=5) as r:
                    return self._json(json.loads(r.read() or b"{}"))
            except urllib.error.HTTPError as e:
                try:
                    return self._json(dict(json.loads(e.read() or b"{}"), ok=False))
                except ValueError:
                    return self._json({"ok": False, "error": "control panel said %s" % e.code})
            except OSError:
                return self._json({"ok": False, "error": "no run is going (the control panel on port 8089 is not up)"})
        if self.path == "/gazebo/netanim":
            return self._json(gz_netanim(q.get("run")))
        if self.path == "/gazebo/stop":
            return self._json(gz_stop())
        return self._json({"ok": False, "error": "unknown"}, 404)


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H)
    url = "http://127.0.0.1:%d/" % PORT
    print("UAV-X Lab running at", url, "(close this window to stop it)")
    if "--no-browser" not in sys.argv:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    srv.serve_forever()
