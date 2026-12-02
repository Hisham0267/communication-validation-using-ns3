# ns-3 radio for UAV-X

This folder connects the UAV-X swarm to **ns-3**, in two ways:

1. **Gazebo SITL with ns-3 as the radio** (live). While ArduPilot flies the drones in Gazebo, `radio_net` asks the ns-3 program `uavx-bridge` whether each frame between two nodes gets through. ns-3 answers from the real Gazebo positions with an 802.11a link model (log-distance path loss, NIST error-rate model, hard `R_COMM` range). Select it with `radio_backend: ns3` (or `UAVX_RADIO_BACKEND=ns3`); see `ros2/src/uavx_swarm/uavx_swarm/radio_backend.py`.
2. **Full packet-level ns-3 simulation** (`uavx-stack`). The team's comms code (ETX routing, ARQ, relay chain, GCS logic) ported to C++ over a real 802.11a MAC. It runs its own missions with any number of UAVs, or replays a Gazebo run packet by packet. See [stack/README.md](stack/README.md).

The **UAV-X Lab** web page drives both: it starts Gazebo runs and shows them live, and runs `uavx-stack` with your settings.

## What's here

| Folder | Contents |
|---|---|
| `bridge/` | `uavx-bridge.cc`: ns-3 channel server for Gazebo SITL (TCP 127.0.0.1:5577). Also writes `<log>_live.json` twice per sim second for the live view, and position/link logs for replay. |
| `stack/` | `uavx-stack.cc` (packet-level simulation), `convert_gazebo_ns3.py` (Gazebo run → ns-3 replay inputs, including PoI positions), `make_player.py` + `player_template.html` (playback page with charts), analysis scripts. |
| `lab/` | UAV-X Lab: `server.py` (local web server, port 8770), `index.html` (ns-3 runs), `live.html` (live Gazebo + ns-3 view). |
| `scripts/` | `install.sh` (copy into ns-3 and build), `gz_ns3_run.sh` (this PC's paths, then `run_level.sh`), `replay_one.sh` (replay a Gazebo run in ns-3 + NetAnim), `stop_gz.sh`. |

## Setup (Windows + WSL Ubuntu 22.04, ROS 2 Humble)

1. Build the ROS 2 workspace as usual (see the main README).
2. Get ns-3.44 and configure it: `./ns3 configure --build-profile=optimized`.
3. Build the UAV-X programs: `NS3_DIR=~/ns-3.44 UAVX_HOME=<folder for runs> bash ns3/scripts/install.sh`.

Paths default to `/mnt/d/uavx-ns3` (WSL) and `D:\uavx-ns3` (Windows). Override with `UAVX_HOME` / `UAVX_HOME_WSL` / `UAVX_NS3_WSL`, `UAVX_REPO` (this repo) and `UAVX_WS` (ROS workspace).

## Run

**ns-3 starts by itself with every simulation.** Once `uavx-bridge` is built, `ros2/run_level.sh` (any level, `gc1`, `demo3d` or a scenario file) does this on its own:

1. starts the ns-3 bridge and uses it as the radio (`UAVX_RADIO_BACKEND=ns3`);
2. opens the live ns-3 view in a new browser tab (starting UAV-X Lab if it isn't running);
3. after the run, replays the whole run packet by packet in ns-3 and opens it in **NetAnim**.

The number of drones always comes from the scenario that is running, because `radio_net` sends ns-3 every node's Gazebo position. **Disturbances** injected from the Gazebo control panel (comm outage, UAV failure, packet loss, bit errors, jamming) are sent to ns-3 as they happen. The live view shows them (jamming zone, failed and silenced drones, purple impaired links with the delivery ratio ns-3 gives them). The bridge logs them in `<bridge_log>_disturbances.jsonl`, and the NetAnim replay re-creates them (first outage, jamming window and BER/packet-loss window; failures as UAV kills).

Turn it off with `--no-ns3` (or `UAVX_RADIO_BACKEND=internal`). Skip only the browser tab with `UAVX_NS3_VIEW=0`, and only the NetAnim replay with `UAVX_NS3_NETANIM=0`.

**In NetAnim:** *Animator* plays the packets. *Packets* lists every frame with its headers. *Stats › Counters* shows Wi-Fi MAC/PHY and IPv4 counters plus ours (frames waiting, forwarded, hops and ETX cost to the GCS). *Stats › Routing* shows the team's ETX route table per node every 2 s: click the folder icon next to *Sim Time* and open `<run>_routes.xml` from the same folder as the animation file.

**Live, from the browser:** run `ns3/lab/UAV-X Lab.bat` (or `python ns3/lab/server.py`), open http://127.0.0.1:8770/live.html and press *Start Level 4*. Within about a minute you see:
* the drones moving at their Gazebo positions,
* every radio link as ns-3 rates it (distance, delivery ratio, SNR),
* the PoIs with their positions, turning yellow when found and green when the report reaches the GCS, with the delay and hop count,
* charts of links up, mean delivery ratio and report delays, a feed of mission events and the referee's verdict.

Tick *show Gazebo window* to watch the 3D Gazebo view side by side.

**From a terminal:**
```bash
bash ns3/scripts/gz_ns3_run.sh 4 --no-pov        # Level 4 in Gazebo with the ns-3 radio (add --gui for the 3D window)
bash ns3/scripts/replay_one.sh <run_dir> <bridge_log> --netanim   # replay any run again
```

**Packet-level ns-3 only (no Gazebo), with your own fleet:** in the Lab main page set the number of UAVs, surveyors, `R_COMM`, PoIs, speed and mission time, add disturbances (UAV loss, outage, jammer, bit errors) and press *Run*. Or directly:
```bash
uavx-stack --plan=assign --nUav=10 --nSurveyors=4 --nTargets=6 --rComm=120 --speed=12 --missionTime=900 --viz=1 --anim=1
```
`--help` lists every option.

## Results so far

* Level 4 (2 UAVs, 3 PoIs) in Gazebo with the ns-3 radio: **PASS**. All 3 reports reached the GCS within 0.08 s, one over 2 hops.
* ns-3's 802.11a model is more forgiving near the edge than the team's own `internal` model: it delivers almost every frame up to the 100 m `R_COMM` cut-off, where `internal` expects about 85 %.
