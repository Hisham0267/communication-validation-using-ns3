# uavx-stack: your own comms stack, in ns-3

`uavx-stack` runs the communication layer of **UAVX_PROJECT_S2** unchanged in logic over a packet-level 802.11 radio. It does not use OLSR, AODV or any other ns-3 routing protocol. Every node runs C++ ports of your Python modules:

| Repository file | What was ported |
|---|---|
| `routing.py` | `RouteTable` in full: PDR from broadcast sequence gaps (5 s window), ETX = 1/PDR, +10 penalty below 0.7 PDR, unusable below 0.15, 15 % hysteresis, 3 s staleness, loop check, `max_hops` 14. |
| `radio_endpoint.py` | Frame fields (src, dst, final_dst, seq, msg_id, stamp, attempt, hops, ttl, route). Separate beacon and unicast sequence numbers. ARQ: tick every 0.2 s, retry after 1 s, then ×1.5, capped at 4 s. Outbox `flush()`. Forwarding with TTL, the route-loop check and the "not back to src" check. Reverse-path learning (20 s). ACKs to the original sender. Duplicate suppression. |
| `companion.py` | `_next_hop` (direct neighbour first, then the route to the GCS, then the reverse path). 1 Hz STATUS broadcast carrying the route advert. Unicast STATUS to the GCS every 2nd tick when more than one hop out. Route tick every 0.5 s, with a flush on route-up and on link-restored (`lost_link_s` 4). POI_REPORT and TASK_DONE sent reliably. |
| `gcs.py` | 1 Hz HEARTBEAT (cost 0). POI_CONFIRMED sent reliably after each report. TASKS sent reliably to every UAV at each re-plan. |
| `relay_plan.py` | `_straight` anchors (first hop 77.9 m, then 90 m, relays at 60 m) and `assign` as written. |
| `radio.yaml` | Ptx 12.6 dBm, log-distance path loss (PL0 40 dB, n 2.6), noise floor −90 dBm, hard 100 m range. `radio_net`'s 2 Hz link up/down feed to `observe_links` is on by default; turn it off with `--linkOracle=0`. |
| `gc1.yaml` | GCS mast at (−609, −26, 10). 14 UAVs (13 relays and 1 surveyor). T10 at (485, 485). 9 seeded PoIs appearing between 30 and 700 s, 2 of them at the start. 10 m/s. 20 s survey per PoI. 8 s fail timeout. 1500 s mission, then return. |

## How it differs from the Gazebo stack

* **The radio is real 802.11a (6 Mbit/s).** Unicast hops get MAC ACKs and up to 7 retries. Broadcasts don't, and they collide with hidden terminals along the chain. `radio_net` instead delivers every frame on a viable clean link.
* **Motion comes from a built-in planner, not your GCS.** The chain re-anchors by straight-line interpolation (which keeps every hop under 90 m). The surveyor flies straight to each PoI, hovers 20 s, and detects it 2 s after arriving. Batteries, recharging, A* and terrain are not modelled. To use your real flights, replay a Gazebo run with `convert_run.py` and `--positions` / `--events`.
* **Message sizes are estimates** of the repository's JSON bodies: STATUS 560 B, POI_REPORT 260 B, TASKS 320 B, ACK 40 B. Change STATUS with `--szStatus`.

## Options

`--help` lists them all. The main ones:

* `--seed`
* `--killBeforePoi=i`: kills the middle relay of PoI *i*'s chain 1 s before that PoI is detected.
* `--killUav` / `--killTime`
* `--outageUav` / `--outageStart` / `--outageDur`
* `--ber`
* `--assign=repo|fixed`
* `--linkOracle`
* `--dataMode`
* `--positions` / `--events`
* `--anim=1`

Set the environment variable `UAVX_DEBUG=<t>` to print every node's next hop, cost and outbox size every 2 s from time *t*.

## Outputs

* `summary.csv`: one row per run.
* `*_reports.csv`: one row per PoI, with detection time, hops, latency, attempts and ACK round-trip time.
* `*_e2e.csv`: every end-to-end delivery, with kind, hops and latency.
* `*_positions.csv`: the flight paths.
