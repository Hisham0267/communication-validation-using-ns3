# Seed-23 communication validation: internal radio vs ns-3

**Question:** if the radio under the UAV-X swarm is replaced by ns-3, does the GC1 mission on the
team's scenario seed (23) still run correctly: does it finish, are all PoIs found and reported,
is every report inside the 10 s rule, and does it come out the same as with the team's own
radio model?

**Answer (model-in-the-loop, seed 23, no disturbances): yes.** Every referee check that
passes with the internal radio also passes with ns-3, the mission ends normally ("all UAVs
finished"), 10/10 PoIs were found, surveyed and reported, and every report reached the GCS in at
most 0.14 s, over relay chains of up to 13 hops. ns-3 answered 512,610 link queries during the
run (802.11a, log-distance + NIST error model, hard 100 m range).

## How it works

`run_seed23.sh` runs GC1 with `--seed 23` twice, changing only the radio:

| run | radio |
|---|---|
| internal | the team's own channel model (`radio_backend: internal`) |
| ns3 | `UAVX_RADIO_BACKEND=ns3`: `radio_net` sends every node's position to the ns-3 program `uavx-bridge`, and ns-3 decides each link's delivery ratio, SNR and delay |

Then `compare_runs.py` lines up the two referee `summary.json` files. ns-3 **passes** when:

1. the mission ends the same way as the baseline;
2. every referee check that passes with the internal radio also passes with ns-3;
3. every PoI report reaches the GCS within 10 s.

Checks that already fail with the internal radio are open swarm issues, not radio issues. They are
listed, but they don't count against ns-3.

Two harnesses:

* **`mil` (model-in-the-loop):** the real swarm nodes (companion x14, GCS, radio_net,
  scenario_manager, referee) on a simulated clock, with kinematic aircraft in place of
  Gazebo + ArduPilot. A 45-min mission takes about 2 minutes. Not modelled: rotor/attitude
  dynamics, EKF noise, wind, contact, camera imagery.
* **`gazebo`:** the full stack, Gazebo Harmonic + 14 ArduPilot SITLs, headless. This is the
  acceptance test, but it needs a strong machine (16 GB RAM and many cores) and hours of time.

`--disturb` replays the seed-23 disturbance schedule from the reported practice run
(`s23_disturbances.json`: uav4 and uav5 failures, BER and packet loss on uav1, an emergency PoI,
and a 10 s comm outage on uav11).

## Run it

```bash
# Docker (everything installed)
docker compose run --rm sim validate mil
docker compose run --rm sim validate mil --disturb
docker compose run --rm sim validate gazebo            # heavy

# on a machine with the ROS workspace and ns-3 (see ns3/README.md)
NS3_DIR=~/ns-3.44 bash validation/run_seed23.sh mil
```

The script prints the verdict. `comparison_*.md` in the results folder has the full tables, and
the exit code is 0 for OK and 1 when ns-3 differs.

## Results

### Seed 23, model-in-the-loop, no disturbances ([full table](results/seed23_mil/comparison_mil.md))

| | internal radio | ns-3 radio |
|---|---|---|
| mission end | all UAVs finished | all UAVs finished |
| mission completion rate | 1.0 | 1.0 |
| PoIs found / surveyed / reported | 10 / 10 / 10 | 10 / 10 / 10 |
| reports within 10 s | 10 / 10 | 10 / 10 |
| report latency mean / max | 0.09 s / 0.14 s | 0.09 s / 0.14 s |
| max hops of a report | 13 | 13 |
| unicast delivery (ARQ) | 100 % | 100 % |
| link latency mean / p95 | 4.98 / 6.33 ms | 4.97 / 6.33 ms |
| unexpected route loss (UAV-s) | 10.0 | 2.0 |
| no link beyond 100 m | pass | pass |
| mission time (sim) | 2540 s | 2441 s |

**Verdict: OK.** ns-3 reproduces the internal radio's behaviour on seed 23. Its 802.11a model is a
little more forgiving close to the 100 m edge, so there are slightly fewer route drops and the
mission finishes about 100 s sooner.

Checks that fail **with both radios** (swarm issues, unchanged by ns-3): 20 m in-flight
separation (12.5 m internal; ns-3 happened to pass with 23.9 m), area coverage ≥ 90 % (about 30 %),
the sector sweep, and a few seconds of airborne route loss.

### Seed 23 with the disturbance schedule, model-in-the-loop ([full table](results/seed23_disturbed_mil/comparison_mil.md))

The 11 console injections from the reported seed-23 practice run, replayed at the same mission times:
uav4 and uav5 fail, BER 0.21 and 15 % packet loss on uav1, an emergency PoI, and a 10 s outage on uav11.
ns-3 is told about each one as it happens (679,076 link queries in this run).

| | internal radio | ns-3 radio |
|---|---|---|
| mission end | all UAVs finished | all UAVs finished |
| every disturbance handled | 11 / 11 | 11 / 11 |
| tasks done (incl. emergency PoI) | 9 / 11, T1 + T10 out of time | 9 / 11, T1 + T10 out of time |
| mission completion rate | 0.818 | 0.818 |
| report latency mean / max | 0.07 s / 0.11 s | 0.07 s / 0.11 s |
| every report that arrived was within 10 s | yes | yes (9 / 9) |
| max hops of a report | 10 | 10 |
| unicast delivery (ARQ) | 99.98 % | 99.98 % |
| unexpected route loss (UAV-s) | 6.0 | 4.0 |

**Verdict: OK.** ns-3 gives the same mission outcome under the disturbances. With two of the 14 aircraft
lost, both radios run out of time for T1 and T10 (T10 needs the whole fleet as a relay chain). That is a
fleet-size limit of the swarm, not a radio effect.

### Gazebo SITL

The Docker image builds, and its preflight passes for GC1 (14 UAVs, every ROS package, the forest
world). `validate gazebo` started seed 23 with the internal radio, and all 14 companions, the radio
and the referee came up. On the 4-core cloud machine, though, 14 ArduPilot SITLs plus Gazebo ran at
about 0.005x real time (8.5 s of mission in 30 min), so a 45-min mission would take days, and the run
was stopped. The 14-UAV run also overheats the team laptop. Run `validate gazebo` on a machine with
many cores and 16 GB+ RAM. Level 4 (2 UAVs, 3 PoIs) in Gazebo with the ns-3 radio passed earlier,
with all 3 reports at the GCS within 0.08 s (see `ns3/README.md`).
