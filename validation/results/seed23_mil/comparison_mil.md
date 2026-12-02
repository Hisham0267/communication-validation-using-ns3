**ns3_seed23: OK** - every check that passes in internal_seed23 passes, reports 10/10 within 10 s (max 0.14 s).

Already failing in internal_seed23 (swarm issues, not counted against ns-3): min in-flight separation >= 20.0 m; search area overflown >= 90 %; every sector swept; no airborne route loss unrelated to console impairments

| | internal_seed23 | ns3_seed23 |
|---|---|---|
| all aircraft grounded at the end | PASS: all | PASS: all |
| every UAV landed on its pad (truth, <= 3 m) | PASS: all | PASS: all |
| home-pad accuracy <= 3.0 m (truth, every landing) | PASS: max 0.39 m over 41 landings | PASS: max 0.00 m over 43 landings |
| no battery depletion | PASS: none | PASS: none |
| speed <= 11.0 m/s (truth) | PASS: 10.40 m/s | PASS: 10.40 m/s |
| height <= 100.0 m | PASS: 87.2 m | PASS: 87.2 m |
| no geofence violation | PASS: 0 | PASS: 0 |
| no collision | PASS: 0 | PASS: 0 |
| min in-flight separation >= 20.0 m | FAIL: 12.48 m in flight; 6.01 m including pad operations | PASS: 23.88 m in flight; 6.0 m including pad operations |
| every PoI found by camera (or out of time) | PASS: 10/10 done (strict) | PASS: 10/10 done (strict) |
| geolocation error <= 4.0 m | PASS: max 0.15 m, mean 0.07 m | PASS: max 0.16 m, mean 0.08 m |
| every PoI report reached the GCS (or out of time) | PASS: 10/10 done (strict) | PASS: 10/10 done (strict) |
| no obstacle collision (3-D map) | PASS: 0, min clearance 9.0 m | PASS: 0, min clearance 9.0 m |
| every disturbance handled (0, 0 hidden) | PASS: none injected | PASS: none injected |
| every PoI surveyed (or out of time) | PASS: 10/10 done (strict) | PASS: 10/10 done (strict) |
| search area overflown >= 90 % | FAIL: 30 % of 1600 cells | FAIL: 28 % of 1600 cells |
| every sector swept | FAIL: 0/0 | FAIL: 0/0 |
| reports delivered through a relay (>= 1) | PASS: 10 of 10, max 13 hops | PASS: 10 of 10, max 13 hops |
| relays took station (>= 1) | PASS: 58 | PASS: 59 |
| reports took <= 13 hops | PASS: 13 | PASS: 13 |
| no airborne route loss unrelated to console impairments | FAIL: 10.0 disconnected UAV-seconds unrelated to console impairments | FAIL: 2.0 disconnected UAV-seconds unrelated to console impairments |
| reports found on the network <= 10.0 s | PASS: 10 reports, max 0.14 s | PASS: 10 reports, max 0.14 s |
| no link used beyond 100 m (organisers' range) | PASS: max 100.0 m while up | PASS: max 100.0 m while up |
| no UAV flew beyond its endurance | PASS: tightest margin 240.4 s | PASS: tightest margin 257.6 s |

| communication | internal_seed23 | ns3_seed23 |
|---|---|---|
| end reason | all UAVs finished | all UAVs finished |
| mission completion rate | 1.0 | 1.0 |
| PoI reports at GCS | 10 | 10 |
| reports within 10 s | 10 | 10 |
| report latency mean / max (s) | 0.09 / 0.14 | 0.09 / 0.14 |
| unicast PDR (all / clean) | 1.0 / 1.0 | 1.0 / 1.0 |
| STATUS PDR UAV->GCS | 0.646 | 0.644 |
| link latency mean / p95 (ms) | 4.98 / 6.33 | 4.97 / 6.33 |
| connectivity availability | 1.0 | 1.0 |
| route down s (unexpected) | 10.0 (10.0) | 2.0 (2.0) |
| link lost events | 39 | 40 |
| sim time / wall time (s) | 2540.5 / 80.6 | 2441.5 / 114.5 |
