**ns3_seed23_disturbed: OK** - every check that passes in internal_seed23_disturbed passes, reports 9/9 within 10 s (max 0.11 s).

Already failing in internal_seed23_disturbed (swarm issues, not counted against ns-3): min in-flight separation >= 20.0 m; search area overflown >= 90 %; every sector swept; no airborne route loss unrelated to console impairments

| | internal_seed23_disturbed | ns3_seed23_disturbed |
|---|---|---|
| all aircraft grounded at the end | PASS: all | PASS: all |
| every UAV landed on its pad (truth, <= 3 m) | PASS: all | PASS: all |
| home-pad accuracy <= 3.0 m (truth, every landing) | PASS: max 0.00 m over 41 landings | PASS: max 0.00 m over 35 landings |
| no battery depletion | PASS: none | PASS: none |
| speed <= 11.0 m/s (truth) | PASS: 10.00 m/s | PASS: 10.00 m/s |
| height <= 100.0 m | PASS: 87.2 m | PASS: 87.2 m |
| no geofence violation | PASS: 0 | PASS: 0 |
| no collision | PASS: 0 | PASS: 0 |
| min in-flight separation >= 20.0 m | FAIL: 3.98 m in flight; 3.98 m including pad operations | FAIL: 12.17 m in flight; 4.31 m including pad operations |
| every PoI found by camera (or out of time) | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] |
| geolocation error <= 4.0 m | PASS: max 0.20 m, mean 0.08 m | PASS: max 0.19 m, mean 0.08 m |
| every PoI report reached the GCS (or out of time) | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] |
| no obstacle collision (3-D map) | PASS: 0, min clearance 7.9 m | PASS: 0, min clearance 9.0 m |
| every disturbance handled (11, 11 hidden) | PASS: uav_failure@30.0, uav_failure@164.0, ber@222.0, ber@223.0, packet_loss@249.5, packet_loss@252.0, packet_loss@253.0, ber@304.5, packet_loss@304.5, new_poi@333.0, comm_outage@522.5 | PASS: uav_failure@30.0, uav_failure@164.0, ber@222.0, ber@223.0, packet_loss@249.5, packet_loss@252.0, packet_loss@253.0, ber@304.5, packet_loss@304.5, new_poi@333.0, comm_outage@522.5 |
| every PoI surveyed (or out of time) | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] | PASS: 9/11 done (strict), 2 out of time ['T1', 'T10'] |
| search area overflown >= 90 % | FAIL: 26 % of 1600 cells | FAIL: 26 % of 1600 cells |
| every sector swept | FAIL: 0/0 | FAIL: 0/0 |
| reports delivered through a relay (>= 1) | PASS: 10 of 10, max 10 hops | PASS: 9 of 9, max 10 hops |
| relays took station (>= 1) | PASS: 65 | PASS: 56 |
| reports took <= 13 hops | PASS: 10 | PASS: 10 |
| no airborne route loss unrelated to console impairments | FAIL: 6.0 disconnected UAV-seconds unrelated to console impairments | FAIL: 4.0 disconnected UAV-seconds unrelated to console impairments |
| reports found on the network <= 10.0 s | PASS: 9 reports, max 0.11 s | PASS: 9 reports, max 0.11 s |
| no link used beyond 100 m (organisers' range) | PASS: max 100.0 m while up | PASS: max 100.0 m while up |
| no UAV flew beyond its endurance | PASS: tightest margin 216.8 s | PASS: tightest margin 177.4 s |

| communication | internal_seed23_disturbed | ns3_seed23_disturbed |
|---|---|---|
| end reason | all UAVs finished | all UAVs finished |
| mission completion rate | 0.818 | 0.818 |
| PoI reports at GCS | 10 | 9 |
| reports within 10 s | 10 | 9 |
| report latency mean / max (s) | 0.07 / 0.11 | 0.07 / 0.11 |
| unicast PDR (all / clean) | 0.9998 / 1.0 | 0.9998 / 1.0 |
| STATUS PDR UAV->GCS | 0.633 | 0.637 |
| link latency mean / p95 (ms) | 4.97 / 6.33 | 5.01 / 6.34 |
| connectivity availability | 0.99 | 0.989 |
| route down s (unexpected) | 212.0 (6.0) | 243.5 (4.0) |
| link lost events | 43 | 39 |
| sim time / wall time (s) | 2545.5 / 78.2 | 2592.5 / 116.2 |
