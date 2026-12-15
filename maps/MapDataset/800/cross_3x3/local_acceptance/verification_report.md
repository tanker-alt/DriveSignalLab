# Pure cross 3×3 spacing candidate acceptance

Date: 2026-12-11 (local). CARLA 0.9.15 renderer: `D:\WindowsNoEditor\CarlaUE4.exe`, RPC port 2000.

The local route check uses one physics enabled vehicle, all traffic lights held green, spectator chase view and an RGB camera attached to the vehicle. It validates map loading, road continuity and route traversal. It does not evaluate signal phase safety or traffic capacity.

| Candidate | Junction center spacing | Conflict envelope clear segment | Junctions | Signals / controlled lanes | Grid seams | OpenDRIVE SHA-256 |
|---|---:|---:|---:|---:|---:|---|
| `cross_3x3_spacing500_probe` | 500 m | 455 m | 9 | 108 | 12 | `daf8e157f435f707c135a865884a6692fc7a5749570fba48591c11c6935b6328` |
| `cross_3x3_spacing800_probe` | 800 m | 755 m | 9 | 108 | 12 | `9d63ae202be12b6d211e2699ae49194ed8e4d292ac9cff7637f99a6c40f19e32` |

Both maps use `type=cross`, 3 rows × 3 columns, three incoming lanes, the `urban_cross3_v1` road standard and the same movement allocation. CARLA loaded 108 native signal heads per map and verified each head against its assigned OpenDRIVE lane. Static admission audits passed signal/controller references, stop line safety rules, junction graph connectivity and all 12 seam pairs. Topology validation passed 108 permitted movements and 72 seam direction/lane checks.

## 500 m candidate

- OpenDRIVE center spacing: 500 m. Each internal approach arm is 227.5 m; adjacent arms yield a measured 455 m clear segment between junction conflict envelopes.
- Continuous route: 4,197 m, all 9 junctions and 8 seams, with 6 planned lane changes.
- Local drive: passed; all junctions visited in planned order; zero collisions; maximum tracking error 0.65 m; destination error 1.96 m; CARLA settings restored.
- Evidence: `continuous_drive_validation.json`, `continuous_route.json`, `continuous_trajectory.json`, `simple_appearance.json`, and `follow_camera\start.png` plus `follow_camera\visit_*.png`.

## 800 m candidate

- OpenDRIVE center spacing: 800 m. Each internal approach arm is 377.5 m; adjacent arms yield a measured 755 m clear segment between junction conflict envelopes.
- Continuous route: 6,597 m, all 9 junctions and 8 seams, with 6 planned lane changes.
- Local drive: passed; all junctions visited in planned order; zero collisions; maximum tracking error 0.65 m; destination error 1.97 m; CARLA settings restored.
- Evidence: `continuous_drive_validation.json`, `continuous_route.json`, `continuous_trajectory.json`, `simple_appearance.json`, and `follow_camera\start.png` plus `follow_camera\visit_*.png`.

## Baseline comparison

The frozen v9 pure cross baseline `cross_3x3_connected_20261103` has 350 m center spacing, 22.5 m junction radius, a 305 m clear segment and OpenDRIVE SHA-256 `9486cd1b265e703cfde8eddc56573de35971902f97dc09c2121a20085cebe2eb`. Lane counts, turn allocation, signal rules and junction count are held constant in both candidates. Expected OpenDRIVE changes are grid coordinates and lengths, plus derived junction, signal and stop line positions. The baseline files were not modified.

Server migration and the 0.80 traffic demand experiment were not run in this stage.