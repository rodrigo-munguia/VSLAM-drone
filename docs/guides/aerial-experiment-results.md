# Inspect a flight with common experiment results

Run from the repository root. The offline reader needs Python and the source package on its import path.

```bash
export PYTHONPATH="src/webot_package:$PYTHONPATH"
log=/tmp/flight.jsonl
out=$(mktemp -d)
python3 -m webot_package.mission_results --log "$log" \
  --manifest "$log.manifest.json" --summary "$out/summary.json" \
  --states "$out/states.jsonl" --intervals "$out/intervals.jsonl" --events "$out/events.jsonl"
```

Omit `--summary` to print the summary. For an older dedicated-launcher log, omit `--manifest`; add `--mission path/to/mission.json` to recover compiled geometry when its hash matches the native log. Export filenames must be new. The original log, manifest, mission and profile are read-only inputs.

Use state `position_enu_m` for an actual trajectory. Check `state_provenance` to see whether position is physical GPS or a committed kinematic simulator pose. Common ground-horizontal speed is suitable for plotting the aircraft together. Use each result's declared speed kind when comparing tracking error. Airspeed and ground-horizontal velocity have different meanings during climbs.

```bash
jq -c '{simulation_time_s,position_enu_m,ground_horizontal_mps,airspeed_mps}' "$out/states.jsonl"
jq -c 'select(.kind == "stationary_action_completed" or .kind == "hover_interrupted" or .kind == "heading_preparation_completed")' "$out/events.jsonl"
jq -c 'select(.record == "valid_hover_interval")' "$out/intervals.jsonl"
jq '{terminal,quality,time: .time.observed_duration_s,cruise: .tracking.metrics}' "$out/summary.json"
```

For a fixed-wing and multirotor run of the same geographical mission, normalize each into its own directory. Verify the mission hash and frame before comparing trajectory, altitude or duration. Use `--window START END` to match a historical acceptance interval in native simulation seconds. See the [contract](../contracts/aerial-experiment-result-v1.md) for weighting and missing-sample behavior and the [A6c report](../evidence/vslam-mission-a6c/REPORT.md) for a complete common-only plot command.

For cancelled, failed or truncated logs, use the same command. Read `terminal.outcome` and the quality ledger independently of the normalizer exit status. A manifest-only validation failure can be inspected with `--manifest`. To reproduce a flight, check the manifest's configuration, invocation, registered environment and input hashes, then rerun the recorded native launcher with fresh output paths and the corresponding source/build and Webots environment. To reproduce normalization only, reuse the original inputs and options. Existing launcher workflows generate native telemetry and the manifest as before.
