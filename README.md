# T-DAFE

**A recoverable DAG decision memory for decentralized multi-robot frontier exploration under unreliable communication**

T-DAFE records frontier observations, selections and terminal events in a directed acyclic graph (DAG). When a robot detects a missing parent block, it can request that block, replay its events and update its local frontier state. A terminal or stale frontier can trigger cancellation of the robot's current Nav2 goal. Each robot scores eligible frontiers locally using its pose, synchronized state, completion regions and growth directions. The experiment supervisor manages readiness and stopping. It does not assign exploration goals.

This repository contains ROS 2 packages, simulation models, configuration, tests and analysis code. The [versioned Zenodo record](https://doi.org/10.5281/zenodo.24384698) holds the original source snapshot, protocol, traces and outcomes. The experiments used simulated TurtleBot3 Burger robots.

| Goal | Start here | Requirements |
| --- | --- | --- |
| Verify the reported summaries and four recovery controls | [Recheck the archive](#recheck-the-archive) | Python, approximately 64 MB download |
| Recompute run metrics from every attempt | [Raw replay](#raw-replay) | Both Zenodo archives, Linux and 2 GiB of temporary space |
| Run a new two-robot simulation | [Gazebo pilot](#gazebo-pilot) | Linux, Git, Python, Docker Engine |
| Repeat the experiment grid or inject a missing parent | [Full benchmark](#full-benchmark) and [Recovery controls](#recovery-controls) | Validated simulation environment |

Clone into a writable directory under your Linux home directory. Run the remaining commands in Bash from the root of the clone.

```bash
git clone https://github.com/chucuong25698/T-DAFE.git "$HOME/T-DAFE"
cd "$HOME/T-DAFE"
```

Snap-packaged Docker can see a different `/tmp` from the host, which can cause a permission error when colcon creates `log/`. Use an up-to-date Python 3.10 or later with `tarfile.data_filter`. The host analysis scripts use the standard library.

## Recheck the archive

This is the shortest reproducibility check. It needs neither ROS nor Docker. Download the reviewer archive from [Zenodo](https://zenodo.org/records/24384698) or use the command below.

```bash
mkdir -p "$HOME/tdafe-data"
curl -fL --retry 3 'https://zenodo.org/records/24384698/files/tdafe_round2_reviewer_v2.tar.gz?download=1' -o "$HOME/tdafe-data/tdafe_round2_reviewer_v2.tar.gz"
python3 scripts/reproduce.py "$HOME/tdafe-data"
```

If Zenodo returns HTTP 403, open the [record](https://zenodo.org/records/24384698) in a browser and follow its access instructions. You can also run the Python command with the directory containing a previously downloaded copy of the same archive.

The script verifies the archive SHA-256, checks four control traces against their block, event, frontier and goal IDs, and regenerates 17 CSV files from the archived run, pair and event tables. It compares the new files byte for byte with the reference tables. See `recheck/tables/computed/` and `recheck/tables/controls/control_timeline.csv`. For another check, pass a fresh directory with `--output`.

The main outcome counts runs whose exploration stop reason is `coverage_reached` at the 90% gate. Final coverage may increase during return. Mission success also depends on the return phase. The archived counts are 47/90 for goal sharing (B1), 34/90 for T-DAFE (B6) and 82/90 for the adapted pose-sharing CRESRᵖ baseline (`CRESR_P`). In B6, 74 of 83 recovery opportunities had a confirmed cancellation. The control tests establish a mechanism and do not measure a mission benefit.

## Raw replay

Keep the reviewer archive above and download the companion tar (about 1.25 GB). Run this in a separate working directory from any active simulation, or specify an external destination with `--output`.

```bash
curl -fL --retry 3 'https://zenodo.org/records/24384698/files/tdafe_round2_raw_attempts_v2.tar?download=1' -o "$HOME/tdafe-data/tdafe_round2_raw_attempts_v2.tar"
python3 scripts/reproduce.py "$HOME/tdafe-data" --raw
```

This path extracts the original source and processes all 416 attempts one scenario at a time in a temporary directory. It checks the protocol, recorded image identities and attempt checksums with the archived analyzer, then runs the analysis addenda from this repository. Expect 270 valid main runs, 144 valid sensitivity runs, two retained infrastructure failures and no missing scenarios. It compares the regenerated CSVs and matrix audit with the archive. See `recheck/raw/computed/matrix_audit.json`. Use `*_zero_aware.csv` for the corrected group and paired statistics because the early summary helper dropped some numeric zeros.

## Gazebo pilot

Use a native Linux host with Docker Engine running locally. The container uses ROS 2 Humble, Gazebo Classic, Nav2, SLAM Toolbox and Cyclone DDS. The host needs Bash, Git, Python 3 and permission to run Docker. No host ROS installation or display is needed. The runner uses the host network and IPC. Use one simulation at a time on a host without another active Gazebo server.

```bash
docker info --format '{{.ServerVersion}}'
bash scripts/workspace.sh image
bash scripts/workspace.sh build
bash scripts/workspace.sh test
python3 tools/round2_frozen_runner.py matrix | wc -l
python3 tools/round2_pilot_runner.py --map wall_5 --team 2 --method B6 --profile N3 --seed 11
```

The image command builds `tdafe-round2:humble-classic` from the study Dockerfile. If you already have this image, you can reuse it and start at the workspace build. The build compiles eight packages. The test command runs the FL-DAG and TF bridge suites. The matrix count is 414. The pilot uses a separate output tree and never contributes to this count.

A completed pilot prints `"status": "valid_outcome"` and `"validation_errors": []`. When both result files have been written, the runner stops the container. If `container_stopped_after_result` is true, its shutdown can yield Docker exit code 137. Check the validation fields and the recorded stop reason together. Inspect the record and events with

```bash
run=pilot_wall_5_r2_s11_B6_N3
attempt="revision_round2/pilot/attempts/$run/attempt_001"
cat "$attempt/attempt_record.json"
head -n 3 "$attempt/$run/causal_trace.csv"
head -n 3 "$attempt/$run/selector_decisions.csv"
```

`navigation_deadlock` and a simulated `timeout` are valid outcomes. A wall-clock timeout, missing mandatory log or configuration mismatch is an infrastructure failure. Inspect `launcher.log` and `validation_errors`. After correcting an infrastructure error, keep the failed directory and use `--attempt-number 2` for a second pilot. Set `--ros-domain-id` if domain 58 is in use. Scheduling can change event times and stop reasons even at a fixed seed.

## Full benchmark

The matrix crosses two maps (Map 1 = `wall_5`, Map 2 = `wall_7`), teams of 2–6 robots, three network profiles, seeds 11, 13 and 17, and three methods. The 144 additional B6 runs vary one factor at a time across 24 matched cases. The six variants change the matching radius (0.25 or 0.75 m), recovery retries (1 or 5), or region scale (1 or 3 m).

| Profile | Loss | Delay | Jitter | Blackout intervals in simulation seconds |
| --- | ---: | ---: | ---: | --- |
| N0 | 0% | 0 ms | 0 ms | None |
| N3 | 30% | 500 ms | 300 ms | None |
| N4 | 15% | 200 ms | 100 ms | 60–90 and 180–220 |

Run the pilot first. The original archival policy requires a second mounted filesystem for raw attempts. The archived attempts expanded to about 24 GiB. Allow extra space for new runs. The runner checks for at least 10 GiB free on the backup filesystem at the start of each stage and reserves space on the primary disk based on the pilot. Replace the example path with an existing directory on your second filesystem.

```bash
bash scripts/benchmark.sh /mnt/second-disk/tdafe
```

If the validated pilot was a later attempt, pass its directory containing `run_result.yaml` as the second argument. On first use the script freezes a new local protocol with the current Git commit, package snapshot, Docker image ID and dependencies. It runs main and sensitivity scenarios sequentially, checks each archive, and retains valid outcomes on resume. An infrastructure failure can receive one further attempt. Use the same command and mounted disk to resume. Interrupt with Ctrl+C, check `docker ps` for a remaining `tdafe-r2-` container and preserve any incomplete attempt for inspection. The runner refuses to overwrite it.

```bash
python3 tools/round2_frozen_runner.py status
cat revision_round2/frozen_benchmark/final_analysis/matrix_audit.json
```

Review `attempt_audit.csv`, `per_run_metrics.csv`, `all_run_method_zero_aware.csv`, `paired_main_summary_zero_aware.csv`, `sensitivity_coverage_gate_summary.csv` and `correction_event_evidence.csv` in the same report directory. The complete analysis requires 414 valid outcomes. Keep the backup mounted because the attempt paths link to it.

## Recovery controls

After building the workspace, run each arm once on both maps. These four experiments are separate from the 414 scenarios.

```bash
(
  set -e
  for map in wall_5 wall_7
  do
    for arm in recovered withheld
    do
      python3 tools/round2_control_runner.py --map "$map" --mode "$arm"
    done
  done
  python3 tools/round2_control_verify.py
  python3 revision_round2/controls/extract_successor_goals.py
)
```

Check `revision_round2/controls/control_verification.json` and `control_timeline.csv`. The recovered arm tests the 11 ordered stages from missing-parent detection through the canceled Nav2 result. The withheld arm tests that only detection and the request occur for that parent. The injector needs an accepted goal on robot `tb2`. For infrastructure errors inspect `injector.log`, `launcher.log` and the attempt record.

## Code and provenance

- [Robot-local selection](src/fl-dag/fl_dag/fl_dag/nodes/territory_aware_selector_node.py), [replay and synchronization](src/fl-dag/fl_dag/fl_dag/nodes/), [ROS interfaces](src/fl-dag/fl_dag_msgs/), [experiment launch](src/fl-dag/fl_dag_bringup/launch/) and [evaluation](src/fl-dag/fl_dag_eval/).
- [Scenario generator and runner](tools/round2_frozen_runner.py), [core analysis](tools/round2_analysis.py) and [analysis addenda](revision_round2/analysis_addendum/).
- [Simulation assets](src/multi_robot/), [frontier detector](src/m-explore-ros2/) and [map merge dependency](src/mapMergeForMultiRobotMapping-ROS2/). The launch file looks up `merge_map` even when merging is disabled.

The original benchmark identifies commit `06e7d0bdc72115e92468fb4bd3cc25c136c2a296` in the archived project. This public distribution keeps the robot logic, worlds, scenario definitions and evaluation code. It omits unrelated legacy tooling and non-runtime assets, uses a generic maintainer contact in project metadata, includes the launch dependency above in the new source hash, and adds build, verification and interruption handling. The control runner allows more time for Docker startup and checks attempt validity. Fresh builds can resolve different package versions. Use the Zenodo source and recorded attempts for the historical checksums.

The ROS packages retain their license files. See the [FL-DAG](src/fl-dag/fl_dag/LICENSE) and [multi_robot](src/multi_robot/LICENSE) Apache 2.0 notices, the [m-explore-ros2 BSD license](src/m-explore-ros2/LICENSE) and the [merge_map MIT license](src/mapMergeForMultiRobotMapping-ROS2/LICENSE).
