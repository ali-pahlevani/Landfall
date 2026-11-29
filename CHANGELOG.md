# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/) (see `docs/PLAN.md` §11.1).

## [Unreleased]

## [1.1.0] - 2026-11-28

LiDAR first, off by default: with `lidar_first.mode` `disabled` the relocalizer does what 1.0.0
does. No frozen interface changed; the new parameters, CLI options and result columns are
additions (*Frozen interfaces* under 1.0.0).

### Added

- **LiDAR first** (`docs/relocalization.md`, *LiDAR first*; `docs/PLAN.md` V72): the parameter
  `lidar_first.mode` (`disabled`, the default, keeps 1.0's behavior; `confirm`; `standalone`) and
  `lidar_first.alone_margin` (0.10). Each frame's scan is searched over the whole map first; vision
  gets the place where it fits best as one more place, and with `standalone` a pose the scan alone
  tells apart stands without vision. The result's message, its hypotheses and the debug image tell
  where the pose came from.
- `landfall query`: `--set lidar_first.mode=…` and `lidar_first.alone_margin`, and the result
  columns `pose_source`, `lidar_gap` and `lidar_seconds`.
- `evaluate_scan_check --lidar-first`: what the scan alone would give on a recording with ground
  truth, at each margin.
- Two simulation worlds where the LiDAR alone can't tell places apart, made by
  `landfall_tools/sim/make_worlds.py`: a corridor with identical door niches and a hall alike
  turned 180°, with their maps, recording routes and benchmark scenarios
  (`benchmark_depot.sh SITE=corridor` or `twin_hall`); `LIDAR_FIRST=1` runs the benchmark with
  `lidar_first.mode standalone`.
- The kidnap benchmark with LiDAR first, and in the two new worlds with and without it and with
  AMCL's global localization (`docs/benchmark.md`, *Results*; the result files in
  `landfall_benchmark/results/seed2027_v1.1/`).
- The roadmap after 1.0: the README's *Roadmap* and `docs/PLAN.md` §15 (LiDAR first, thresholds
  that calibrate themselves, a map that maintains itself, tooling, comparisons with other
  relocalizers).

### Changed

- The simulation's interactive demo (`sim/scripts/try_depot.sh`) runs the relocalizer with LiDAR
  first (`sim/params/relocalizer_depot_watchdog_lidar_first.yaml`); `RELOCALIZER_PARAMS` picks
  another parameter file. The relocalizer's own default stays `disabled`.

### Fixed

- `evaluate_scan_check` skips scans taken within 50 ms of a jump of the ground truth (a teleport):
  their truth was interpolated between two places.
- A pose the kidnap watchdog published from a check of the extrinsics monitor (the last of two
  agreeing checks) came on `~/status` with trigger `monitor`, which `RelocalizationResult` doesn't
  define; it is the watchdog's relocalization, trigger `watchdog`. The kidnap benchmark counts only
  the watchdog's poses, and missed these.

## [1.0.0] - 2026-11-18

The first release. Nothing was released before it: the entries below record what the development
milestones (`docs/PLAN.md`, M0 to M7) added and how it changed on the way. *Frozen interfaces*
lists what 1.x keeps compatible.

### Frozen interfaces

From 1.0.0 on, these keep their names and meaning in every 1.x release. 1.x may add parameters
(with defaults that keep today's behavior), launch arguments, CLI options and file columns (read
CSV files by their header), but changes no message or service (a changed field changes the type
over the wire) and changes the database schema only with a migration (`landfall migrate`; the
relocalizer refuses a database of another schema version). Anything else waits for 2.0.

- **Messages and services** (`landfall_msgs`):
  - `srv/Relocalize`: request `num_frames`, `timeout`, `dry_run`; response `result`.
  - `msg/RelocalizationResult`: constants `SUCCESS` 0, `AMBIGUOUS` 1, `NO_MATCH` 2,
    `REJECTED_SANITY` 3, `REJECTED_SCAN_CHECK` 4, `REJECTED_CONSISTENCY` 5, `NOT_READY` 6, `BUSY` 7;
    fields `stamp`, `status`, `trigger` (`service`, `startup`, `auto`, `watchdog`), `message`,
    `published`, `pose`, `scores`, `hypotheses`.
  - `msg/RelocalizationScores`: `frames_used`, `num_inliers`, `inlier_ratio`,
    `mean_reprojection_error_px`, `height_error_m`, `tilt_error_deg`, `inlier_coverage`,
    `ambiguity_ratio`, `scan_hit_ratio`, `scan_violation_ratio`,
    `consistency_translation_error_m`, `consistency_rotation_error_deg`, `elapsed_s`, `closeness`,
    `stopped_early`, `scan_alternative_gap`.
  - `msg/Hypothesis`: constants `STAGE_RETRIEVED` 0, `STAGE_SOLVED` 1, `STAGE_SANITY_PASSED` 2,
    `STAGE_SCAN_PASSED` 3; fields `pose`, `cluster_id`, `num_inliers`, `inlier_ratio`,
    `keyframe_ids`, `stage_reached`, `rejection_reason`.
  - `msg/RecorderStatus`: `stamp`, `session`, `recording`, `paused`, `frames_seen`, `keyframes`,
    `rejected_pose_uncertain`, `rejected_no_motion`, `rejected_speed`, `rejected_tilt`,
    `rejected_blur`, `rejected_exposure`, `rejected_no_pose`, `last_keyframe_pose`.
- **Nodes** (lifecycle, components in `landfall_ros`):
  - `landfall_relocalizer` (`landfall::ros::RelocalizerNode`, executable `relocalizer_node`):
    subscribes the image (`image.topic`, raw or `<topic>/compressed`), `camera_info.topic`,
    `scan.topic`, `map`, `imu.topic` and `localization.pose_topic`; publishes `output.topic`
    (`/initialpose`), `~/status` (latched), `~/markers`, `~/debug_image` and `/diagnostics`;
    serves `~/relocalize`; calls `output.service` (`/set_initial_pose`) in service mode and the
    localization's `get_state` (`output.amcl_node`).
  - `landfall_recorder` (`landfall::ros::RecorderNode`, executable `recorder_node`): subscribes the
    image, camera info, `scan.topic`, `imu.topic` and `pose_source.covariance_topic`; publishes
    `~/status` (latched) and `~/markers`; serves `~/set_paused`.
- **Parameters**, with their types, defaults and ranges as `docs/parameters.md` lists them
  (generated from the code; CI keeps it current):
  - `landfall_relocalizer`: `autostart`, `database_path`, `map_yaml`, `require_map_match`,
    `tf_timeout`; `ambiguity.*`: `cluster_angle_deg`, `cluster_radius`, `max_score_ratio`;
    `auto_trigger.*`: `cooldown`, `duration`, `enabled`, `max_std_xy`, `max_std_yaw_deg`;
    `backend.*`: `execution_provider`, `models_dir`, `num_threads`; `bond.*`: `enabled`;
    `camera_info.*`: `topic`; `consistency.*`: `max_rotation_error_deg`, `max_translation_error`,
    `min_frame_interval`, `num_frames`; `debug.*`: `dump_dir`, `publish_image`, `publish_markers`;
    `extrinsics_check.*`: `warn_rotation_deg`, `warn_translation`; `extrinsics_monitor.*`:
    `enabled`, `max_angular_speed`, `max_linear_speed`, `max_localization_std_xy`, `min_samples`,
    `period`, `warn_rotation_deg`, `warn_translation`; `frames.*`: `base`, `camera`, `global`,
    `odom`; `gravity.*`: `ramp_tilt_deg`, `source`; `image.*`: `time_offset`, `topic`, `transport`;
    `imu.*`: `frame`, `max_age`, `max_angular_rate`, `topic`; `kidnap_watchdog.*`: `confirmations`,
    `cooldown`, `enabled`, `max_rotation_deg`, `max_translation`, `min_scan_fit`, `period`;
    `localization.*`:
    `pose_topic`; `matching.*`: `min_cosine`, `ratio`; `output.*`: `amcl_node`, `compensate_motion`,
    `covariance`, `map_std_xy`, `map_std_yaw_deg`, `mode`, `service`, `std_xy`, `std_yaw_deg`,
    `topic`, `vision_std_scale`; `pnp.*`: `floor_height_std`, `floor_tilt_std_deg`,
    `max_iterations`, `max_reproj_error_px`, `refinement`, `solver`, `success_prob`; `query.*`:
    `early_stop_closeness`, `early_stop_frames`, `timeout`, `top_k`; `sanity.*`:
    `max_floor_elevation`, `max_height_error`, `max_mean_reproj_error_px`, `max_tilt_error_deg`,
    `min_inlier_coverage`, `min_inlier_ratio`, `min_inliers`, `min_inliers_unique`,
    `require_free_space`; `scan.*`: `max_time_offset`, `topic`; `scan_check.*`:
    `alternative_margin`, `check_alternatives`, `hit_tolerance`, `max_range`, `max_twin_support`,
    `max_violation_ratio`, `min_hit_ratio`, `min_known_ratio`, `min_valid_beams`, `mode`,
    `refine_pose`, `search_angle_deg`, `search_radius`, `unique_margin`; `shadow.*`: `log_path`;
    `startup.*`: `delay`, `enabled`, `max_attempts`, `retry_interval`.
  - `landfall_recorder`: `autostart`, `max_keyframes`, `output_dir`, `session_name`, `tf_timeout`;
    `bond.*`: `enabled`; `camera_info.*`: `topic`; `frames.*`: `base`, `camera`, `global`, `odom`;
    `gating.*`: `covariance`, `max_angular_speed`, `max_linear_speed`, `max_std_xy`,
    `max_std_yaw_deg`, `max_tilt_deg`, `min_rotation_deg`, `min_translation`, `speed_window`;
    `gravity.*`: `source`; `image.*`: `format`, `jpeg_quality`, `time_offset`, `topic`, `transport`;
    `imu.*`: `frame`, `max_age`, `topic`; `pose_source.*`: `covariance_topic`, `max_covariance_age`,
    `type`; `quality.*`: `max_mean_intensity`, `max_saturated_fraction`, `min_mean_intensity`,
    `min_sharpness`; `scan.*`: `max_time_offset`, `topic`.
- **Behavior tree nodes** (`landfall_nav2_bt_nodes`): `ReLocalize` (input ports `service_name`,
  `num_frames`, `timeout`, `dry_run`, `server_timeout`, `wait_for_service_timeout`; output ports
  `status`, `pose`) and `IsLocalized` (`pose_topic`, `max_std_xy`, `max_std_yaw_deg`, `max_age`,
  `latched`); the example tree `navigate_to_pose_w_relocalization.xml`, one per Nav2 release.
- **Launch files** (`landfall_bringup`): `bringup.launch.xml` and `localization.launch.xml` (`map`,
  `database`, `params_file`, `relocalizer_params_file`, `startup_relocalization`, `autostart`,
  `namespace`, `use_sim_time`, `log_level`), `navigation.launch.xml` (`params_file`,
  `behavior_tree`, `autostart`, `namespace`, `use_sim_time`, `log_level`),
  `relocalizer.launch.xml` (`database`, `params_file`, `startup_relocalization`,
  `use_lifecycle_manager`, `autostart`, `namespace`, `use_sim_time`, `log_level`).
- **The `landfall` command**: `build`, `inspect`, `report`, `verify`, `migrate`, `query` and
  `--version`, with the options `landfall` prints without arguments.
- **Files**: the map database, schema version 1 (`docs/database.md`: application id `LDFA`, the
  tables `meta`, `maps`, `cameras`, `sessions`, `keyframes`, `backends`, `local_features`,
  `global_descriptors`, `landmarks`, `observations`, `covisibility`, `vocabulary`, `pca`, and the
  keyframe flag bits); staging folders, format 2 (`docs/recording.md`); the builder configuration
  keys of `landfall build --config` (`docs/recording.md`); the shadow log's columns
  (`shadow.log_path`: `stamp_ns`, `trigger`, `status`, `frames_used`, `pose_stamp_ns`, `x`, `y`,
  `yaw`, `localization_x`, `localization_y`, `localization_yaw`, `error_m`, `error_deg`,
  `localization_std_xy`, `localization_std_yaw_deg`, `inliers`, `scan_hit_ratio`, `elapsed_s`,
  `closeness`, `stopped_early`, `scan_alternative_gap`, `message`).

### Added
- Implementation plan (`docs/PLAN.md`).
- Package skeletons: `landfall_core`, `landfall_msgs`, `landfall_ros`, `landfall_nav2`,
  `landfall_bringup`, `landfall_benchmark`, plus `landfall_tools` (Python, not a ROS package).
- Interface definitions in `landfall_msgs`: `Relocalize.srv`, `RelocalizationResult`,
  `RelocalizationScores`, `Hypothesis`, `RecorderStatus` (frozen in 1.0.0, see above).
- Distro compatibility layer with compiled probes: Ceres 2.0/2.2 manifolds, `cv_bridge` headers,
  rosbag2 receive timestamps, bond and diagnostics on plain lifecycle nodes, Nav2 `BtServiceNode`
  with BehaviorTree.CPP v3/v4, and CMake helpers for packages without exported targets.
- Docker image for Humble, Jazzy and Lyrical; GitHub Actions for build/test and lint.
- `landfall_core` library (M1): camera models (plumb_bob, rational_polynomial, equidistant),
  SHA-256, SQLite map database schema v1 with migrations, map_server-compatible map loader (Humble
  and Jazzy pixel rules), likelihood-field LiDAR scan verifier, ORB/SIFT with grid bucketing,
  ratio and mutual-nearest matchers, vocabulary tree with TF-IDF bag of words and inverted index,
  dense retrieval index, upright 2-point / P3P / OpenCV PnP (PoseLib LO-RANSAC), gravity from IMU
  or flat floor, sanity checks, pose clustering and ambiguity, multi-frame odometry consistency,
  decision policy, extrinsics health estimator.
- `landfall_core_build` library: known-pose triangulation (pair RANSAC, multi-view DLT, Ceres
  refinement, filters).
- AddressSanitizer + UndefinedBehaviorSanitizer CI job for `landfall_core`.
- Keyframe recording (M2): `landfall_recorder` lifecycle node and component (keyframe gates on
  localization covariance, motion, speed, IMU tilt, sharpness and exposure; crash-safe staging
  folders; status, markers, pause service, diagnostics, bond), and the same gates on recorded bags.
- Map building (M2): `landfall build`, `inspect`, `report`, `verify` and `migrate`. The builder
  extracts features, trains the vocabulary, selects and verifies image pairs, builds tracks,
  triangulates with the poses fixed, runs the bounded pose-prior bundle adjustment, and writes a
  deterministic database with a report (`report.md`, `report.json`, `coverage.png`).
- Backend registry, thread pool, two-view geometry (5-point and rotation-only LO-RANSAC), database
  codecs for features and global descriptors.
- Depot simulation (Gazebo Harmonic, Nav2, TurtleBot 4 with a 640 x 480 camera and ground truth)
  for recording and evaluation: `docker/Dockerfile.sim`, `scripts/sim.sh`, `landfall_bringup/sim/`;
  `evaluate_poses` compares recorded and built poses with the ground truth.
- Test fixture `depot_small` (4.9 MB bag readable on every distro) and CI tests that build it and
  compare the map loader with `nav2_map_server`.
- Relocalization (M3): `landfall_relocalizer` lifecycle node and component. It answers
  `~/relocalize` on a worker thread (deferred response), checks readiness first (database, map
  match, camera, AMCL active, a subscriber, TF), and collects frames until enough agree with
  odometry. Each frame goes through retrieval, places, 2D-3D matching, the upright or P3P pose and
  the sanity checks, and frames that look like two places are ambiguous. The pose is
  motion-compensated before it goes to `/initialpose` or AMCL's `set_initial_pose`. The node also
  has a startup trigger, `~/status`, markers, a debug image, `debug.dump_dir`, diagnostics, a bond,
  the startup extrinsics check and IMU gravity. Thresholds can change at runtime.
- `landfall_core`: `LocalizationMap` (read-only database with lazily loaded, cached keyframe
  features) and the single-frame `Localizer`.
- `landfall query`: relocalizes a bag offline, emulating node requests, and writes one CSV row per
  request. `evaluate_poses --queries` scores the rows against ground truth.
- `docs/parameters.md`, generated from the nodes' declarations (`scripts/update_parameters_doc.sh`).
  A test fails when it is stale.
- `docs/relocalization.md`, and the M3 simulation results: 86 % success with 3-frame requests
  across sessions, in a depot whose two halves look alike, and 1 wrong (mirror) pose in 316
  requests, with vision checks only.
- Tests: the relocalizer in-process (readiness, BUSY, publishing, dry runs, startup, lifecycle,
  parameters), as components, on the fixture against ground truth, and in a launch test where AMCL
  under `nav2_lifecycle_manager` converges after the relocalizer's pose.
- LiDAR verification in the relocalizer (M4). Every pose that passes the vision checks is checked
  against the nearest `LaserScan`, moved to the image's time with odometry: hits, beams that see
  through mapped walls, known space, over a small search window, ramp-aware with an IMU. A place
  counts as a competitor (AMBIGUOUS) only if it passes the check too. `scan_check.mode`: required
  (default), optional or disabled.
- Automatic relocalization (`auto_trigger.*`, off by default): a request when the localization's
  reported uncertainty stays high, then a cooldown.
- Extrinsics monitor (`extrinsics_monitor.*`): while the localization is confident, a dry-run
  request every minute; its successes measure where the camera sits on its mount, and
  `/diagnostics` warns when it moved. Detection only. A service request preempts it.
- Shadow log (`shadow.log_path`): every request that publishes nothing as a CSV row, next to the
  localization's own pose, for field validation.
- `evaluate_scan_check` (landfall_benchmark): the LiDAR check on a recording, at the true poses and
  at wrong ones. `landfall query` checks scans too (`bag.scan_topic` in the build configuration).
- M4 simulation results: 95 to 96 % success and no wrong pose with 3-frame requests across
  sessions; the LiDAR check accepted 99.8 % or more of the true poses and none of 216,100 wrong
  ones.
- Tests: scan check modes, inconsistent odometry, the auto trigger (in-process, and in a launch test
  where it relocalizes a scattered AMCL once), the extrinsics monitor (silent on the recording,
  warns about a camera moved by 3 cm and 2°), preemption, and the scan check on the fixture.
- Learned backends on ONNX Runtime (M5, optional library `landfall_core_onnx`): XFeat local
  features, with the post-processing in C++ following XFeat's `detectAndCompute` and PyTorch's
  `grid_sample` arithmetic, and a generic ONNX global descriptor with EigenPlaces and MegaLoc
  presets. CPU by default; CUDA and TensorRT providers when ONNX Runtime has them (unverified).
- Model management: `landfall_tools/models.yaml` (pinned upstream files, licenses, checksums),
  `scripts/fetch_models.sh`, export scripts for XFeat and EigenPlaces, and MegaLoc's own ONNX file.
  A database records the SHA-256 of its models and refuses a missing or different one.
- `scripts/export_models.sh`: the whole export in one command. It sets up the pinned Python
  packages in a virtual environment, downloads the pinned upstream files with
  `fetch_models.sh --upstream` (each SHA-256 checked) and takes the parity images from the
  fixture bag (`landfall_tools/export/parity_images.py`). Its work files are kept in
  `~/.cache/landfall/export`. `megaloc.py --pytorch` also checks the SHA-256 of upstream's model
  code.
- `landfall build` and `landfall query` take `--models-dir` and `--execution-provider`; the
  relocalizer takes `backend.models_dir` and `backend.execution_provider`.
- `docs/models.md`: presets, usage, the ONNX contracts, parity, and the license and provenance
  audit of the models.
- Tests of the learned path without downloads: synthetic ONNX models and parity files
  (`landfall_core/test/data`), the C++ post-processing against torch's own `grid_sample` (exact),
  and a learned global descriptor end to end through the builder, the database and the localizer.
  A CI job builds without ONNX Runtime; the build also compiles against Ubuntu 26.04's ONNX
  Runtime 1.23.2.
- Nav2 integration (M6): the behavior tree nodes `ReLocalize` (asks the relocalizer for a pose)
  and `IsLocalized` (AMCL's pose is certain enough) in the plugin library `landfall_nav2_bt_nodes`,
  for Nav2 1.1, 1.3 and 1.5 (BehaviorTree.CPP 3 and 4). `ReLocalize` doesn't need its service when
  the tree is loaded, retries a busy relocalizer and waits 20 s for an answer by default.
- Example tree `navigate_to_pose_w_relocalization.xml`, Nav2's default tree of each release with
  relocalization before navigating (when the localization is uncertain) and as the first recovery.
  It relocalizes from up to twelve headings (turning 30° after a failed attempt), then clears both
  costmaps, and in the recovery plans the path again from the new pose.
- Launch files in `landfall_bringup`: localization (map_server, AMCL and the relocalizer under one
  lifecycle manager), navigation (nav2_bringup's, with Landfall's tree), both together, and the
  relocalizer alone; `params/relocalizer.yaml` and the per-distro Nav2 overlays
  `params/nav2_<distro>.yaml`. `docs/nav2_integration.md`.
- Simulation: the M6 navigation run (`sim/scripts/navigate_depot.sh`,
  `sim/launch/depot_navigation.launch.xml`): startup relocalization, navigation, a kidnap.
- Kidnap watchdog in the relocalizer (M7, off by default, `kidnap_watchdog.*`): dry-run checks of
  the localization's pose, every 10 s; after two in a row that pass every check but disagree with
  the localization by more than 1 m or 20°, a relocalization (trigger `watchdog`). The extrinsics
  monitor's checks count too.
- Scan alternatives (M7): once a pose has passed every check, the relocalizer fits the LiDAR scan
  everywhere else in the map; a place it fits better by `scan_check.alternative_margin` (0.01)
  makes the frame AMBIGUOUS (`scan_check.check_alternatives`, on). It stops a building's look-alike
  place that vision found and the LiDAR check alone let through: the benchmark's first development
  run published two such wrong poses in the depot.
- `summarize_shadow` (landfall_benchmark): the relocalizer's shadow log against the localization,
  per trigger, with the 95 % upper bound of the disagreement rate (field validation).
- `landfall_tools/install_onnxruntime.sh`: official ONNX Runtime 1.24.3 builds (CPU, GPU with
  CUDA 12, aarch64), checked against their SHA-256, for `-DONNXRUNTIME_ROOT`.
- `landfall_bringup/rviz/landfall.rviz`: map, scan, AMCL's particles and pose, the robot, the
  relocalizer's markers and debug image.
- Documentation: `docs/architecture.md`, `docs/sensors.md` (camera, odometry fusion, IMU, LiDAR,
  frames), `docs/tuning.md`, `docs/troubleshooting.md`, `docs/field_validation.md` (the
  procedure on a real robot), `docs/benchmark.md`.
- Humble simulation: the depot on the TurtleBot 4's own simulator (Gazebo Fortress):
  `sim/scripts/start_depot_sim_humble.sh`, `record_depot_humble.sh`, `navigate_depot_humble.sh`,
  `sim/launch/depot_humble.launch.xml`, `sim/params/localization_depot_humble.yaml`. The M7 run:
  the recording, a database, the startup relocalization 4.3 cm from the truth and the first goal;
  after the kidnap the robot stopped where the recording never drove, and the goal aborted
  (`docs/nav2_integration.md`).
- `evaluate_poses` reads the ground truth as `nav_msgs/Odometry` or `tf2_msgs/TFMessage` too
  (`--gt-child`), as the TurtleBot 4 simulator publishes it.
- `evaluate_scan_check --symmetry`, `--symmetry-search`, `--sweep` and `--alternatives`: the LiDAR
  check at a building's look-alike poses, other thresholds, and how much better the scan fits
  elsewhere. `sample_placements` prints the benchmark's placements of a seed.
- The kidnap benchmark (M7, `docs/benchmark.md`): `kidnap_runner` moves the simulated robot to
  random places and measures how Landfall (looking around from up to eight headings), AMCL's
  global localization or the kidnap watchdog give it its pose back; `summarize_benchmark` writes
  the results tables with 95 % Clopper-Pearson bounds. Scenarios: `landfall_benchmark/scenarios/`;
  depot world variants (other light, added goods, crates removed): `landfall_bringup/sim/worlds/`;
  `sim/scripts/benchmark_depot.sh` runs it; `landfall_tools/plot_benchmark.py` draws the figures.
- M7 benchmark results (seed 2027, 100 placements per row; `docs/benchmark.md`, README): no wrong
  pose from Landfall in 800 placements. Success with `classical` / `learned_cpu`: 93 / 78 % in the
  depot as mapped, 91 / 77 % in other light, 46 / 44 % with nine stacks of goods the map doesn't
  have (the LiDAR check refuses near them), 68 % (`classical`) with crate stacks gone that the map
  still has. AMCL's global localization: 6 to 8 % success and 82 or 83 wrong poses per 100. The
  kidnap watchdog undid 85 % of the kidnaps (median 39 s) without a needless relocalization. Result
  files in `landfall_benchmark/results/seed2027/`, figures in `docs/images/`.
- `CONTRIBUTING.md`, and `.pre-commit-config.yaml` with CI's formatting, flake8 and policy checks
  at the same versions.
- Docker workflow: the runtime image of each distro, built and started on every push to main and
  on version tags; pushed to the GitHub Container Registry when the repository variable
  `LANDFALL_PUBLISH_IMAGES` is `true`.
- Keyframe poses from scan matching and odometry (PLAN V56): the recorder stores each keyframe's
  LiDAR scan (`scan.topic`, `scan.max_time_offset`) and odometry pose; `landfall build` matches
  every scan to the map near the recorded pose, fuses the match with the recorded pose (fully only
  where they agree, and only in the directions the scan confirms), ties consecutive keyframes by
  odometry in a pose graph, and starts pair selection, triangulation and the bundle adjustment
  from it (builder keys `poses.*`, `bag.scan_max_time_offset`). The build report gains a
  "Keyframe poses" section, keyframes the flags `kFlagScanMatched` and `kFlagScanUnmatched`.
  `landfall_core`: `matchScan` (correlative scan-to-map matching; its covariance counts the
  surfaces' directions and any near-equal second fit in the search window), odometry residuals in
  the bundle adjustment. On the URDF Maker warehouse drive (372 keyframes, AMCL recording) the
  keyframe poses' error fell from 12.1 / 44.3 cm (median / 90th percentile) to 3.4 / 32.6 cm, and
  the database's landmarks from 4567 to 5376 (5378 with true poses). The rest of the tail is
  aisles where one scan fits two positions equally and AMCL sat on the wrong one (T-011).

- `RelocalizationScores` reports how close a request came to a pose (`closeness`), whether it
  ended early (`stopped_early`) and how much better the scan fits the pose than any other place
  (`scan_alternative_gap`, NaN when that search didn't run); the shadow log gains the same three
  columns, and the debug dump `alternatives_skipped`.
- Trying Landfall by hand: `sim/scripts/try_depot.sh` starts the depot simulation with Gazebo's
  window and RViz (Nav2 with the example tree, the startup relocalization, the kidnap watchdog);
  `scripts/sim.sh` opens windows on the display with `LANDFALL_SIM_GUI=1`, and the simulation
  image has RViz (`docs/nav2_integration.md`, "Trying it by hand").
- The kidnap benchmark in the TurtleBot 4 warehouse, run locally (its shelves are non-commercial
  models): `SITE=warehouse` for `sim/scripts/benchmark_depot.sh`, `scenarios/warehouse.yaml`, the
  recording route `sim/routes/warehouse_loop.txt`; `sim/scripts/record_depot.sh` takes another
  world and its turns on the spot at leg ends from the environment. Landfall `classical` localized
  all 100 placements there (a median 7.8 s, no wrong pose); AMCL's global localization was right
  once and claimed 88 wrong poses.

### Changed
- The recorder and `landfall build --bag` no longer gate frames that come with a LiDAR scan on the
  localization's covariance (PLAN V57; `gating.covariance`, `without_scan` by default, `always`
  for the old behaviour): the build matches those frames to the map. A keyframe whose scan doesn't
  match the map now counts its recorded pose only loosely (`poses.disagreement_std_*`), so its
  odometry carries it, and where the scan agrees the recorded pose counts less the less precise
  the scan is in a direction (std scan std² / `poses.recorded_std_xy`). On the URDF Maker warehouse
  route: 594 keyframes instead of 372, 8,698 landmarks instead of 5,376, relocalization success
  4.1 % -> 6.4 % of the 904 sweep frames (6.1 % with true poses), no wrong pose (live settings).
- The feature detector no longer sees the floor near the robot (PLAN V58;
  `features.floor_mask_distance`, 5 m unless set, 0 keeps the floor): the build hides the pixels
  whose ray meets the floor nearer than that, from each keyframe's camera model and base -> camera
  TF, and stores the distance with the local features, so queries hide the same floor. On the URDF
  Maker warehouse route (fix 2's recording): 15,039 landmarks instead of 8,701, relocalization
  success 6.4 % -> 9.6 % of the 904 sweep frames; with true keyframe poses 6.1 % -> 9.2 %, no
  wrong pose. With AMCL's poses, 3 of the new successes are 0.51-0.52 m off, in the southern
  aisles where the nearby keyframes are 0.45-0.55 m off (T-011). Databases built before keep
  working without a mask; rebuild them to use it. The build report and `landfall build` give the
  features per keyframe and how much of the image the mask hid.
- `ILocalFeatures::extract` takes the image's camera and its pose on the robot (`ImageGeometry`).
- Keyframe poses where the scan can't tell (PLAN V59, T-011): odometry links count less the more
  the robot turned (`poses.odom_std_xy_per_rad`, 0.1 m per radian), and the recorded pose counts
  only at `poses.disagreement_std_xy`, now 1 m, where the scan contradicts it or can't tell a
  direction. The build report checks the recording against these assumptions: keyframes whose scan
  fits a second place almost as well (a wall the map has twice; flagged, orange on the coverage
  map, a warning above 5 %), and the odometry against the scan matches (a warning when turns err
  more than a quarter above the setting); it also warns when the floor mask hides more than 60 %
  of the image. On the URDF Maker warehouse route: wrong poses 3 -> 0, median error 7.3 -> 5.2 cm,
  success 9.6 -> 9.3 % of the sweep frames; in the depot simulation unchanged (98.2-98.6 %, no
  wrong pose).
- The build report measures coverage on the floor the robot can reach (PLAN V60; builder keys
  `coverage.clearance`, `coverage.target`): the free floor at least the robot's clearance from
  obstacles (by default the clearance it kept while recording), connected to the drive, and which
  of 8 heading sectors a keyframe holding at least 40 landmarks sees from within 1 m.
  `coverage.png` shades that floor (red no view, yellow one direction, blue two or more) instead of
  drawing a heading rose per cell; `landfall build` prints the shares and warns when less than
  `coverage.target` (80 %) of that floor has a view. `report.json`'s summary has `coverage_*`
  instead of `heading_sector_fraction` and `both_directions_fraction`. `docs/recording.md` gains a
  driving protocol ("Where to drive"). On the URDF Maker warehouse, a 70-minute drive by it gave
  82 % of the floor a view (the earlier route: 32 %): success 9.3 -> 22.8 % of the sweep frames,
  look-around 48 -> 85 of 113 places, median error 5.2 -> 3.4 cm. In the aisles where the map draws
  walls twice the keyframes stay up to 0.57 m off (T-011), and two requests there were 0.52 and
  0.56 m off.
- The relocalizer accepts fewer inliers where the LiDAR scan tells the place apart, and refuses
  poses that rest on keyframes the build couldn't place (PLAN V61). A pose with
  `sanity.min_inliers_unique` (20) to 39 inliers stands where every other place fits the scan at
  least `scan_check.unique_margin` (0.05) worse and no place within 1 m fits almost as well. A pose
  whose inliers come for more than `scan_check.max_twin_support` (0.5) from keyframes whose scans
  fitted a second place within 1 m (the build's flag) is `AMBIGUOUS`. `sanity.min_inlier_ratio` is
  0.1 (was 0.25). `landfall query` writes what the scan told apart (`alternative_gap`,
  `twin_distance`, `twin_nats`, `twin_support`, `unique`). On the URDF Maker warehouse: single
  requests 22.8 -> 27.3 %, wrong poses 2 -> 0, median error 3.4 -> 3.1 cm, look-around 85 -> 75
  of 113 places (in the aisles with doubled walls 26 -> 14); in the depot simulation's
  cross-session requests unchanged (98.7 and 98.2 %, no wrong pose); in the kidnap benchmark,
  unmapped goods 46 -> 52 % and removed crates 68 -> 76 %, no wrong pose
  (`landfall_benchmark/results/seed2027_v61/`).
- The relocalizer publishes a covariance estimated for each pose instead of a fixed 25 cm and 5°,
  and refines each pose on the floor (PLAN V62). The last refinement fits the base's x, y and yaw to
  the inliers with its height and tilt held near the floor and gravity (`pnp.refinement` floor,
  `pnp.floor_height_std` 3 cm, `pnp.floor_tilt_std_deg` 1°; `free` keeps the PnP solution). The
  covariance comes from that solution (the inliers' geometry and reprojection noise), widened by
  `output.vision_std_scale` (2), plus the map's own error (`output.map_std_xy` 2.5 cm,
  `output.map_std_yaw_deg` 0.2°); a request's frames are fused by covariance intersection
  (`output.covariance` estimated; `fixed` publishes `output.std_xy` and `output.std_yaw_deg` as
  before). It is published as a cover without negative entries, because Nav2's AMCL on Lyrical
  rejects a negative correlation as malformed: a negatively correlated pair loses its correlation
  and both variances grow by 1 + |ρ|, never narrower than the estimate. `landfall query` writes the
  estimate (`cov_*`, `noise_px`), `evaluate_poses` scores it against the truth (`--errors` writes
  every pose's error), the kidnap runner records the published one (`published_std_m`,
  `published_std_deg`, `published_error_sigma`). Against the truth, 96.4 % of the warehouse's and
  99.0 % of the depot's position errors lay inside the estimate's 95 % region (the published cover:
  96.8 and 99.1 %), at 3.6 / 2.8 cm and 2.7 / 2.5 cm (median long / short axis) and 0.2°; success
  and accuracy didn't change (warehouse 249 right instead of 247, depot 98.7 and 98.6 %, no wrong
  pose). In the kidnap benchmark, unmapped goods 52 -> 50 % and removed crates 76 -> 76 %, no wrong
  pose (the four placements that changed did so at their fifth to eighth heading); 92.9 % of the
  published positions inside the 95 % ellipse (published as estimated: the run came before the
  cover); AMCL after converging as close as with the fixed covariance
  (`landfall_benchmark/results/seed2027_v62/`).
- A relocalization request ends early when it can no longer succeed (PLAN V63): a camera that
  stands still (it moved less than 1 cm and 0.5°, and its image changed by less than 2 grey
  levels) shows the same in every frame, so after `query.early_stop_frames` (2) of its frames came
  nowhere near a pose (`query.early_stop_closeness` 0.5: no place got halfway through its checks),
  with none of the request's frames nearer, the request ends with their status ("ended early" in
  its message) instead of at its timeout. Each frame's closeness is the share of its limit its best
  place's worst check reached; a place without a pose is measured by the best pose its matches gave,
  through the sanity checks. The node's dump and `landfall query` write it (`closeness`,
  `stopped_early`), and `landfall query` ends requests early as the node does. In the warehouse,
  requests simulated from the sweep frames with a camera's noise kept all but 0.1 % of their
  successes while half the failing ones ended after 2 frames. In the kidnap benchmark 47 to 63 % of
  the failing requests ended early (a median 0.4 s), a robot that found no pose gave up after 28 to
  33 s instead of 41, and successes went from 50 to 51 % with the goods, 76 to 77 % without the
  crates, and 93 (M7) to 97 % as mapped, no wrong pose; the one success the early end seemed to
  cost missed in two of three repeats without it too, the LiDAR refusing the heading that had
  found it (`landfall_benchmark/results/seed2027_v63/`).
- The example tree looks around in 30° steps, from up to twelve headings, instead of 45° from eight
  (PLAN V63): one `RetryUntilSuccessful` loop of `Spin` and `ReLocalize` (`spin_dist` sets the step,
  `num_attempts` the turns). The kidnap runner follows (`landfall.turn_deg` 30,
  `landfall.attempts` 12). In the kidnap benchmark 99 % of the placements localized instead of 97 %
  as mapped, 54 instead of 51 % with the goods and 81 instead of 77 % without the crates, none
  wrongly, in the same time where both did; a robot that finds no pose gives up 9 to 13 s later
  (after 39 to 45 s). A request succeeded 92 % of the time within 15° of a direction the
  recording looked in nearby, 66 % at 15° to 30°: 30° steps always leave a heading within 15°.
- The kidnap watchdog is on by default (`kidnap_watchdog.enabled`, PLAN V64): after a kidnap AMCL
  can stay confident on the wrong pose, which its covariance doesn't show (the covariance-based
  auto trigger stays off by default). Its cooldown (`kidnap_watchdog.cooldown`, 30 s) now begins
  with a pose it published: a relocalization of its own that published nothing is tried again at
  the next two disagreeing checks. In the kidnap benchmark it noticed and undid 94 of the 100
  kidnaps (M7: 85), a median 34 s after the kidnap, without a wrong pose, and in 68 minutes of
  navigation laps it never relocalized a right localization. Its checks cost about 15 % of one core
  of a laptop CPU (cheaper since, below). A goal under way failed when it relocalized, until the
  example trees planned again after a pose jump (below). The simulation's parameters
  (`sim/params/relocalizer_depot_sim.yaml`, `relocalizer_depot_humble.yaml`) turn it off, so that
  the kidnap benchmark's request and AMCL runs and the navigation runs measure what they did;
  `navigate_depot.sh` takes `RELOCALIZER_PARAMS` (`relocalizer_depot_watchdog.yaml` turns it on).
- CI: the Docker images retry their network steps (apt update and downloads, rosdep update and
  install).
- Staging folders are format 2: `keyframes.csv` gains the odometry pose, `scans.csv` the scans.
  Format 1 folders still build.
- The bundle adjustment's bounds around a scan-matched keyframe widen to 3 standard deviations of
  its prior (at least `ba.max_shift_xy` / `ba.max_shift_yaw_deg`); its shift statistics are
  measured from the pose graph's poses.
- License changed from MIT to Apache-2.0.
- Lyrical is a required CI distro (was allowed to fail).
- The map loader reproduces nav2_map_server's GraphicsMagick conversion exactly (color and
  transparent maps were off by one gray level on Jazzy and later).
- PoseLib is compiled without debug information (build trees shrink by about 2 GB).
- Test timeouts triple in sanitizer builds (`test_map_builder` exceeded 600 s under ASan in CI).
- The recorder's parameter descriptions stand on their own (they appear sorted in the generated
  reference).
- A scan beam violates the map when it runs on for 0.15 m of free space after the last occupied
  cell it crosses; beams that end inside a thick mapped obstacle no longer count.
- Defaults: `ambiguity.max_score_ratio` 0 (any second place that passes every check makes a frame
  AMBIGUOUS), `scan_check.min_hit_ratio` 0.85, `scan_check.refine_pose` false.
- CI reports build errors and failing tests as check annotations, readable without a GitHub login.
- `onnxruntime_vendor` is a dependency of `landfall_core`: the learned backends are built by
  default (`-DLANDFALL_WITH_ONNXRUNTIME=OFF` leaves them out).
- The localizer gives global descriptors the color image (bag of words ignores it).
- CI: `actions/checkout` and `actions/upload-artifact` v7 (Node 24); flake8 checks
  `landfall_tools`.
- CI: runner labels pinned to `ubuntu-24.04`; `ubuntu-latest` is moving to Ubuntu 26.04 (the jobs
  run in ROS containers either way).
- CI: the Jazzy amd64 job fetches the published learned models and parity files (cached until
  `models.yaml` changes) and runs `test_onnx_parity` on them; with `LANDFALL_REQUIRE_MODELS` set
  there, missing models fail the test instead of skipping it.
- `landfall_nav2`'s tests run on isolated ROS domains, `landfall_bringup`'s launch tests in a
  namespace: colcon tests packages in parallel.
- `sim/scripts/start_depot_sim.sh` runs another launch with `SIM_LAUNCH`.
- The relocalizer's accuracy table (`docs/relocalization.md`) is re-run with the scan alternatives
  check: the same successes, no wrong single-frame pose.
- The simulation image builds for Humble too (the TurtleBot 4 simulator on Gazebo Fortress, with
  Cyclone DDS); `scripts/sim.sh` takes `LANDFALL_SIM_DISTRO`.
- The M0 compile probe `test_compat_bt` gave way to the behavior tree nodes' tests.
- README: the benchmark results, how it works, a quick start and the documentation index.
- Renamed before the freeze, without aliases: the relocalizer's `auto_trigger.pose_topic` is
  `localization.pose_topic` (the auto trigger, the extrinsics monitor, the kidnap watchdog and the
  shadow log read it), `extrinsics_monitor.max_amcl_std_xy` is
  `extrinsics_monitor.max_localization_std_xy`, and `scan_check.topic` and
  `scan_check.max_time_offset` are `scan.topic` and `scan.max_time_offset`, the recorder's names
  (also for `landfall query --set`); `RecorderStatus.rejected_tf` is `rejected_no_pose`, the name
  `/diagnostics` uses.
- The example trees on Jazzy and Lyrical plan again when the controller reports that the path no
  longer reaches the robot (`INVALID_PATH`, after the localization's pose jumped: a relocalization
  by the kidnap watchdog or the auto trigger, or AMCL's own): they clear both costmaps and plan
  from the new pose, and the goal goes on instead of failing; the outer recovery also takes that
  error. In five depot navigation runs with the watchdog the robot's pose was right again 23 to 35 s
  after the kidnap and it reached the goal in four (before: the goal failed in all five); in the
  fifth, Nav2 judged the goal reached on AMCL's wrong pose 0.5 s before the watchdog published
  (T-018).
- The background checks of the kidnap watchdog and the extrinsics monitor skip the search for
  other places the scan fits when their pose agrees with the localization's (within the
  watchdog's limits) and has at least `sanity.min_inliers` inliers: the localization confirms the
  place, and the search took most of their CPU time. In 15 minutes of depot navigation laps (26
  goals) the relocalizer used 23.8 % of one core with the watchdog (31.3 % before, 16.3 % with the
  watchdog off), and no check that found a pose lay further than 8.6 cm and 1.5° from AMCL's.
  Requests that may publish search as before.
- The kidnap watchdog checks at once when something suggests the localization is wrong, instead of
  at its next 10 s check: to confirm a check that disagreed; when the localization's pose jumps and
  neither the odometry nor a pose the relocalizer published explains it (a wrong 2D Pose Estimate
  in RViz, another node's `/initialpose`); and when the scan, scored twice a second at the
  localization's pose, stops fitting the map (`kidnap_watchdog.min_scan_fit`, 0.2: hits minus beams
  that see through obstacles), as after a kidnap. A check that finds no pose leaves its suspicion
  waiting until the robot moved 0.5 m or turned 30°. Early checks take the
  place of scheduled ones, from a budget that refills at one check per `kidnap_watchdog.period`:
  never more than one check per period on average. Its cooldown after a pose it published is
  10 s (was 30 s). A check is compared with the localization's latest pose (its pose topic and
  the odometry) rather than TF, which AMCL dates ahead. When the last two checks agree with each
  other, the watchdog publishes the last one's pose, a full request that passed every check,
  instead of starting a third request, which while the robot moves took up to 9 s and sometimes
  found nothing; checks that don't agree with each other still get a fresh request. In the depot
  kidnap benchmark the watchdog undid 98 of 100 kidnaps, a median 6.0 s after them (before: 94,
  a median 34 s), and 99 of 100 wrong poses given to AMCL, a median 5.9 s after them, without a
  wrong pose or a needless relocalization; in navigation runs the pose was right again 10 to 17 s
  after a kidnap (before: 23 to 35 s), and the robot reached its goal every time.
- The kidnap benchmark's watchdog runs take `watchdog.wrong_pose`: at each placement AMCL gets the
  true pose, then a wrong one (the next placement's, with RViz's covariance), and the watchdog
  has to notice.
- Version 1.0.0 in every package. `docs/field_validation.md` is the procedure for validating
  Landfall on a robot before relying on it; no real robot has run it yet.

### Fixed
- A pose with 20 to 39 inliers was refused for a second fit of the LiDAR scan closer than 15 cm to
  the pose (`… where the scan fits a place 0.11 m away almost as well`), though a pose that close
  is right either way; where it happened, the kidnap watchdog couldn't correct a wrong pose. A
  second fit now counts as another place only from 15 cm, as the scan matcher's own do (PLAN V71).
  On the URDF Maker warehouse's 904 test frames one request changed, from refused to right (250
  right, 0 wrong); on the depot's 887 cross-session frames none.
- The simulation image could mix Nav2 releases, and Nav2's navigator then crashed (`bt_navigator`,
  exit code -11): built on a `landfall-deps` image older than the apt repository's Nav2 release, it
  held the dependency image's Nav2 packages next to newer ones. Its packages now install in one
  layer, and the build stops when Nav2's packages come from more than one release;
  `LANDFALL_REBUILD_IMAGE=1 scripts/docker_ci.sh` refreshes the dependency image without Docker's
  build cache (`docker/README.md`, "Simulation image").
- `scripts/sim.sh` starts the simulation container as your user (it started it as root and ran the
  command as you), so a `docker exec` shell is yours too and receives the simulation's messages; a
  root shell saw the topics but none of their messages.
- With the kidnap watchdog on, the extrinsics monitor never sampled: its 60 s timer fired together
  with the watchdog's 10 s timer, whose check made the node busy first, every minute (0 monitor
  checks in three 15-minute navigation runs, 6 with the watchdog off). The watchdog's checks now
  follow its budget instead of a timer: 4 and 5 monitor checks in two runs.
- The auto-trigger node test expected no third automatic request after shortening the cooldown,
  but with the localization still uncertain the trigger rightly keeps firing; it failed on GitHub's
  arm64 runner. The odometry-consistency and preemption tests no longer depend on timing, and the
  extrinsics monitor tests take one-frame samples.
- The model exports would have failed: `xfeat.py` couldn't import its helper module when run with
  `python3 -I`, the documented invocation, and neither network exported with a dynamic image size.
  XFeat's 8x8 unfolding (`Tensor.unfold`) is swapped for `pixel_unshuffle`, which gives the same
  values bit for bit (the script checks). EigenPlaces' GeM pooling takes a mean instead of a
  pooling kernel the size of the feature map. Found by exporting with random weights.
- The accuracy table in `docs/relocalization.md` counted images instead of requests: a frame that
  finds nothing doesn't end a request, so run 1 gives 434 successes in 440 requests, not 434 of
  448 (re-run in M5; same successes and wrong poses).

[Unreleased]: https://github.com/ali-pahlevani/Landfall/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/ali-pahlevani/Landfall/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/ali-pahlevani/Landfall/releases/tag/v1.0.0
