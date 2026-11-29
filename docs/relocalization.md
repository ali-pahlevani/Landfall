# Relocalization

`landfall_relocalizer` finds the robot on the map from camera images and hands the pose to AMCL.
It localizes each image against a map database built with `landfall build`
([recording.md](recording.md)). Then it checks the result three ways: is it plausible, does the
LiDAR scan fit the occupancy map there, and do several frames agree with odometry? Only then does
it publish `/initialpose`, or call AMCL's `set_initial_pose` service. Vision proposes, LiDAR and
odometry verify. A request that can't be sure answers with a reason and publishes nothing.

## Running it

```bash
ros2 run landfall_ros relocalizer_node --ros-args \
  -p database_path:=/path/to/site.landfall.db \
  -p image.topic:=/camera/image_raw -p image.transport:=raw \
  -p camera_info.topic:=/camera/camera_info \
  -p scan.topic:=/scan \
  -p frames.base:=base_footprint \
  -p autostart:=true
```

The node is also a component, `landfall::ros::RelocalizerNode`. It is a lifecycle node with a bond,
so it can be listed after `amcl` in the `node_names` of `lifecycle_manager_localization`.
`landfall_bringup`'s launch files do that, and Nav2's navigator can ask it for a pose through the
behavior tree node `ReLocalize`: see [`docs/nav2_integration.md`](nav2_integration.md).

A missing or unusable database doesn't fail the *configure* transition, because it must not stop
AMCL's lifecycle manager. Instead, every request answers `NOT_READY` with the reason, and
`/diagnostics` reports an error.

Ask for a pose:

```bash
ros2 service call /landfall_relocalizer/relocalize landfall_msgs/srv/Relocalize \
  "{num_frames: 0, timeout: 0.0, dry_run: true}"   # 0: use the node's parameters
```

The answer, also latched on `~/status`, is a `landfall_msgs/RelocalizationResult`. It carries a
status, a message, the pose when the status is `SUCCESS`, the worst scores across the frames used,
and the hypotheses of the last frame. A request that arrives while another one runs is answered
`BUSY` at once.

## What a request checks

Before it uses any image, the request answers **`NOT_READY`** when one of these is missing:

| Reason in the message | Fix |
|---|---|
| `map database not loaded: …` | `database_path`, or rebuild the database (schema, backend versions) |
| `no occupancy grid on 'map' yet` / `the map on 'map' differs from the database's (…)` | Run map_server with the map the database was built from; `require_map_match: false` skips the check |
| `… is not the map YAML/image the database was built with` | `map_yaml` is set and points at other files |
| `no camera_info on '…'` / `the camera is W×H, the database was built for W×H` | Camera topics, or rebuild for this camera |
| `nothing subscribes to /initialpose` / `AMCL (amcl) is inactive, not active` | Only when publishing: AMCL must be up and active (`output.amcl_node`; empty skips the check) |
| `no LaserScan on 'scan' (scan_check.mode is required)` | `scan.topic`; no LiDAR at all: `scan_check.mode: optional` or `disabled` (see *The LiDAR check*) |
| `no transform odom -> base_footprint at the image` / `… -> camera` | TF at the image stamps (see `tf_timeout` and `image.time_offset`) |
| `no scan on 'scan' within 0.50 s of the image` | Scan and image clocks (`scan.max_time_offset`) |
| `no image on '…' within N s` | Image topic and transport |

Then it collects frames at least `consistency.min_frame_interval` apart. It continues until
`consistency.num_frames` (default 3) of them produced a pose, `query.timeout` runs out, or it can
no longer succeed: a camera that stands still in front of a scene that doesn't change shows the
same in every frame, so once `query.early_stop_frames` (2) such frames came nowhere near a pose
(*How close a frame came*, below), and no frame of the request came near one, the request ends with
what they found ("ended early" in its message). Each frame goes through these steps:

1. Extract features. Retrieve the `query.top_k` most similar keyframes and group them into places,
   by shared landmarks or by camera proximity.
2. Match each place 2D–3D, then solve the pose: upright LO-RANSAC with the gravity from the IMU or
   the flat floor, falling back to P3P. Refine it on the floor (`pnp.refinement`): its x, y and yaw,
   with the base's height and tilt held near what the floor and gravity say, and the covariance of
   the three (*The published covariance* below).
3. Run the sanity checks (`sanity.*`): inliers, inlier ratio, reprojection error, image coverage,
   base height and tilt, and a free map cell under the base. A pose needs `sanity.min_inliers` (40)
   inliers, or `sanity.min_inliers_unique` (20) where the LiDAR scan tells the place apart (step
   6), and `sanity.min_inlier_ratio` (0.1) of its 2D–3D matches as inliers.
4. Check the LiDAR scan nearest the image against the map at the pose (`scan_check.*`, below).
5. Cluster the poses that passed every check. A second, separate place that passed them too, with
   at least `sanity.min_inliers` inliers, makes the frame ambiguous (with fewer than 40 inliers
   for the best place, any second place does). The default `ambiguity.max_score_ratio: 0` counts it
   whatever its score: in a building whose halves look alike, the wrong half can score higher than
   the right one.
6. Fit the scan elsewhere (*Where else the scan fits* below): a place it fits better makes the frame
   ambiguous, and so does a pose whose landmarks came mostly from keyframes the build couldn't
   place; a pose with fewer than `sanity.min_inliers` inliers stands only where the scan fits
   nowhere else nearly as well.

The decision:
- Any ambiguous frame makes the request **`AMBIGUOUS`**.
- Too few valid frames give the deepest failure reached: **`NO_MATCH`** (no pose with enough
  inliers), then **`REJECTED_SANITY`**, then **`REJECTED_SCAN_CHECK`** (also for a pose with fewer
  than `sanity.min_inliers` inliers that the scan doesn't tell apart).
- Frames that disagree with the odometry between them by more than
  `consistency.max_translation_error` or `consistency.max_rotation_error_deg` give
  **`REJECTED_CONSISTENCY`**.
- Otherwise the request succeeds. The frames' poses are fused, moved to the latest odometry
  (`output.compensate_motion`) and published with their covariance.

Every threshold except the structural parameters can change at runtime with `ros2 param set` and
applies to the next request ([parameters.md](parameters.md)).

**How close a frame came** (PLAN V63). Each place is measured by the share of its limit that its
worst check reached: 12 of the 20 inliers a pose needs is 0.6, an inlier coverage of 0.05 against
0.15 is 0.33, a base height of twice `sanity.max_height_error` is 0.5, and the LiDAR's misses count
against the misses `scan_check.min_hit_ratio` allows (a hit ratio of 0.7 against 0.85: 0.15 / 0.3
= 0.5). Every check counts, not only the first that failed, since a pose has to pass them all; a
check without a scale counts 0 (a pose off the free floor). A place without enough matches or
inliers for a pose is measured by the best pose its matches gave, through the same checks:
matches by chance leave chance inliers, but seldom a pose that stands upright on the floor. A pose
with fewer than `sanity.min_inliers` inliers that the scan doesn't tell apart counts by the better
of its inliers against 40 and its scan gap against `scan_check.unique_margin`. The frame takes its
best place, 1 with a pose. Below `query.early_stop_closeness` (0.5) no place got halfway, and the
frame came nowhere near a pose. A camera stands still while it moves less than 1 cm and 0.5° (the
odometry with the extrinsics at the image) and its image changes by less than 2 grey levels on
average (a 64 x 48 thumbnail with its mean brightness removed): a camera's noise and auto exposure
stay below, a person walking through the view or a turn doesn't.

In the URDF Maker warehouse (the 904 frames of the heading sweep, each a still robot's view), 60 %
of the frames that failed came below 0.5. A real camera's frames differ, though: with a camera's
noise added (about 3 and 6 grey levels, the gain within 2 %, two copies of each frame), 57 of the
271 frames that found a pose in some copy failed in others, at times below 0.1. Requests simulated
from the copies (up to 8 frames, 3 needed) kept all but 0.1 % of their successes with the defaults,
within the simulation's own noise, while 53 % of the failing requests ended after 2 frames: a
failing request took 4.4 frames instead of 7.6. A threshold of 0.7 lost 0.4 %, 0.8 lost 0.6 %;
3 frames lost 0.02 % and ended 49 % early.

**The published covariance.** AMCL draws its particles from the covariance that comes with the pose,
so it should say how far off the pose may be: too wide, and AMCL has to narrow a cloud the pose
didn't need; too narrow, and the right place may lie outside the cloud. Each frame's pose comes from
a last refinement of its x, y and yaw on the inliers, with the base's height (0 ±
`pnp.floor_height_std`, 3 cm; not on a ramp) and tilt (gravity's ± `pnp.floor_tilt_std_deg`, 1°)
held softly: a camera whose real pitch differs from the URDF by a degree still fits. The covariance
of x, y and yaw comes from that solution: the inliers' geometry and their reprojection noise. It is
long along the view where the landmarks are far and in a narrow cone, as looking down a corridor.
That alone claims too much: the landmarks share the map's errors (the keyframe poses they were
triangulated from), which don't average out. So it is widened by `output.vision_std_scale` (2) and
the map's own error is added (`output.map_std_xy`, 2.5 cm; `output.map_std_yaw_deg`, 0.2°). The
frames of a request are fused by covariance intersection: each counts where it is sure, and the
result stays consistent however much their errors are shared (frames of one view give one frame's
covariance, not a third of it). The covariance moves with the pose to the latest odometry, without
odometry's own error over those seconds (nothing while the robot stands; T-014). Nav2's AMCL from
Lyrical on (Nav2 1.5) rejects a pose whose covariance has a negative entry, a negative correlation
too ("Received initialpose message is malformed"), so the relocalizer publishes a cover without
them, on every distribution: where two of x, y and yaw are negatively correlated, it drops their
correlation and widens both variances by 1 + |ρ|, the smallest axis-aligned ellipse around theirs.
It is never narrower than the estimate. In simulation 80-87 % of the poses had a negative entry;
the cover's long axis was a median 2-6 % longer, at most 43 %. A typical published pose says
2.5-4 cm and 0.2-0.25°, where the fixed values before (`output.covariance: fixed`, with
`output.std_xy` 0.25 m and `output.std_yaw_deg` 5°) said 25 cm and 5°. `pnp.refinement: free` keeps
the PnP solution as it is (6 DoF), with a covariance taken there.

## The LiDAR check

For every pose that passed the sanity checks, the node takes the `LaserScan` nearest the image
(at most `scan.max_time_offset` apart). It moves the scan to the image's time with odometry
and lays its beams on the occupancy map at the pose. Beams outside `range_min` and
`scan_check.max_range` don't count; neither do beams that end in unknown space.
- A **hit** is a beam that ends within `scan_check.hit_tolerance` of an occupied cell.
- A **violation** is a beam that runs on for at least 0.15 m of free space after the last occupied
  cell it crosses: the scan sees through a wall that the map has.
- The pose passes if, somewhere in a small window around it (`scan_check.search_radius`,
  `scan_check.search_angle_deg`), at least `scan_check.min_hit_ratio` (0.85) of the beams are hits
  and at most `scan_check.max_violation_ratio` (0.05) are violations. At least
  `scan_check.min_valid_beams` beams must count, and at least `scan_check.min_known_ratio` of them
  must end in known space.

People and pallets that weren't mapped make beams *short*. Those are misses, never violations, and
up to 15 % of them are tolerated. A wrong pose makes beams end in the middle of mapped free space or
pass through mapped walls. By default the published pose stays vision's; `scan_check.refine_pose`
publishes the best pose of the window instead, with vision's covariance (the window's own error
isn't estimated). In the depot simulation, that was less accurate than vision: a median error of
2.1 and 1.9 cm in the two directions, against 1.3 and 1.1 cm.

With an IMU on a ramp, beams are projected with the IMU's tilt, and beams that would hit the floor
are dropped.

**Where else the scan fits.** A building can look alike in two places: the depot's two halves do,
turned 180° about its centre. When the recording saw the wrong one of them from where the robot
looks and the right one only from elsewhere, vision finds the wrong place, the right one never
competes, and the LiDAR check can pass: near the depot's mirror poses, the scan fits well enough
for a fifth of the scans. So once a pose has passed every check (`scan_check.check_alternatives`,
on), the node fits the scan everywhere else in the map, at every heading. If it fits another place,
beyond 1 m or 30°, at least `scan_check.alternative_margin` (0.01) better than the pose (in hit
ratio less violation ratio), the frame is `AMBIGUOUS`: the message says the scan fits another place
better. Places that are truly identical for the LiDAR, such as twin aisles, fit alike and stay
vision's to decide. The search takes about 20 ms per frame on 16 threads, and about 0.25 s of CPU
time: 60 % of a frame's. Background checks whose pose the localization confirms skip it (PLAN
V67).

**What the scan tells apart.** Where the LiDAR settles the place by itself, fewer inliers suffice. A
pose with at least `sanity.min_inliers_unique` (20) but fewer than `sanity.min_inliers` (40)
inliers passes only where the scan fits every other place (beyond 1 m or 30°) at least
`scan_check.unique_margin` (0.05) worse, and no place within 1 m almost as well: in the window the
build matches keyframe scans in (±1 m, ±6°), the scan must fit best within 15 cm of the pose, and
a second fit at least 15 cm from the pose must be at least 1 nat worse (a closer one is the pose's
own place: the pose would be that close either way). Otherwise the frame is refused, and its best
hypothesis says why (`… inliers < 40 where the scan fits a place 0.47 m away almost as well`).
Without the search (`scan_check.check_alternatives: false`) or without a scan, 40 inliers it is.

**Landmarks the build couldn't place.** The build flags the keyframes whose scan fits a second place
within 1 m almost as well, typically a wall the map has twice (`docs/recording.md`, *Keyframe
poses*). Along it their poses rest on odometry and the recorded pose, so they may sit at the other
place, and so may the landmarks they triangulated and a pose found from them. A pose whose inliers
come for more than `scan_check.max_twin_support` (0.5) from such keyframes is `AMBIGUOUS` (`the
landmarks come from keyframes whose LiDAR scans fitted two places within 1 m`). The scan can't
settle it there: where the map is wrong, it may fit the wrong place better. In the URDF Maker
warehouse's aisles with doubled walls, a pose 0.56 m off fitted the map 1 nat better than the true
one. The more of a pose's inliers came from flagged keyframes, the further off it was: with at most
half of them, a median 3.5 cm and at most 22 cm (256 poses); with 90 % or more, a median 26 cm and
up to 0.56 m (19 poses). Maps without flagged keyframes, such as the depot's, never meet this
check.

In the warehouse (the 904 sweep requests against the protocol drive's database,
`docs/recording.md`), these settings localized 27.3 % of the single requests instead of 22.8 %, with
no wrong pose instead of 2, at a median error of 3.1 cm instead of 3.4. A look-around (eight
headings) localized 75 of the 113 places instead of 85: 61 of the 66 in the open north instead of
59, and 14 of the 47 in the aisles with doubled walls instead of 26, where most poses rested on
flagged keyframes (median error 26 cm where at least 90 % of the inliers came from them). With 20
inliers and no condition, 30.1 % localized and 4 were wrong (one 6.6 m off along a repeating wall).
In the depot simulation's cross-session requests (*Accuracy* below), the settings changed nothing:
98.7 % and 98.2 % success, no wrong pose. In the kidnap benchmark they took the depot with unmapped
goods from 46 to 52 % and the one with removed crates from 68 to 76 %, still without a wrong pose
(`docs/benchmark.md`).

`scan_check.mode` is `required` by default: no request runs without a scan. `optional` checks a
pose when a scan is there and accepts it on the vision checks otherwise. `disabled` never checks.
Use either only on a robot without a LiDAR the map matches: the LiDAR check is what stops a place
that merely looks right.

The check works on its own data too. `evaluate_scan_check` runs it on a recording with ground truth:
at every scan's true pose, where it must pass, and at wrong poses 0.5 to 5 m away, where it must
fail (*Accuracy* below). For a building that looks alike turned about a point, `--symmetry CX CY
ANGLE_DEG` also checks every scan at its true pose turned that way (`--symmetry-search` widens the
window, as vision's pose can be anywhere near it), `--sweep MIN_HIT MAX_VIOLATION` counts what other
thresholds would accept, and `--alternatives` measures how much better the scan fits elsewhere, at
the true poses and at the symmetric poses that pass.

## LiDAR first

By default vision proposes and the LiDAR verifies. `lidar_first.mode` (1.1, `docs/PLAN.md` §15)
turns that around: before vision, each frame's scan is searched over the whole map at every
heading, the same search as *Where else the scan fits* with no place left out. Where the scan check
passes at the place it fits best:

- `confirm`: the keyframes that looked from that place (cameras within 2 m and 45°, the nearest 10)
  become one more place for vision, as if retrieval had found them. A pose found there is vision's,
  with every check above, and its result says *vision, at the place the LiDAR scan fits best*.
  A place retrieval missed no longer costs the request.
- `standalone`: the same, and when vision gives no pose at all, the scan's place stands alone if
  every other place (beyond 1 m or 30°) fits at least `lidar_first.alone_margin` (0.10) worse, no
  place within 1 m fits almost as well (the twin test of *What the scan tells apart*) and the base
  stands on a known free cell. Its covariance is the scan match's (the beams' geometry, and the
  fit's spread over 1 m) plus the map's own error. The frame then counts like any other: the
  request still needs `consistency.num_frames` frames that agree with each other and with
  odometry. The result says *from the LiDAR scan alone*, with no inliers in its scores.
- `disabled` (the default): 1.0's order, no search.

The scan never overrules vision: a frame vision found ambiguous stays ambiguous, and where the scan
fits several places alike (aisles that look the same, a corridor, a hall alike turned about its
centre) only vision can decide, as in 1.0. In `standalone` a robot finds its pose from where it
stands even where the recording never looked, as long as the scan tells the place apart. (The
database is still needed: it holds the occupancy map the scan is matched to. The mode names aren't
"on" and "off": ROS parameter files read those as booleans.)

The margin comes from recordings with ground truth (`evaluate_scan_check --lidar-first`, every
scan's best place over the map, with and without the margin). Where the scan's best place is
another than the true one and no twin lies near, the scan fits the true place at most 0.058 (the
Nav2 warehouse) and 0.068 (the URDF Maker warehouse, whose map has doubled walls) worse. In the
depot it never is. What the scan alone would give:

| Recording (scans) | Margin 0.05: right / wrong | 0.08 | 0.10 (default) | 0.15 |
|---|---|---|---|---|
| Depot, recording drive 1 (1,065) | 1,036 / 0 | 988 / 0 | 955 / 0 | 888 / 0 |
| Depot, recording drive 2 (1,068) | 1,045 / 0 | 989 / 0 | 945 / 0 | 885 / 0 |
| Nav2 warehouse, recording drive (1,322) | 1,065 / 1 | 998 / 0 | 981 / 0 | 881 / 0 |
| URDF Maker warehouse, 113 places × 8 headings (904) | 511 / 4 | 469 / 0 | 424 / 0 | 333 / 0 |

So 0.10 is 1.5 times the widest gap of a wrong place. A site whose map is less exact, or changes
more, measures its own recordings before relying on a lower margin (`docs/tuning.md`). (The
depot's placement sweep, a teleport every 1.8 s, agrees: at all of its 1,628 scans with a usable
truth, the scan's best place was the true one.)

Replayed offline (single-frame requests, `landfall query`):

| Requests | `disabled` (1.0) | `confirm` | `standalone` |
|---|---|---|---|
| URDF Maker warehouse sweep, 113 places × 8 headings (904) | 250 (27.7 %) | 281 (31.1 %) | 487 (53.9 %) |
| Depot, one drive's images against the other's database (887) | 875 (98.6 %) | 875 | 875 |

None of them gave a wrong pose; in the sweep, every success of `standalone` lay within 0.25 m and
5° of the truth (median 2.0 cm). Of its 487 poses, 263 came from vision at the scan's best place,
206 from the scan alone and 18 from vision elsewhere. In the depot, vision already finds every
place its recording saw, and the scan's place adds nothing. `disabled` ends all 1,791 requests with
1.0's statuses and poses. The search took a median 27 ms (depot) and 40 ms (the URDF Maker map)
per frame on 8 threads; with `standalone` a frame took a median 90 ms instead of 63 in the depot.
On the laptop's 16 threads, with nothing else running, the search took a median 21 ms (depot), 29
ms (Nav2 warehouse) and 29 ms (URDF Maker map) per frame, 95 % of frames within 29 to 36 ms, and a
frame 78, 90 and 113 ms instead of 57, 59 and 33 ms with `disabled`.

In the kidnap benchmark (`docs/benchmark.md`, *Results*), `standalone` gave the robot its pose
from where it stood at 92 % of the depot's placements and 79 % of the warehouse's (1.0: 44 and
34 %), a median 0.8 s after the first request (1.0: 5.4 and 7.8 s). It lost no placement that 1.0
localized, as mapped, with goods the map doesn't have (57 against 54 %) or without crate stacks
the map still has (97 against 81 %), and gained 20, 18 of them from the scan alone where 1.0's
vision gave no pose. In a corridor and a hall where the scan fits several places alike, every
placement ended as in 1.0. The kidnap watchdog, whose checks are requests too, undid all 100
kidnaps a median 2.6 s after them (1.0: 98, in 6.0 s) and all 100 wrong poses given to AMCL in
2.7 s (1.0: 99, in 5.9 s). No pose was wrong.

Background checks (the kidnap watchdog's, the extrinsics monitor's) search only where the scan
doesn't fit the localization's pose: there the place is in question, and elsewhere the search
would be most of a check's CPU time.

Offline, `landfall query --set lidar_first.mode=standalone` replays a recording with the mode; its
results add the columns `pose_source` (`vision`, `lidar`, `both` or `mixed`), `lidar_gap` and
`lidar_seconds`.

## Automatic relocalization

With `auto_trigger.enabled: true`, the node watches the localization's own uncertainty on
`localization.pose_topic` (AMCL's `amcl_pose`). If the reported standard deviation stays above
`auto_trigger.max_std_xy` or `auto_trigger.max_std_yaw_deg` for `auto_trigger.duration` seconds,
it runs a request on its own (trigger `auto`). After that it waits at least `auto_trigger.cooldown`
seconds before the next one. It never starts while another request runs.

AMCL publishes `amcl_pose` only after a filter update, so a robot that stands still keeps its last
estimate. An AMCL that never received a pose publishes nothing, so this trigger stays quiet: that
case is what startup relocalization is for.

## Kidnap watchdog

After a kidnap, AMCL can stay confident on a wrong pose: its covariance doesn't grow (in the URDF
Maker warehouse tests it stayed at a median 13 cm while AMCL was more than 1 m off), so the auto
trigger can't tell. Nav2 notices only when the robot can't move, so until then the robot drives on
blind (docs/nav2_integration.md). The kidnap watchdog checks the localization itself, and it is on
by default since PLAN V64 (`kidnap_watchdog.enabled`): every `kidnap_watchdog.period` seconds
(default 10), while the localization has a pose, it runs a full request without publishing
(trigger `watchdog`). Like the extrinsics monitor's requests, these checks give way to any other
request and never appear on `~/status`.

It doesn't wait for the next one when something suggests the localization is wrong (since PLAN
V70). An early check starts at once:

- to confirm a check that disagreed with the localization;
- when the localization's pose jumps further than the watchdog's limits (below) and neither the
  odometry nor a pose the relocalizer published explains the jump: someone's 2D Pose Estimate in
  RViz, another node's `/initialpose`, AMCL jumping on its own;
- when the scan stops fitting the map at the localization's pose. Twice a second the node scores
  the newest scan there (0.2 to 0.8 ms on one core of a laptop CPU, under 0.2 % of the core): the
  share of its beams that end on an obstacle of the map minus the share that see through one.
  Below `kidnap_watchdog.min_scan_fit` (0.2) two scans in a row, a check starts, once, until the
  scan fits again. After a kidnap the
  localization stays where the robot was, and a scan taken somewhere else fits there far worse
  than it does at a right pose: in the depot recordings the scan at AMCL's pose never scored below
  0.2, at poses 1 m or 20° away or more it did 96 % of the time. Where the map misses much of what
  the LiDAR sees (shelving it sees through, drawn solid; goods), a right pose scores low too: in
  the warehouse simulation 2.8 % of the scans, about 16 times an hour.

An early check that finds no pose (the camera sees nothing it knows, a wall, say) says nothing
about the localization; its suspicion waits until the robot moved 0.5 m or turned 30° since, and
is checked again. A robot that stands still meanwhile gets the scheduled checks, which leave the
budget full for what comes next.

Early checks take the place of scheduled ones, so they cost nothing more: every check spends from a
budget that refills at one check per period, up to `kidnap_watchdog.confirmations` + 2 (four),
and a scheduled check waits until the budget is full. However often something looks suspicious,
the watchdog runs at most one check per period on average, and with a full budget a suspicion, one
more look and its confirmation run back to back. Where the scan-fit trigger fires often, it spends
the budget before a kidnap needs it, and the watchdog falls back to its scheduled checks; -1 turns
it off.

A check that passes every test is compared with the localization's pose at the check's stamp: its
latest correction (map → odom, from its pose topic `localization.pose_topic`) with the odometry at
the stamp. TF would show a jump of the localization late: AMCL dates its map → odom ahead by its
`transform_tolerance`. A check disagrees when the two are further apart than
`kidnap_watchdog.max_translation` (1 m) or `kidnap_watchdog.max_rotation_deg` (20°). The
extrinsics monitor's checks count too; checks that find no pose say nothing. After
`kidnap_watchdog.confirmations` (2) disagreeing checks in a row, with no agreeing one between them,
the watchdog relocalizes (trigger `watchdog`). When the last two checks agree with each other (the
earlier one moved by the odometry since, within the same limits), it publishes the last one's
pose: a full request that passed every check (since PLAN V70). Otherwise it runs a normal
relocalization, which publishes only if every check passes again. After a pose it published, its next waits `kidnap_watchdog.cooldown` seconds (10);
one that published nothing is tried again at the next two disagreeing checks, the first as soon as
the budget allows (since PLAN V64). Any published pose restarts the count, which `/diagnostics`
shows.

In the depot's kidnap benchmark (docs/benchmark.md) the watchdog noticed and undid 98 of 100
kidnaps, a median 6.0 s after the kidnap (90 % within 22.4 s; 34.1 and 63.1 s before PLAN V70),
and 99 of 100 wrong poses given to AMCL, as from RViz's 2D Pose Estimate, a median 5.9 s after
them (90 % within 25.7 s), without a wrong pose in either. The scan-fit trigger fired within 1.4 s of 99 of the kidnaps; the rest of the time
went into finding a view the recording knew, as the robot turned slowly.

The cost is at most one request every 10 s on average. In two 15-minute runs of the depot
navigation laps the relocalizer used 24.8 and 24.4 % of one core of a laptop CPU (Intel
i7-13620H) with the watchdog, against 16.3 % without it: about 8 % for the checks, of which the
scan-fit trigger, timed alone, is under 0.2 %. A check took a median 0.74 s (three frames),
one that found nothing its 5 s. Most of a check's cost is the search for other places the scan
fits (`scan_check.check_alternatives`), which every frame that passes the scan check runs on all
threads (`backend.num_threads`); a check whose pose agrees with the localization's and has at
least `sanity.min_inliers` inliers skips it (PLAN V67). A longer
`kidnap_watchdog.period` costs less in proportion, and early checks are spaced by it too once the
budget is spent; measure it on a CPU-only robot.

The risk is a relocalization that a right localization didn't need. For one, two checks in a row
must put the robot at the same wrong place, each passing every check, the LiDAR's included: it
publishes a wrong pose. It never happened in the depot: no
needless relocalization in the kidnap benchmark's 49 minutes with a right localization, nor in
its 50 minutes after the wrong poses, nor in navigation laps with no kidnap: 68 minutes (101 goals) with PLAN V64's
watchdog and 30 minutes (52 goals) with V70's, where the checks that found a pose lay at most
10.7 cm and 2.2° from AMCL's pose (docs/benchmark.md).

A watchdog relocalization happens outside the navigator's behavior tree. The path planned from the
wrong pose then no longer reaches the robot, and the controller fails with `INVALID_PATH`, an error
Nav2's own trees don't run a recovery for. The example trees clear both costmaps and plan again
from the new pose, and the goal goes on (since PLAN V66; a tree of your own needs the same,
docs/nav2_integration.md). In five depot navigation runs the pose was right again 10 to 17 s after
the kidnap, once the robot turned toward its goal (23 to 35 s before PLAN V70), and the robot
reached its goal every time. A goal can still end on a wrong pose: Nav2 judges it
reached by the localization, which may get there before the watchdog notices (T-018).

Turn the watchdog off (`kidnap_watchdog.enabled: false`) in shadow mode, where nothing may publish
(docs/field_validation.md), and where another node owns the localization's pose.

## Startup relocalization

With `startup.enabled: true`, the node relocalizes on its own after activation. It starts after
`startup.delay` and retries every `startup.retry_interval` until one attempt succeeds. Attempts
answered `NOT_READY` don't count; after `startup.max_attempts` attempts that ran, it gives up. Pair
it with AMCL's `always_reset_initial_pose: true` (PLAN §7.16).

## Extrinsics monitor and shadow log

A camera that turned on its mount (yaw) or slid sideways still passes the height and tilt checks;
localization just gets worse and worse. The extrinsics monitor (`extrinsics_monitor.enabled`, on by
default) watches for that. It only reports and never changes a transform: recalibration stays a
URDF change.

Every `extrinsics_monitor.period` seconds (default 60), while the localization reports a standard
deviation below `extrinsics_monitor.max_localization_std_xy`, the node runs a full request without
publishing (trigger `monitor`). A service request preempts it instead of being answered `BUSY`.
When it succeeds, its latest frame where the robot was slow (`extrinsics_monitor.max_linear_speed`,
`extrinsics_monitor.max_angular_speed`) gives one sample: the camera pose from vision against the
one AMCL and TF predict. Once `extrinsics_monitor.min_samples` samples are in, the per-axis median
is the camera's offset on its mount. `/diagnostics` warns above `extrinsics_monitor.warn_translation`
or `extrinsics_monitor.warn_rotation_deg` and reports an error at 2.5 times those.

A robot that drives without stopping gives few samples: in the depot drives, only about 4 % of the
images were taken while the robot was confident and slow.

With `shadow.log_path` set, every request that publishes nothing appends a CSV row. That covers dry
runs, the monitor's requests and the watchdog's checks. Each row holds the status, the pose, and the localization's own
pose and standard deviation at the same stamp. Columns:

```
stamp_ns,trigger,status,frames_used,pose_stamp_ns,x,y,yaw,localization_x,localization_y,
localization_yaw,error_m,error_deg,localization_std_xy,localization_std_yaw_deg,inliers,
scan_hit_ratio,elapsed_s,message
```

This is shadow mode. Leave the node running beside AMCL, with the monitor's period shortened, and
the log shows how often relocalization would have succeeded, missed or been wrong, without ever
publishing. Validating Landfall on a robot (`docs/field_validation.md`) is built on it.

## Diagnostics and debugging

- `/diagnostics`: readiness, database size and hash, the startup extrinsics check, the extrinsics
  monitor, the kidnap watchdog's count, and the last result.
- `~/markers`: every solved hypothesis (green valid, orange rejected), the keyframes of the winning
  place, and the published pose (blue).
- `~/debug_image`: the last frame with the winning hypothesis' inliers (green) and outliers (red).
  It is rendered only while something subscribes.
- `debug.dump_dir`: every query frame as a JPEG, plus one JSON line per frame in `queries.jsonl`
  (stage, inliers and rejection reason of every hypothesis). Use it for offline tuning.
- The log has one line per request with its status, duration, frames and milliseconds per frame.

**Startup extrinsics check.** When `base → camera` is made of `/tf_static` transforms only, the node
compares it with the transform stored in the database. It warns on `/diagnostics` above
`extrinsics_check.warn_translation` or `extrinsics_check.warn_rotation_deg`, which usually means the
database was built for another camera mount or URDF. A camera on a moving joint, such as a fork
carriage, skips this check. The extrinsics monitor covers that case.

**Cameras that stamp images when they publish them.** Some drivers stamp an image when they publish
it, not at exposure, so poses are looked up a few tens of milliseconds late. Set
`image.time_offset` to the negative latency, the same value as for recording.

## Offline evaluation

`landfall query` replays a bag's images through the same localizer and decision. Its options:
- `--frames N` emulates requests of N frames.
- `--every` thins the images.
- `--skip-keyframes` leaves out the database's own images.
- `--set` changes a threshold, using the node parameter's name.

The scan check uses the bag's `bag.scan_topic` (default `/scan`) from the build configuration. It
writes one CSV row per request, with the pose's estimated covariance (`cov_xx`, `cov_xy`,
`cov_xyaw`, `cov_yy`, `cov_yyaw`, `cov_yawyaw`: m², m·rad, rad²; the node publishes its cover
without negative entries, never narrower), the last frame's reprojection noise (`noise_px`), how
close the request's best frame came to a pose (`closeness`) and whether the request ended early
(`stopped_early`: the camera stood still, the bag's odometry and extrinsics say).
`evaluate_poses --queries` scores those rows against a simulator's ground truth, and the covariance
too: the share of errors inside its 95 % region (about 95 % when it is honest) and their normalized
squared errors. `--errors` writes every scored pose with its error and covariance:

```bash
landfall query site.landfall.db --bag other_session_bag --config build.yaml \
  --every 10 --frames 3 --output results.csv
evaluate_poses --bag other_session_bag --world-to-map 8.015 0.023 0.105 --queries results.csv
evaluate_scan_check --bag other_session_bag --map site.yaml --world-to-map 8.015 0.023 0.105
```

## Accuracy so far (simulation, M4; re-run in M5 and M7)

These runs used the Gazebo depot drives from M2 (run 1 and run 2, about 9 minutes each, both
directions). Each run's images, one per second, were queried against the other run's database, with
the default thresholds and the LiDAR check. Success means within 0.25 m and 5°; wrong means more
than 0.5 m or 10° off. As in the node, a frame that finds nothing doesn't end a request: the next
image is tried until `query.timeout` (the robot drove; a still camera's request may end early since
V63). Run 1's 448 images, for example, made 440 single-frame
requests.

| Queries → database | Request | Success | AMBIGUOUS | NO_MATCH | REJECTED_CONSISTENCY | Wrong poses | Error of published poses (median / p95) |
|---|---|---|---|---|---|---|---|
| run 1 → run 2 | 1 frame | 434 / 440 (98.6 %) | 6 | 0 | 0 | 0 | 1.5 cm / 4.1 cm |
| run 1 → run 2 | 3 frames | 142 / 149 (95.3 %) | 6 | 1 | 0 | 0 | 1.3 cm / 3.5 cm |
| run 2 → run 1 | 1 frame | 425 / 431 (98.6 %) | 6 | 0 | 0 | 0 | 1.2 cm / 3.5 cm |
| run 2 → run 1 | 3 frames | 141 / 148 (95.3 %) | 6 | 1 | 0 | 0 | 1.1 cm / 2.4 cm |
| fixture (non-keyframe images) | 1 frame | 25 / 27 (92.6 %) | 0 | 2 | 0 | 0 | 1.4 cm / 4.3 cm |

(M7, with the scan alternatives check. Before it, in M4 and M5, the same requests succeeded as
often, but each single-frame direction published one wrong pose, see below.)

Re-run after the warehouse fixes (PLAN V56-V59, 2026-11-13; databases built from the two drives'
bags with scans and odometry), single-frame requests: run 1 → run 2, 438 of 444 (98.6 %), 6
`AMBIGUOUS`, no wrong pose, error 1.4 cm / 3.8 cm (median / p95); run 2 → run 1, 428 of 436
(98.2 %), 8 `AMBIGUOUS`, no wrong pose, 1.3 cm / 3.3 cm. These errors are measured in the map frame
the scan-matched databases realize, (8.030, 0.041, 0.105°) from the world, which differs by 2.3 cm
from the one fitted to AMCL's poses (8.015, 0.023, 0.105°, as used above); against that one the
medians are 2.8 cm and 2.6 cm.

The estimated covariance (PLAN V62, 2026-11-14), on single frames against the truth: in the depot
(875 poses, errors median 2.7-2.8 cm, p95 4.5-4.9 cm in the AMCL-fitted frame), 99.0 % of the
positions and 98.6 % of the yaws lay inside its 95 % region (99.9 % of the positions in the
databases' frame); in the warehouse (249 poses, errors median 3.1 cm, p90 8.0 cm, a map with
doubled walls), 96.4 % and 98.8 %. It said 2.7 / 2.5 cm and 3.6 / 2.8 cm (median long and short
axes) and 0.21° and 0.22°. The published cover without negative entries held 99.1 % and 98.9 % in
the depot and 96.8 % and 99.6 % in the warehouse, at 2.7 / 2.6 cm and 3.9 / 3.0 cm and 0.22° and
0.24°. Before the widening and the map's error, the refinement's own
covariance held only 4.5 % (23 % in the databases' frame) and 33 % of the positions. The floor
refinement moved the poses little in either simulation, whose extrinsics are exact: depot 98.7 and
98.6 % success (98.7 and 98.2 % free), warehouse 249 right instead of 247 (median 3.13 cm either
way). Of the 1,791 requests (904 in the warehouse, 887 in the depot), the refinement changed 6, 5
of them into a success; `free` reproduces V61 exactly (no request differs). In the kidnap
benchmark (M7's database, random placements, poses fused from three frames), 117 of 126 published
positions (92.9 %) lay inside the 95 % ellipse (published as estimated: the run came before the
cover); the 9 outside were 9 to 17 cm off, mostly at
places where V61's poses had been as far off, and AMCL ended 0.0 to 1.4 cm from the truth after
them (`docs/benchmark.md`).

The depot looks the same in its two halves when rotated 180° about the world origin. With vision
alone (M3), 19 to 20 frames per direction were ambiguous, and 1 of 156 three-frame requests
published the mirror pose, 27.8 m off. The LiDAR check rejects most mirror candidates, so far fewer
frames are ambiguous. Each direction still had one frame whose mirror pose passed every check of
that frame: the scan fit the map there, and the right place had failed. In M4 and M5 that was a
wrong single-frame pose; the 3-frame request containing it answered `REJECTED_CONSISTENCY`, as the
frames disagreed with odometry by about 27 m and 178°. Since M7 the scan alternatives check finds
that the scan fits the right place better, and the frame is `AMBIGUOUS`. A robot that stands still
gives no such odometry check (every frame finds the mirror place alike): the kidnap benchmark found
two such wrong poses before the scan alternatives check (`docs/benchmark.md`). Requests still use 3
frames by default.

The LiDAR check alone, at every scan of the two drives and of the fixture:

| Recording | Scans | True poses accepted | Wrong poses (0.5–5 m, up to 15° off) accepted |
|---|---|---|---|
| run 1 | 5,323 | 5,322 (100.0 %) | 0 of 106,460 |
| run 2 | 5,339 | 5,330 (99.8 %) | 0 of 106,780 |
| fixture | 143 | 143 (100 %) | 0 of 2,860 |

The fixture's misses are on the short leg of its L, which only three keyframes per direction cover.
Localization takes 49 to 51 ms per frame (median; p95 67 to 71 ms), LiDAR checks included, on the
development laptop (i7-13620H, 16 threads). The scan alternatives check adds about 18 ms: the same
requests took 31 to 32 ms before it (M5). In CPU time a frame takes about 0.4 s, 0.25 s of it the
alternatives search (run 2's images, one in ten, against run 1's database: 182 s of CPU time for
439 frames, 73 s with the search off; 2026-11-16).
