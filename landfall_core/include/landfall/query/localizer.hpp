// Copyright 2026 Ali Pahlevani
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef LANDFALL_QUERY_LOCALIZER_HPP_
#define LANDFALL_QUERY_LOCALIZER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "landfall/camera_model.hpp"
#include "landfall/features/matchers.hpp"
#include "landfall/geometry/gravity.hpp"
#include "landfall/geometry/pnp.hpp"
#include "landfall/grid/scan_matcher.hpp"
#include "landfall/grid/scan_verifier.hpp"
#include "landfall/interfaces/retrieval_index.hpp"
#include "landfall/query/clustering.hpp"
#include "landfall/query/decision.hpp"
#include "landfall/query/localization_map.hpp"
#include "landfall/query/sanity.hpp"
#include "landfall/util/thread_pool.hpp"

namespace landfall
{

/// `scan_check.mode`: whether poses must also fit the LiDAR scan (plan §7.12).
enum class ScanCheckMode : uint8_t {
  kRequired,  ///< no scan, no pose
  kOptional,  ///< checked when a scan is there, vision only otherwise
  kDisabled,  ///< vision only (camera-only robots, explicit opt-in)
};

/// Parses "required", "optional" or "disabled".
std::optional<ScanCheckMode> parseScanCheckMode(const std::string & name);

/// `lidar_first.mode` (plan §15, 1.1): whether each frame's scan is first searched over the whole
/// map. The place where it fits best goes to vision with the places retrieval found (`confirm`);
/// with `standalone`, a pose the scan alone tells apart also stands without vision. (Not "on" and
/// "off": ROS parameter files read those as booleans.)
enum class LidarFirstMode : uint8_t {
  kDisabled,    ///< 1.0: vision proposes, the LiDAR verifies
  kConfirm,     ///< the scan's best place is also a place for vision
  kStandalone,  ///< and a pose the scan tells apart stands by itself
};

/// Parses "disabled", "confirm" or "standalone".
std::optional<LidarFirstMode> parseLidarFirstMode(const std::string & name);
const char * toString(LidarFirstMode mode);

/// Where a frame's pose comes from.
enum class PoseSource : uint8_t {
  kVision,  ///< a place vision solved (also one the scan proposed)
  kLidar,   ///< the scan alone (lidar_first.mode standalone)
};

struct LocalizerParams
{
  int top_k = 10;  ///< keyframes retrieved per frame
  /// Retrieved keyframes form one place when they share this many landmarks ...
  int place_min_shared = 15;
  /// ... or their cameras are this close (plan §7.7).
  double place_max_distance = 2.0;
  double place_max_angle_deg = 45.0;
  RatioMatcherParams ratio;  ///< binary descriptors
  MutualNearestParams mnn;   ///< float descriptors
  PnpStrategy pnp = PnpStrategy::kUprightThenP3P;
  double pnp_threshold_px = 0.0;  ///< 0: 1 % of the image width
  int pnp_max_iterations = 10000;
  double pnp_success_prob = 0.9999;
  uint64_t seed = 42;
  /// `max_mean_reprojection_px` 0 means half the PnP threshold.
  SanityParams sanity;
  ClusterParams clustering;
  /// Ambiguity: a second valid cluster with S2 >= min_inliers and S2 / S1 at or above this. 0: any
  /// such competitor (with the LiDAR check, a far place that also fits the scan is a real one).
  double max_score_ratio = 0.0;
  ScanCheckMode scan_mode = ScanCheckMode::kRequired;
  ScanCheckParams scan;
  bool refine_with_scan = false;  ///< use the scan check's best pose of its search window
  /// The pose's last refinement (plan §7.8, V62): on the floor (x, y and yaw; the base's height
  /// and tilt held near the floor and gravity within the two deviations below), or free (6 DoF).
  bool refine_on_floor = true;
  double floor_height_std = 0.03;   ///< m
  double floor_tilt_std_deg = 1.0;  ///< deg
  /// A pose's covariance: its refinement's, widened by this factor (the inliers' landmarks share
  /// the map's errors, so they fix the pose less than their reprojection noise says), plus the
  /// map's own error (its keyframe poses and landmarks). Calibrated on the warehouse and depot
  /// simulations (V62).
  double vision_std_scale = 2.0;
  double map_std_xy = 0.025;     ///< m
  double map_std_yaw_deg = 0.2;  ///< deg
  int threads = 0;               ///< places solved in parallel; 0: hardware concurrency
  LidarFirstMode lidar_first = LidarFirstMode::kDisabled;
  /// lidar_first.mode standalone: a pose stands on the scan alone when it passes the scan check,
  /// every other place (beyond 1 m or 30 degrees) fits at least this much worse (scanFit) and no
  /// place within 1 m almost as well (a twin, as ScanUniqueness).
  double lidar_alone_margin = 0.10;
};

/// One query image with what the robot knew at its stamp.
/// The localization's pose at a frame's stamp, given to the background checks of the kidnap watchdog
/// and the extrinsics monitor (plan §7.20). A frame whose pose agrees with it, within both limits,
/// and has at least sanity.min_inliers inliers skips the search for other places the scan fits
/// (scan_check.check_alternatives): the localization already confirms the place, and the search is
/// most of a frame's CPU time. Poses with fewer inliers stand only where that search shows the
/// scan unique, so they still run it. Requests that may publish never get a prior.
struct LocalizationPrior
{
  Pose2 pose;
  double max_translation = 1.0;    ///< m
  double max_rotation_deg = 20.0;  ///< deg
};

struct QueryFrame
{
  int64_t stamp_ns = 0;
  cv::Mat image;                     ///< 8-bit gray or BGR; unused when `features` is set
  std::optional<Features> features;  ///< precomputed features (tests, replays)
  CameraModel camera;
  Pose3 T_base_cam = Pose3::Identity();  ///< extrinsics at the stamp (TF)
  GravityEstimate gravity;
  /// LiDAR scan taken near the image, its laser pose expressed in the base frame *at the image
  /// stamp* (the odometry between the two stamps folded in).
  std::optional<PlanarScan> scan;
  std::optional<LocalizationPrior> localization;  ///< background checks only
};

/// A pose candidate from one place (group of retrieved keyframes).
struct Hypothesis
{
  std::vector<int64_t> keyframe_ids;  ///< the place, best retrieval rank first
  int correspondences = 0;            ///< 2D-3D matches after deduplication
  // The small fields stay together, so that T_map_cam keeps its alignment without padding.
  Stage stage = Stage::kRetrieved;
  bool solved = false;
  PnpMethod method = PnpMethod::kP3P;
  bool scan_checked = false;  ///< `scan` holds the LiDAR check's result
  std::string rejection;      ///< why it stopped; empty for a valid hypothesis
  /// How close it came to a valid pose (V63): 1 for a valid hypothesis. Without a pose (fewer
  /// matches or inliers than the inlier floor), the sanity checks' closeness of the best pose its
  /// matches gave (inliers against the floor, height, tilt, free floor: chance matches leave
  /// chance inliers but seldom a pose on the floor), or its matches against the floor below 6 of
  /// them. Else the sanity check's, or the LiDAR check's; 0 where the inliers fix no pose.
  double closeness = 0.0;
  /// Share of the inliers matched in keyframes whose scan fitted a second place within 1 m (the
  /// build's kFlagScanAmbiguous): their landmarks are as uncertain along it.
  double twin_support = 0.0;
  Pose3 T_map_cam = Pose3::Identity();
  SanityResult sanity;   ///< metrics; valid when solved
  ScanCheckResult scan;  ///< valid when scan_checked
  /// Base pose: the floor refinement's (LocalizerParams::refine_on_floor) or the free PnP
  /// solution's, replaced by the scan check's best if scan_check.refine_pose.
  Pose2 pose;
  /// Of `pose` (x, y, yaw): the refinement's, from the inliers' geometry and reprojection noise,
  /// plus the map's own error (LocalizerParams::map_std_xy, map_std_yaw_deg). Still the vision
  /// pose's when scan_check.refine_pose replaces it: the scan's best pose has none of its own.
  Mat3 covariance = Mat3::Zero();
  double noise_px = 0.0;  ///< reprojection noise of the inliers, estimated at the pose
  std::vector<Vec2> inlier_pixels;
  std::vector<Vec2> outlier_pixels;
  int cluster = -1;  ///< index into FrameResult::clusters for valid hypotheses
};

/// What the LiDAR scan tells apart at the winning pose (scan_check.check_alternatives): the
/// relocalizer's acceptance depends on it (plan §7.12).
struct ScanUniqueness
{
  bool measured = false;
  /// scanFit at the pose less at the best place beyond 1 m or 30 degrees (bestAlternative); 1
  /// without such a place.
  double alternative_gap = 1.0;
  /// The test within 1 m ran: it decides only for poses with fewer than sanity.min_inliers inliers.
  bool twin_checked = false;
  /// Within 1 m (matchScan's window): the scan fits best at least 15 cm from the pose, or a second
  /// place at least 15 cm from the pose fits within 1 nat of the best. Along that direction the
  /// scan can't vouch for the pose.
  bool twin = false;
  double twin_distance = 0.0;  ///< m from the pose to the other fit (0 without one)
  /// How much worse the other fit is than the pose's (negative: better), in matchScan's nats.
  double twin_nats = 0.0;
  /// alternative_gap >= scan_check.unique_margin, and the twin test ran and found none.
  bool unique = false;
};

/// The twin test of ScanUniqueness on a scan matched within `window` (ScanMatchParams) of `pose`:
/// sets `twin`, `twin_distance` and `twin_nats`. Another fit of the scan counts only from
/// window.alternative_distance (15 cm) away: a closer one is the pose's own place, the pose that
/// close either way.
void findScanTwin(
  const ScanMatch & match, const Pose2 & pose, const ScanMatchParams & window,
  ScanUniqueness & uniqueness);

struct FrameTimings
{
  double features_s = 0.0;
  double retrieval_s = 0.0;
  double lidar_s = 0.0;  ///< the scan's search over the map (lidar_first.mode)
  double solve_s = 0.0;  ///< matching, PnP and checks of every place
  double total_s = 0.0;
};

/// What the scan found by itself (lidar_first.mode confirm or standalone).
struct LidarResult
{
  Pose2 pose;             ///< the best place's pose (the scan check's best within its window)
  ScanCheckResult check;  ///< at that place
  /// lidar_first.mode standalone, when vision gave no pose: what the scan tells apart at its best
  /// place.
  ScanUniqueness uniqueness;
  /// Why the search didn't run: a background check whose localization the scan fits.
  std::string skipped;
  /// Why the scan's place gave no pose: vision found the frame ambiguous, or (standalone) why the
  /// scan alone didn't stand.
  std::string rejection;
  int place_keyframes = 0;       ///< keyframes near the best place given to vision as a place
  bool searched = false;         ///< the search over the map ran
  bool found = false;            ///< it found a best place; `check` holds its scan check
  bool place_retrieved = false;  ///< no place given: retrieval already found that place
  bool agrees = false;           ///< the frame's pose came from vision, at the scan's best place
  bool accepted = false;         ///< the frame's pose is the scan's alone
};

struct FrameResult
{
  int num_features = 0;
  std::vector<RetrievalCandidate> retrieved;
  std::vector<Hypothesis> hypotheses;  ///< best first: deeper stage, then more inliers
  std::vector<PoseCluster> clusters;   ///< of the valid hypotheses, best first
  AmbiguityResult ambiguity;
  /// Valid hypotheses passed the scan check (else sanity only: no scan in optional mode, or
  /// disabled).
  bool scan_checked = false;
  Stage deepest_stage = Stage::kRetrieved;
  /// Base pose of the best valid cluster (also set when ambiguous, for diagnostics). Unset when the
  /// cluster has fewer than sanity.min_inliers inliers and the scan doesn't tell its pose apart:
  /// it is refused (its hypothesis says why), as is `best`.
  std::optional<Pose2> pose;
  Mat3 covariance = Mat3::Zero();  ///< of `pose`, when set (its hypothesis')
  /// Where the scan fits better than at that pose (scan_check.check_alternatives): the place
  /// vision found is then one of two that look alike, and the frame is ambiguous.
  std::optional<ScanAlternative> scan_alternative;
  /// What the scan tells apart at the best valid cluster's pose (also when it is then refused).
  ScanUniqueness uniqueness;
  /// Ambiguous because the pose rests on landmarks of keyframes whose scans fitted a second place
  /// within 1 m (scan_check.max_twin_support).
  bool twin_ambiguous = false;
  /// The search for other places the scan fits was skipped: a pose with at least
  /// sanity.min_inliers inliers that the localization prior confirms.
  bool alternatives_skipped = false;
  PoseSource pose_source = PoseSource::kVision;  ///< of `pose`, when set
  int best = -1;  ///< index of the winning hypothesis, -1 without a valid one
  /// How close the frame came to a pose (V63): the best of its hypotheses' closeness, 1 when it has
  /// a pose (or is ambiguous: places passed every check), 0 without any place. A weak winner the
  /// scan doesn't tell apart counts by the better of its inliers against sanity.min_inliers and its
  /// scan gap against scan_check.unique_margin (0 for a twin, or when the scan isn't checked).
  /// With lidar_first.mode standalone, also the scan's own gap against lidar_first.alone_margin.
  double closeness = 0.0;
  LidarResult lidar;
  FrameTimings timings;
};

/// Scores of a request (RelocalizationScores), worst across its frames: over each frame's winning
/// hypothesis, or its best solved one when it has none, the fewest inliers, the lowest inlier
/// ratio, coverage and scan hit ratio, and the largest reprojection, height and tilt errors, scan
/// violation ratio and ambiguity ratio.
struct ScoreSummary
{
  bool any = false;  ///< false when no frame solved a pose (the pose scores are then 0)
  int num_inliers = 0;
  double inlier_ratio = 0.0;
  double mean_reprojection_px = 0.0;
  double height_error_m = 0.0;
  double tilt_error_deg = 0.0;
  double inlier_coverage = 0.0;
  double ambiguity_ratio = 0.0;
  bool scan = false;  ///< a scan score exists
  double scan_hit_ratio = 0.0;
  double scan_violation_ratio = 0.0;
  bool alternative_gap_measured = false;  ///< a frame with a pose measured its scan gap
  double scan_alternative_gap = 0.0;      ///< the smallest such gap (ScanUniqueness)
};

ScoreSummary summarizeScores(const std::vector<FrameResult> & frames);

/// Single-frame relocalization against a map database (plan §7.7-7.12): retrieve the top-k
/// keyframes, group them into places, match each place 2D-3D, solve the pose (upright LO-RANSAC with
/// P3P fallback), run the sanity checks and the LiDAR scan check, then cluster the poses that passed
/// and test for ambiguity, so a look-alike place that fails LiDAR is no competitor. Not reentrant:
/// one localize() at a time per instance.
class Localizer
{
public:
  Localizer(std::shared_ptr<const LocalizationMap> map, const LocalizerParams & params);

  const LocalizationMap & map() const { return *map_; }
  const LocalizerParams & params() const { return params_; }
  /// Thresholds can change between frames; the thread count is fixed at construction.
  void setParams(const LocalizerParams & params);

  /// Throws std::invalid_argument for an empty image without features.
  FrameResult localize(const QueryFrame & frame);

private:
  struct Place
  {
    std::vector<int64_t> keyframe_ids;
  };
  std::vector<Place> groupPlaces(const std::vector<RetrievalCandidate> & retrieved) const;
  /// The keyframes whose cameras saw what a camera at `T_map_cam` sees: within the place limits
  /// (place_max_distance, place_max_angle_deg), the nearest 10.
  Place placeNear(const Pose3 & T_map_cam) const;
  /// The scan's own pose (lidar_first.mode standalone): taken when no visual pose stands and the scan
  /// tells its best place apart by lidar_first.alone_margin.
  void standOnScan(const ProjectedScan & scan, FrameResult & result);
  /// `scan` is the projected scan when the scan check applies, nullptr without one.
  Hypothesis solvePlace(
    const Place & place, const QueryFrame & frame, const Features & features, bool check_scan,
    const ProjectedScan * scan) const;
  /// What the scan tells apart at the winner's pose, given the best place beyond 1 m; the test
  /// within 1 m only with `near` (about 40 ms).
  ScanUniqueness measureUniqueness(
    const ProjectedScan & scan, const Hypothesis & winner, const ScanAlternative & alternative,
    bool near) const;

  std::shared_ptr<const LocalizationMap> map_;
  LocalizerParams params_;
  std::unique_ptr<IMatcher> matcher_;
  std::unique_ptr<ScanVerifier> verifier_;
  ThreadPool pool_;
};

}  // namespace landfall

#endif  // LANDFALL_QUERY_LOCALIZER_HPP_
