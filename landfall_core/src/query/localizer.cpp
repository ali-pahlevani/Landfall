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

#include "landfall/query/localizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <numeric>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "landfall/geometry/floor_refinement.hpp"
#include "landfall/grid/scan_matcher.hpp"
#include "landfall/util/closeness.hpp"

namespace landfall
{

namespace
{

class Stopwatch
{
public:
  double lap()
  {
    const auto now = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(now - last_).count();
    last_ = now;
    return seconds;
  }

private:
  std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
};

std::unique_ptr<IMatcher> makeMatcher(DescriptorType type, const LocalizerParams & params)
{
  if (type == DescriptorType::kBinary) {
    return std::make_unique<RatioMatcher>(params.ratio);
  }
  return std::make_unique<MutualNearestMatcher>(params.mnn);
}

cv::Mat toGray(const cv::Mat & image)
{
  if (image.channels() == 1) {
    return image;
  }
  cv::Mat gray;
  cv::cvtColor(image, gray, image.channels() == 4 ? cv::COLOR_BGRA2GRAY : cv::COLOR_BGR2GRAY);
  return gray;
}

int find(std::vector<int> & parent, int i)
{
  while (parent[i] != i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}

double toRad(double degrees) { return degrees * M_PI / 180.0; }

// A second fit of the scan within this many nats of the best can't be told apart from it: the
// build flags its keyframes with the same test (kAmbiguityNats in map_builder.cpp).
constexpr double kTwinNats = 1.0;

// The place the scan proposes to vision (LiDAR first): the keyframes nearest its camera pose.
constexpr std::size_t kLidarPlaceKeyframes = 10;

}  // namespace

std::optional<ScanCheckMode> parseScanCheckMode(const std::string & name)
{
  if (name == "required") {
    return ScanCheckMode::kRequired;
  }
  if (name == "optional") {
    return ScanCheckMode::kOptional;
  }
  if (name == "disabled") {
    return ScanCheckMode::kDisabled;
  }
  return std::nullopt;
}

std::optional<LidarFirstMode> parseLidarFirstMode(const std::string & name)
{
  if (name == "disabled") {
    return LidarFirstMode::kDisabled;
  }
  if (name == "confirm") {
    return LidarFirstMode::kConfirm;
  }
  if (name == "standalone") {
    return LidarFirstMode::kStandalone;
  }
  return std::nullopt;
}

const char * toString(LidarFirstMode mode)
{
  switch (mode) {
    case LidarFirstMode::kDisabled:
      return "disabled";
    case LidarFirstMode::kConfirm:
      return "confirm";
    case LidarFirstMode::kStandalone:
      return "standalone";
  }
  return "disabled";
}

Localizer::Localizer(std::shared_ptr<const LocalizationMap> map, const LocalizerParams & params)
: map_(std::move(map)), params_(params), pool_(params.threads)
{
  if (!map_) {
    throw std::invalid_argument("Localizer: no map");
  }
  matcher_ = makeMatcher(map_->descriptorType(), params_);
  verifier_ = std::make_unique<ScanVerifier>(map_->fieldPtr(), params_.scan);
}

void Localizer::setParams(const LocalizerParams & params)
{
  params_ = params;
  matcher_ = makeMatcher(map_->descriptorType(), params_);
  verifier_ = std::make_unique<ScanVerifier>(map_->fieldPtr(), params_.scan);
}

std::vector<Localizer::Place> Localizer::groupPlaces(
  const std::vector<RetrievalCandidate> & retrieved) const
{
  const int n = static_cast<int>(retrieved.size());
  std::vector<int> parent(static_cast<std::size_t>(n));
  std::iota(parent.begin(), parent.end(), 0);
  const double min_cos = std::cos(toRad(params_.place_max_angle_deg));
  for (int a = 0; a < n; ++a) {
    const MapKeyframe * ka = map_->keyframe(retrieved[a].id);
    for (int b = a + 1; b < n; ++b) {
      const MapKeyframe * kb = map_->keyframe(retrieved[b].id);
      if (ka == nullptr || kb == nullptr) {
        continue;
      }
      bool same_place = map_->covisibility(ka->id, kb->id) >= params_.place_min_shared;
      if (!same_place) {
        const double distance = (ka->T_map_cam.translation() - kb->T_map_cam.translation()).norm();
        const double cos_angle = ka->T_map_cam.linear().col(2).dot(kb->T_map_cam.linear().col(2));
        same_place = distance <= params_.place_max_distance && cos_angle >= min_cos;
      }
      if (same_place) {
        // The better-ranked root wins, so a place is ordered by its best rank.
        const int ra = find(parent, a);
        const int rb = find(parent, b);
        parent[std::max(ra, rb)] = std::min(ra, rb);
      }
    }
  }
  std::map<int, std::size_t> place_of_root;
  std::vector<Place> places;
  for (int i = 0; i < n; ++i) {
    const int root = find(parent, i);
    auto it = place_of_root.find(root);
    if (it == place_of_root.end()) {
      it = place_of_root.emplace(root, places.size()).first;
      places.emplace_back();
    }
    places[it->second].keyframe_ids.push_back(retrieved[i].id);
  }
  return places;
}

Localizer::Place Localizer::placeNear(const Pose3 & T_map_cam) const
{
  const double min_cos = std::cos(toRad(params_.place_max_angle_deg));
  const Vec3 center = T_map_cam.translation();
  const Vec3 axis = T_map_cam.linear().col(2);
  std::vector<std::pair<double, int64_t>> near;  // distance (1 m per radian of angle), id
  for (const MapKeyframe & k : map_->keyframes()) {
    const double distance = (k.T_map_cam.translation() - center).norm();
    const double cos_angle = std::clamp(k.T_map_cam.linear().col(2).dot(axis), -1.0, 1.0);
    if (distance <= params_.place_max_distance && cos_angle >= min_cos) {
      near.emplace_back(distance + std::acos(cos_angle), k.id);
    }
  }
  std::sort(near.begin(), near.end());
  Place place;
  for (std::size_t i = 0; i < near.size() && i < kLidarPlaceKeyframes; ++i) {
    place.keyframe_ids.push_back(near[i].second);
  }
  return place;
}

Hypothesis Localizer::solvePlace(
  const Place & place, const QueryFrame & frame, const Features & features, bool check_scan,
  const ProjectedScan * scan) const
{
  Hypothesis h;
  h.keyframe_ids = place.keyframe_ids;

  // Best database match of every query feature, then one query feature per landmark; each keeps
  // the keyframe it matched in.
  struct Candidate
  {
    int64_t landmark = -1;
    float distance = 0.0F;
    int64_t keyframe = -1;
  };
  std::map<int, Candidate> by_query;
  for (const int64_t id : place.keyframe_ids) {
    const auto stored = map_->features(id);
    for (const Match & m : matcher_->match(features, stored->features)) {
      const int64_t landmark = stored->landmarks[static_cast<std::size_t>(m.train)];
      if (landmark < 0 || map_->landmark(landmark) == nullptr) {
        continue;
      }
      auto [it, inserted] = by_query.try_emplace(m.query, Candidate{landmark, m.distance, id});
      if (
        !inserted && (m.distance < it->second.distance ||
                      (m.distance == it->second.distance && landmark < it->second.landmark))) {
        it->second = {landmark, m.distance, id};
      }
    }
  }
  struct Pick
  {
    int query = 0;
    float distance = 0.0F;
    int64_t keyframe = -1;
  };
  std::map<int64_t, Pick> by_landmark;
  for (const auto & [query, c] : by_query) {
    auto [it, inserted] = by_landmark.try_emplace(c.landmark, Pick{query, c.distance, c.keyframe});
    if (!inserted && c.distance < it->second.distance) {
      it->second = {query, c.distance, c.keyframe};
    }
  }
  struct Pair
  {
    int query = 0;
    int64_t landmark = -1;
    int64_t keyframe = -1;
  };
  std::vector<Pair> pairs;  // by query feature (one landmark each)
  pairs.reserve(by_landmark.size());
  for (const auto & [landmark, pick] : by_landmark) {
    pairs.push_back({pick.query, landmark, pick.keyframe});
  }
  std::sort(
    pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) { return a.query < b.query; });

  Correspondences correspondences;
  std::vector<Vec2> pixels;
  std::vector<char> from_flagged;  // matched in a keyframe whose scan had a twin
  for (const Pair & pair : pairs) {
    const Keypoint & k = features.keypoints[static_cast<std::size_t>(pair.query)];
    const Vec2 pixel(k.x, k.y);
    Vec2 normalized;
    if (!frame.camera.undistort(pixel, &normalized)) {
      continue;
    }
    correspondences.normalized.push_back(normalized);
    correspondences.points.push_back(*map_->landmark(pair.landmark));
    pixels.push_back(pixel);
    const MapKeyframe * keyframe = map_->keyframe(pair.keyframe);
    from_flagged.push_back(
      keyframe != nullptr && (keyframe->flags & db::KeyframeRecord::kFlagScanAmbiguous) != 0 ? 1
                                                                                             : 0);
  }
  h.correspondences = static_cast<int>(pixels.size());
  // A pose with fewer than sanity.min_inliers inliers may still stand where the scan tells it
  // apart (localize() decides): every check here takes the lower floor.
  const int min_inliers = std::min(params_.sanity.min_inliers_unique, params_.sanity.min_inliers);
  // Too few matches for a pose. With a handful, one is solved all the same, only to tell how near
  // the place came (closeness, V63): matches by chance leave chance inliers, but rarely a pose that
  // stands on the floor.
  constexpr int kMatchesToMeasure = 6;
  const bool too_few_matches = h.correspondences < min_inliers;
  if (h.correspondences < kMatchesToMeasure) {
    std::ostringstream reason;
    reason << h.correspondences << " 2D-3D matches < " << min_inliers;
    h.rejection = reason.str();
    h.closeness = closenessAtLeast(h.correspondences, min_inliers);
    return h;
  }

  PnpOptions options;
  options.threshold_px =
    params_.pnp_threshold_px > 0.0 ? params_.pnp_threshold_px : 0.01 * frame.camera.width();
  options.focal_px = frame.camera.focal();
  options.max_iterations = params_.pnp_max_iterations;
  options.success_prob = params_.pnp_success_prob;
  options.seed = params_.seed;
  SanityParams sanity = params_.sanity;
  sanity.min_inliers = min_inliers;
  if (sanity.max_mean_reprojection_px <= 0.0) {
    sanity.max_mean_reprojection_px = 0.5 * options.threshold_px;
  }
  const Vec3 gravity_cam = frame.T_base_cam.linear().transpose() * frame.gravity.gravity_base;
  const auto solution =
    solvePnp(params_.pnp, correspondences, gravity_cam.normalized(), options, min_inliers);
  const int inliers = solution ? static_cast<int>(solution->inliers.size()) : 0;
  if (too_few_matches || !solution || inliers < min_inliers) {
    std::ostringstream reason;
    if (too_few_matches) {
      reason << h.correspondences << " 2D-3D matches < " << min_inliers;
    } else {
      reason << "pose with " << inliers << " inliers < " << min_inliers;
    }
    h.rejection = reason.str();
    if (solution) {
      // As near as its pose came through the sanity checks: its inliers against the floor, and
      // its height, tilt and place, which a pose from chance matches seldom gets right.
      SanityInput input;
      input.T_map_cam = solution->T_cam_map.inverse();
      input.T_base_cam = frame.T_base_cam;
      input.gravity = frame.gravity;
      input.num_correspondences = h.correspondences;
      for (const int i : solution->inliers) {
        input.inlier_pixels.push_back(pixels[static_cast<std::size_t>(i)]);
      }
      input.mean_reprojection_px = solution->mean_reprojection_px;
      input.image_size = cv::Size(frame.camera.width(), frame.camera.height());
      h.closeness = checkSanity(input, sanity, &map_->field()).closeness;
    }
    return h;
  }
  h.solved = true;
  h.stage = Stage::kSolved;
  h.method = solution->method;
  h.T_map_cam = solution->T_cam_map.inverse();
  std::vector<char> is_inlier(pixels.size(), 0);
  int flagged_inliers = 0;
  for (const int i : solution->inliers) {
    is_inlier[static_cast<std::size_t>(i)] = 1;
    flagged_inliers += from_flagged[static_cast<std::size_t>(i)];
  }
  h.twin_support = static_cast<double>(flagged_inliers) / static_cast<double>(inliers);
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    (is_inlier[i] != 0 ? h.inlier_pixels : h.outlier_pixels).push_back(pixels[i]);
  }

  // The pose's last refinement (plan §7.8): on the floor, the base's height and tilt held near
  // what the floor and gravity say (on a ramp only its tilt: the floor's height there isn't
  // known). Free, the covariance is taken at the PnP solution. The sanity check still measures the
  // height and tilt of the free solution.
  FloorPrior prior;
  prior.T_base_cam = frame.T_base_cam;
  prior.gravity_base = frame.gravity.gravity_base;
  FloorRefinementOptions refinement;
  refinement.focal_px = options.focal_px;
  refinement.threshold_px = options.threshold_px;
  if (params_.refine_on_floor) {
    prior.height_std = frame.gravity.on_ramp ? 0.0 : params_.floor_height_std;
    prior.tilt_std = toRad(params_.floor_tilt_std_deg);
  } else {
    refinement.max_iterations = 0;
  }
  const FloorRefinement refined = refineOnFloor(
    correspondences.normalized, correspondences.points, solution->inliers,
    h.T_map_cam * frame.T_base_cam.inverse(), prior, refinement);
  if (!refined.valid) {
    h.rejection = "the inliers fix no pose (their geometry is degenerate)";
    return h;
  }
  const double map_std_yaw = toRad(params_.map_std_yaw_deg);
  h.covariance = params_.vision_std_scale * params_.vision_std_scale * refined.covariance;
  h.covariance.diagonal() += Vec3(
    params_.map_std_xy * params_.map_std_xy, params_.map_std_xy * params_.map_std_xy,
    map_std_yaw * map_std_yaw);
  h.noise_px = refined.noise_px;

  SanityInput input;
  input.T_map_cam = h.T_map_cam;
  input.T_base_cam = frame.T_base_cam;
  input.pose = refined.pose;
  input.gravity = frame.gravity;
  input.num_correspondences = h.correspondences;
  input.inlier_pixels = h.inlier_pixels;
  input.mean_reprojection_px = solution->mean_reprojection_px;
  input.image_size = cv::Size(frame.camera.width(), frame.camera.height());
  h.sanity = checkSanity(input, sanity, &map_->field());
  h.pose = h.sanity.pose;
  if (!h.sanity.passed) {
    h.rejection = h.sanity.reason;
    h.closeness = h.sanity.closeness;
    return h;
  }
  h.stage = Stage::kSanityPassed;
  if (!check_scan) {
    h.closeness = 1.0;
    return h;
  }
  // Vision proposes, LiDAR verifies.
  h.scan_checked = true;
  if (scan == nullptr) {
    h.rejection = "no LiDAR scan for this image";
    h.closeness = 1.0;  // the next image may come with one
    return h;
  }
  h.scan = verifier_->verify(*scan, h.sanity.pose);
  if (!h.scan.passed) {
    h.rejection = "scan check: " + h.scan.reason;
    h.closeness = h.scan.closeness;
    return h;
  }
  h.stage = Stage::kScanPassed;
  h.closeness = 1.0;
  if (params_.refine_with_scan) {
    h.pose = h.scan.best_pose;
  }
  return h;
}

ScanUniqueness Localizer::measureUniqueness(
  const ProjectedScan & scan, const Hypothesis & winner, const ScanAlternative & alternative,
  bool near) const
{
  ScanUniqueness u;
  u.measured = true;
  if (alternative.found) {
    u.alternative_gap = scanFit(winner.scan.score) - scanFit(alternative.score);
  }
  if (!near) {
    return u;
  }
  u.twin_checked = true;
  // Within 1 m, the window the build matches its keyframes' scans in (ScanMatchParams).
  const ScanMatchParams window;
  const Pose2 & pose = winner.scan.best_pose;
  findScanTwin(matchScan(map_->field(), scan.endpoints, pose, window), pose, window, u);
  u.unique = u.alternative_gap >= params_.scan.unique_margin && !u.twin;
  return u;
}

void findScanTwin(
  const ScanMatch & match, const Pose2 & pose, const ScanMatchParams & window,
  ScanUniqueness & uniqueness)
{
  if (!match.valid) {
    // The best fit on the window's edge: the scan may fit as well beyond it (a corridor).
    uniqueness.twin = true;
    uniqueness.twin_distance = window.search_xy;
  } else if (translationDistance(match.pose, pose) >= window.alternative_distance) {
    // The scan fits best elsewhere nearby.
    uniqueness.twin = true;
    uniqueness.twin_distance = translationDistance(match.pose, pose);
    uniqueness.twin_nats = -match.guess_nats;
  } else if (match.alternative) {
    // The second fit is at least alternative_distance from the best one, but may be closer to the
    // pose, between them: then it is no other place than the pose's own.
    uniqueness.twin_distance = translationDistance(*match.alternative, pose);
    uniqueness.twin_nats = match.alternative_nats;
    uniqueness.twin =
      match.alternative_nats < kTwinNats && uniqueness.twin_distance >= window.alternative_distance;
  }
}

void Localizer::standOnScan(const ProjectedScan & scan, FrameResult & result)
{
  LidarResult & lidar = result.lidar;
  ScanUniqueness & u = lidar.uniqueness;
  u.measured = true;
  const ScanAlternative alternative = verifier_->bestAlternative(scan, lidar.pose, &pool_);
  if (alternative.found) {
    u.alternative_gap = scanFit(lidar.check.score) - scanFit(alternative.score);
  }
  // Within 1 m, the window the build matches its keyframes' scans in (ScanMatchParams): along a
  // corridor the scan fits a stretch of it alike.
  u.twin_checked = true;
  const ScanMatchParams window;
  const ScanMatch match = matchScan(map_->field(), scan.endpoints, lidar.pose, window);
  findScanTwin(match, lidar.pose, window, u);
  u.unique = u.alternative_gap >= params_.lidar_alone_margin && !u.twin;
  std::ostringstream reason;
  if (u.twin) {
    reason << "the scan alone: it fits a place " << u.twin_distance << " m away almost as well";
  } else if (!u.unique) {
    reason << "the scan alone: it fits another place only " << u.alternative_gap
           << " worse (lidar_first.alone_margin " << params_.lidar_alone_margin << ")";
    // Another frame's scan, from elsewhere, may tell the place apart.
    result.closeness =
      std::max(result.closeness, closenessAtLeast(u.alternative_gap, params_.lidar_alone_margin));
  } else if (
    params_.sanity.require_free_space &&
    map_->field().classify(match.pose.x, match.pose.y) != LikelihoodField::Cell::kFree) {
    reason << "the scan alone: its pose is not on a known free cell";
  }
  lidar.rejection = reason.str();
  if (!lidar.rejection.empty()) {
    return;
  }
  lidar.accepted = true;
  result.pose = match.pose;
  // The match's covariance (the scan's geometry and the fit's spread over its window) plus the
  // map's own error.
  const double map_std_yaw = toRad(params_.map_std_yaw_deg);
  result.covariance = match.covariance;
  result.covariance.diagonal() += Vec3(
    params_.map_std_xy * params_.map_std_xy, params_.map_std_xy * params_.map_std_xy,
    map_std_yaw * map_std_yaw);
  result.pose_source = PoseSource::kLidar;
  result.closeness = 1.0;
  result.deepest_stage = std::max(result.deepest_stage, Stage::kScanPassed);
}

FrameResult Localizer::localize(const QueryFrame & frame)
{
  Stopwatch watch;
  Stopwatch total;
  FrameResult result;
  cv::Mat gray;
  Features extracted;
  if (!frame.features) {
    if (frame.image.empty()) {
      throw std::invalid_argument("Localizer: empty query image");
    }
    gray = toGray(frame.image);
    extracted = map_->localFeatures().extract(gray, {&frame.camera, frame.T_base_cam});
  }
  const Features & features = frame.features ? *frame.features : extracted;
  result.num_features = static_cast<int>(features.keypoints.size());
  result.timings.features_s = watch.lap();

  // Learned global descriptors take the image in color; the bag of words only the features.
  const GlobalDescriptor global =
    map_->globalDescriptor().compute(frame.image.empty() ? gray : frame.image, &features);
  result.retrieved = map_->retrievalIndex().search(global, params_.top_k);
  std::vector<Place> places = groupPlaces(result.retrieved);
  result.timings.retrieval_s = watch.lap();

  // The scan check applies when required, or when optional and a scan came with the image.
  const bool check_scan = params_.scan_mode == ScanCheckMode::kRequired ||
                          (params_.scan_mode == ScanCheckMode::kOptional && frame.scan);
  std::optional<ProjectedScan> projected;
  if (check_scan && frame.scan) {
    projected = verifier_->project(*frame.scan, frame.gravity.gravity_base);
  }
  result.scan_checked = check_scan;
  const Stage valid_stage = check_scan ? Stage::kScanPassed : Stage::kSanityPassed;

  // LiDAR first (plan §15): the scan searched over the whole map before vision. Its best place, if
  // the scan check passes there, is a place for vision too: retrieval may have missed it.
  const bool lidar_first =
    params_.lidar_first != LidarFirstMode::kDisabled && projected.has_value();
  if (lidar_first) {
    LidarResult & lidar = result.lidar;
    bool search = true;
    if (frame.localization) {
      // A background check (the kidnap watchdog's, the extrinsics monitor's): where the scan fits
      // the localization's pose, nothing calls for the search, most of a frame's CPU time.
      if (verifier_->verify(*projected, frame.localization->pose).passed) {
        search = false;
        lidar.skipped = "the scan fits the localization's pose";
      }
    }
    if (search && static_cast<int>(projected->endpoints.size()) >= params_.scan.min_valid_beams) {
      lidar.searched = true;
      const ScanAlternative best = verifier_->bestPlace(*projected, &pool_);
      if (best.found) {
        lidar.found = true;
        lidar.check = verifier_->verify(*projected, best.pose);
        lidar.pose = lidar.check.best_pose;
      }
      if (lidar.found && lidar.check.passed) {
        Place near = placeNear(toPose3(lidar.pose) * frame.T_base_cam);
        for (const Place & retrieved : places) {
          std::size_t shared = 0;
          for (const int64_t id : near.keyframe_ids) {
            shared += std::count(retrieved.keyframe_ids.begin(), retrieved.keyframe_ids.end(), id);
          }
          if (!near.keyframe_ids.empty() && 2 * shared >= near.keyframe_ids.size()) {
            lidar.place_retrieved = true;
            break;
          }
        }
        if (!near.keyframe_ids.empty() && !lidar.place_retrieved) {
          lidar.place_keyframes = static_cast<int>(near.keyframe_ids.size());
          places.push_back(std::move(near));
        }
      }
    } else if (search) {
      lidar.skipped = "only " + std::to_string(projected->endpoints.size()) + " valid beams";
    }
    result.timings.lidar_s = watch.lap();
  }

  std::vector<Hypothesis> hypotheses(places.size());
  pool_.parallelFor(places.size(), [&](std::size_t i) {
    hypotheses[i] =
      solvePlace(places[i], frame, features, check_scan, projected ? &*projected : nullptr);
  });
  // Best first: deeper stage, more inliers, more matches, better retrieval rank.
  std::vector<std::size_t> order(hypotheses.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&hypotheses](std::size_t a, std::size_t b) {
    const Hypothesis & x = hypotheses[a];
    const Hypothesis & y = hypotheses[b];
    if (x.stage != y.stage) {
      return x.stage > y.stage;
    }
    if (x.sanity.num_inliers != y.sanity.num_inliers) {
      return x.sanity.num_inliers > y.sanity.num_inliers;
    }
    return x.correspondences > y.correspondences;
  });
  for (const std::size_t i : order) {
    result.hypotheses.push_back(std::move(hypotheses[i]));
    result.deepest_stage = std::max(result.deepest_stage, result.hypotheses.back().stage);
  }

  std::vector<int> valid;
  std::vector<Pose2> poses;
  std::vector<double> scores;
  for (int i = 0; i < static_cast<int>(result.hypotheses.size()); ++i) {
    const Hypothesis & h = result.hypotheses[static_cast<std::size_t>(i)];
    if (h.stage == valid_stage) {
      valid.push_back(i);
      poses.push_back(h.pose);
      scores.push_back(h.sanity.num_inliers);
    }
  }
  result.clusters = clusterPoses(poses, scores, params_.clustering);
  for (std::size_t c = 0; c < result.clusters.size(); ++c) {
    for (int & member : result.clusters[c].members) {
      member = valid[static_cast<std::size_t>(member)];
      result.hypotheses[static_cast<std::size_t>(member)].cluster = static_cast<int>(c);
    }
  }
  // A weak winner (fewer than sanity.min_inliers inliers) has no margin to spare: any other valid
  // place competes. A strong one keeps the plan's rule (a runner-up from min_inliers on).
  const int strong = params_.sanity.min_inliers;
  const bool weak = !result.clusters.empty() && result.clusters.front().score < strong;
  result.ambiguity = checkAmbiguity(
    result.clusters,
    {params_.max_score_ratio, weak ? std::min(params_.sanity.min_inliers_unique, strong) : strong});
  if (!result.clusters.empty()) {
    result.best = result.clusters.front().members.front();
    result.pose = result.clusters.front().pose;
    result.covariance = result.hypotheses[static_cast<std::size_t>(result.best)].covariance;
  }
  if (
    !result.ambiguity.ambiguous && result.best >= 0 && check_scan && projected &&
    params_.scan.check_alternatives) {
    const Hypothesis & winner = result.hypotheses[static_cast<std::size_t>(result.best)];
    const bool confirmed =
      !weak && frame.localization && result.pose &&
      translationDistance(*result.pose, frame.localization->pose) <=
        frame.localization->max_translation &&
      rotationDistance(*result.pose, frame.localization->pose) * 180.0 / M_PI <=
        frame.localization->max_rotation_deg;
    if (winner.scan_checked && winner.scan.passed && confirmed) {
      // A background check whose pose the localization confirms: the place is settled.
      result.alternatives_skipped = true;
    } else if (winner.scan_checked && winner.scan.passed) {
      // Vision may find the wrong one of two places that look alike, e.g. a building's halves,
      // when the right one was recorded from elsewhere. The scan then fits the right place better:
      // if it fits another place clearly better than this one, the frame is ambiguous.
      const ScanAlternative alternative =
        verifier_->bestAlternative(*projected, winner.scan.best_pose, &pool_);
      result.uniqueness = measureUniqueness(*projected, winner, alternative, weak);
      if (
        alternative.found && scanFit(alternative.score) - scanFit(winner.scan.score) >=
                               params_.scan.alternative_margin) {
        result.ambiguity.ambiguous = true;
        result.scan_alternative = alternative;
      }
    }
  }
  // The landmarks come mostly from keyframes whose scans fitted two places within 1 m (a wall the
  // map has twice, say): along it their poses rest on odometry and may sit at the other place, and
  // so may a pose found from them. A scan can't settle it: where the map is wrong, it may fit the
  // wrong place better (plan §7.12). This holds whatever the scan check does.
  if (
    !result.ambiguity.ambiguous && result.best >= 0 &&
    result.hypotheses[static_cast<std::size_t>(result.best)].twin_support >
      params_.scan.max_twin_support) {
    result.ambiguity.ambiguous = true;
    result.twin_ambiguous = true;
  }
  // Fewer inliers than sanity.min_inliers stand only where the scan tells the pose apart.
  if (weak && !result.ambiguity.ambiguous && result.best >= 0 && !result.uniqueness.unique) {
    Hypothesis & winner = result.hypotheses[static_cast<std::size_t>(result.best)];
    std::ostringstream reason;
    reason << winner.sanity.num_inliers << " inliers < " << strong << " where the scan ";
    if (!result.uniqueness.measured) {
      reason << "isn't checked for other places (no scan, or scan_check.check_alternatives off)";
    } else if (result.uniqueness.twin) {
      reason << "fits a place " << result.uniqueness.twin_distance << " m away almost as well";
    } else {
      reason << "fits another place only " << result.uniqueness.alternative_gap
             << " worse (scan_check.unique_margin " << params_.scan.unique_margin << ")";
    }
    winner.rejection = reason.str();
    // Another frame may bring its inliers up to sanity.min_inliers or its scan gap to the margin;
    // a twin, or a scan that isn't checked, stays as it is.
    const bool gap_counts = result.uniqueness.measured && !result.uniqueness.twin;
    const double closeness = std::max(
      closenessAtLeast(result.clusters.front().score, strong),
      gap_counts ? closenessAtLeast(result.uniqueness.alternative_gap, params_.scan.unique_margin)
                 : 0.0);
    for (const int member : result.clusters.front().members) {
      result.hypotheses[static_cast<std::size_t>(member)].closeness = closeness;
    }
    result.best = -1;
    result.pose.reset();
    result.covariance = Mat3::Zero();
  }
  for (const Hypothesis & h : result.hypotheses) {
    result.closeness = std::max(result.closeness, h.closeness);
  }
  if (lidar_first && result.lidar.found && result.lidar.check.passed) {
    if (result.pose) {
      result.lidar.agrees =
        translationDistance(*result.pose, result.lidar.pose) <= params_.clustering.radius &&
        rotationDistance(*result.pose, result.lidar.pose) <= toRad(params_.clustering.angle_deg);
    } else if (result.ambiguity.ambiguous) {
      // The scan never overrules vision.
      result.lidar.rejection = "the LiDAR scan's best place: vision found the frame ambiguous";
    } else if (params_.lidar_first == LidarFirstMode::kStandalone) {
      standOnScan(*projected, result);
    }
  } else if (
    lidar_first && params_.lidar_first == LidarFirstMode::kStandalone && result.lidar.found &&
    !result.pose) {
    // The scan's best place failed the scan check: as near as that check came.
    result.lidar.rejection =
      "the scan alone: its best place fails the scan check (" + result.lidar.check.reason + ")";
    result.closeness = std::max(result.closeness, result.lidar.check.closeness);
  }
  result.timings.solve_s = watch.lap();
  result.timings.total_s = total.lap();
  return result;
}

ScoreSummary summarizeScores(const std::vector<FrameResult> & frames)
{
  ScoreSummary s;
  for (const FrameResult & f : frames) {
    s.ambiguity_ratio = std::max(s.ambiguity_ratio, f.ambiguity.score_ratio);
    const bool from_scan = f.pose && f.pose_source == PoseSource::kLidar;
    const ScanUniqueness & uniqueness = from_scan ? f.lidar.uniqueness : f.uniqueness;
    if (uniqueness.measured) {
      s.scan_alternative_gap = s.alternative_gap_measured
                                 ? std::min(s.scan_alternative_gap, uniqueness.alternative_gap)
                                 : uniqueness.alternative_gap;
      s.alternative_gap_measured = true;
    }
    if (from_scan) {
      // The scan alone: no inliers.
      s.any = true;
      s.num_inliers = 0;
      s.inlier_ratio = 0.0;
      s.inlier_coverage = 0.0;
      const ScanScore & scan = f.lidar.check.score;
      s.scan_hit_ratio = s.scan ? std::min(s.scan_hit_ratio, scan.hit_ratio) : scan.hit_ratio;
      s.scan_violation_ratio = std::max(s.scan_violation_ratio, scan.violation_ratio);
      s.scan = true;
      continue;
    }
    const Hypothesis * h = nullptr;
    if (f.best >= 0) {
      h = &f.hypotheses[static_cast<std::size_t>(f.best)];
    } else if (!f.hypotheses.empty() && f.hypotheses.front().solved) {
      h = &f.hypotheses.front();
    }
    if (h == nullptr) {
      continue;
    }
    const SanityResult & m = h->sanity;
    if (!s.any) {
      s.num_inliers = m.num_inliers;
      s.inlier_ratio = m.inlier_ratio;
      s.inlier_coverage = m.inlier_coverage;
    }
    s.any = true;
    s.num_inliers = std::min(s.num_inliers, m.num_inliers);
    s.inlier_ratio = std::min(s.inlier_ratio, m.inlier_ratio);
    s.inlier_coverage = std::min(s.inlier_coverage, m.inlier_coverage);
    s.mean_reprojection_px = std::max(s.mean_reprojection_px, m.mean_reprojection_px);
    s.height_error_m = std::max(s.height_error_m, m.height_error_m);
    s.tilt_error_deg = std::max(s.tilt_error_deg, m.tilt_error_deg);
    if (h->scan_checked) {
      const ScanScore & scan = h->scan.score;
      s.scan_hit_ratio = s.scan ? std::min(s.scan_hit_ratio, scan.hit_ratio) : scan.hit_ratio;
      s.scan_violation_ratio = std::max(s.scan_violation_ratio, scan.violation_ratio);
      s.scan = true;
    }
  }
  return s;
}

}  // namespace landfall
