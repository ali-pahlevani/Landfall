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

#include <gtest/gtest.h>
#include <sqlite3.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "landfall/build/builder_config.hpp"
#include "landfall/build/map_builder.hpp"
#include "landfall/build/pose_prior_ba.hpp"
#include "landfall/geometry/gravity.hpp"
#include "landfall/query/localization_map.hpp"
#include "landfall/query/localizer.hpp"
#include "synthetic_map.hpp"
#ifdef LANDFALL_TEST_ONNX
#include "landfall/onnx/backends.hpp"
#endif
#include "test_utils.hpp"

using landfall::Features;
using landfall::Mat3;
using landfall::Pose2;
using landfall::Pose3;
using landfall::Vec2;
using landfall::Vec3;
using landfall::test::deg;

namespace
{

constexpr double kX0 = -3.0;
constexpr double kY0 = -3.0;
constexpr double kX1 = 13.0;
constexpr double kY1 = 9.0;

// The synthetic room of the map-builder test (wall landmarks, a walled occupancy grid), possibly
// repeated: every copy has the same landmarks and descriptors, shifted by its offset.
struct World
{
  landfall::test::SyntheticRoom room;
  std::vector<Vec2> copies{Vec2::Zero()};
  landfall::CameraModel camera = landfall::test::syntheticCamera();
  Pose3 T_base_cam = landfall::test::baseToCamera();
  Pose3 T_base_laser = [] {
    Pose3 T = Pose3::Identity();
    T.translation() = Vec3(0.1, 0.0, 0.3);
    return T;
  }();
  landfall::OccupancyGrid grid;
};

World makeWorld(const std::vector<Vec2> & copies, int width_cells)
{
  World world;
  world.room = landfall::test::makeRoom(4000, kX0, kY0, kX1, kY1, 7);
  world.copies = copies;
  world.grid.width = width_cells;
  world.grid.height = 300;
  world.grid.resolution = 0.05;
  world.grid.origin = {-4.25, -4.25, 0.0};
  world.grid.data.assign(std::size_t(width_cells) * 300, landfall::kCellUnknown);
  for (const Vec2 & c : copies) {
    landfall::test::addRoomToGrid(&world.grid, kX0 + c.x(), kY0 + c.y(), kX1 + c.x(), kY1 + c.y());
  }
  // An obstacle in the first room the free-space check must refuse (3.5 .. 4.5, 2.5 .. 3.5).
  for (int row = 135; row < 155; ++row) {
    for (int col = 155; col < 175; ++col) {
      world.grid.data[static_cast<std::size_t>(row) * width_cells + col] = landfall::kCellOccupied;
    }
  }
  return world;
}

// Projections (0.5 px noise) of the visible landmarks with a few flipped descriptor bits, plus
// random distractors. The rooms are closed: a camera sees the walls of the room it is in only.
Features observe(const World & world, const Pose3 & T_map_cam, int seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.5);
  std::uniform_int_distribution<int> bit(0, 255);
  std::uniform_real_distribution<float> u(0.0F, 1.0F);
  const Pose3 T_cam_map = T_map_cam.inverse();
  const Vec3 center = T_map_cam.translation();
  Features f;
  f.type = landfall::DescriptorType::kBinary;
  for (const Vec2 & copy : world.copies) {
    if (
      center.x() < kX0 + copy.x() || center.x() > kX1 + copy.x() || center.y() < kY0 + copy.y() ||
      center.y() > kY1 + copy.y()) {
      continue;
    }
    for (std::size_t l = 0; l < world.room.landmarks.size(); ++l) {
      Vec2 px;
      const Vec3 X = world.room.landmarks[l] + Vec3(copy.x(), copy.y(), 0.0);
      if (!landfall::test::projectPoint(world.camera, T_cam_map, X, &px)) {
        continue;
      }
      px += Vec2(noise(rng), noise(rng));
      f.keypoints.push_back(
        {static_cast<float>(px.x()), static_cast<float>(px.y()), 31.0F, 0.0F, 1.0F});
      cv::Mat row = world.room.descriptors.row(static_cast<int>(l)).clone();
      for (int flip = 0; flip < 6; ++flip) {
        const int b = bit(rng);
        row.at<uint8_t>(0, b / 8) ^= static_cast<uint8_t>(1U << (b % 8));
      }
      f.descriptors.push_back(row);
    }
  }
  for (int d = 0; d < 150; ++d) {
    f.keypoints.push_back({u(rng) * 639.0F, u(rng) * 479.0F, 31.0F, 0.0F, 0.5F});
    cv::Mat row(1, 32, CV_8UC1);
    for (int c = 0; c < 32; ++c) {
      row.at<uint8_t>(0, c) = static_cast<uint8_t>(bit(rng));
    }
    f.descriptors.push_back(row);
  }
  return f;
}

std::string buildDatabase(
  const World & world, const std::vector<Pose2> & path, const std::string & db_path)
{
  landfall::BuildInput input;
  input.map.grid = world.grid;
  input.map.yaml_text = "image: room.pgm\n";
  input.map.yaml_sha256 = "yaml";
  input.map.image_sha256 = "image";
  input.sessions.push_back({"synthetic", "test", "tf_with_covariance", 0, ""});
  input.cameras.push_back({"camera_optical", world.camera, world.T_base_cam});
  landfall::Mat3 covariance = landfall::Mat3::Zero();
  covariance(0, 0) = covariance(1, 1) = 0.01 * 0.01;
  covariance(2, 2) = deg(0.2) * deg(0.2);
  for (std::size_t k = 0; k < path.size(); ++k) {
    landfall::BuildKeyframe keyframe;
    keyframe.stamp_ns = static_cast<int64_t>(k) * 1'000'000'000;
    keyframe.prior = path[k];
    keyframe.covariance = covariance;
    keyframe.T_base_cam = world.T_base_cam;
    keyframe.features =
      observe(world, landfall::cameraPose(path[k], world.T_base_cam), static_cast<int>(k));
    input.keyframes.push_back(keyframe);
  }
  auto config = landfall::parseBuildConfig("");
  config.builder.vocabulary.depth = 3;
  landfall::buildMap(input, config, db_path);
  return db_path;
}

// A query: the camera sees the world from `seen_from`, the LiDAR scans it from `scanned_from` (the
// same pose unless a test makes them disagree), both on a flat floor unless the base is tilted.
landfall::QueryFrame query(
  const World & world, const Pose3 & T_map_base_seen, const Pose3 & T_map_base_scanned, int seed,
  const Pose3 & T_base_cam_used)
{
  landfall::QueryFrame frame;
  frame.features = observe(world, T_map_base_seen * T_base_cam_used, seed);
  frame.camera = world.camera;
  frame.T_base_cam = world.T_base_cam;
  frame.scan =
    landfall::test::simulateScan(world.grid, T_map_base_scanned, world.T_base_laser, seed + 7);
  return frame;
}

landfall::QueryFrame query(const World & world, const Pose2 & truth, int seed)
{
  return query(world, landfall::toPose3(truth), landfall::toPose3(truth), seed, world.T_base_cam);
}

// A frame that sees little of the map: `landmarks` of observe()'s landmark features (its first
// ones), spread over them, and its 150 distractors (its last ones).
Features thin(const Features & f, std::size_t landmarks)
{
  constexpr std::size_t kDistractors = 150;
  const std::size_t seen = f.keypoints.size() - kDistractors;
  const std::size_t stride = std::max<std::size_t>(1, seen / std::max<std::size_t>(landmarks, 1));
  Features out;
  out.type = f.type;
  std::size_t kept = 0;
  for (std::size_t i = 0; i < f.keypoints.size(); ++i) {
    const bool keep = i >= seen || (i % stride == 0 && kept < landmarks);
    if (keep) {
      kept += i < seen ? 1 : 0;
      out.keypoints.push_back(f.keypoints[i]);
      out.descriptors.push_back(f.descriptors.row(static_cast<int>(i)));
    }
  }
  return out;
}

// Sets bits in every keyframe's flags, as the build does for the keyframes whose scan fits a
// second place.
void flagKeyframes(const std::string & db_path, uint32_t flags)
{
  sqlite3 * handle = nullptr;
  ASSERT_EQ(sqlite3_open(db_path.c_str(), &handle), SQLITE_OK);
  const std::string sql = "UPDATE keyframes SET flags = flags | " + std::to_string(flags);
  EXPECT_EQ(sqlite3_exec(handle, sql.c_str(), nullptr, nullptr, nullptr), SQLITE_OK);
  sqlite3_close(handle);
}

// Builds the one-room database once for the tests of this fixture.
class LocalizerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    dir_ = new landfall::test::TempDir();
    world_ = new World(makeWorld({Vec2::Zero()}, 400));
    db_path_ = new std::string(buildDatabase(
      *world_, landfall::test::loopBothWays(0, 0, 10, 6, 1.0), dir_->file("room.landfall.db")));
  }

  static void TearDownTestSuite()
  {
    delete db_path_;
    delete world_;
    delete dir_;
  }

  static landfall::test::TempDir * dir_;
  static World * world_;
  static std::string * db_path_;
};

landfall::test::TempDir * LocalizerTest::dir_ = nullptr;
World * LocalizerTest::world_ = nullptr;
std::string * LocalizerTest::db_path_ = nullptr;

TEST_F(LocalizerTest, LoadsTheDatabase)
{
  const auto map = landfall::LocalizationMap::load(*db_path_);
  EXPECT_EQ(map->keyframes().size(), 64U);
  EXPECT_GT(map->numLandmarks(), 1000U);
  EXPECT_EQ(map->camera().width(), 640);
  EXPECT_EQ(map->descriptorType(), landfall::DescriptorType::kBinary);
  EXPECT_FALSE(map->contentSha256().empty());
  EXPECT_EQ(map->grid().width, 400);
  // Features come from the database once, then from the cache.
  const int64_t id = map->keyframes().front().id;
  const auto a = map->features(id);
  EXPECT_EQ(a.get(), map->features(id).get());
  EXPECT_EQ(a->features.keypoints.size(), a->landmarks.size());
  EXPECT_THROW(map->features(-5), std::runtime_error);
}

TEST_F(LocalizerTest, RefusesMissingAndForeignFiles)
{
  EXPECT_THROW(landfall::LocalizationMap::load(dir_->file("missing.db")), std::runtime_error);
  landfall::test::writeText(dir_->file("text.db"), "not a database");
  EXPECT_THROW(landfall::LocalizationMap::load(dir_->file("text.db")), std::runtime_error);
}

TEST_F(LocalizerTest, LocalizesPosesBetweenKeyframes)
{
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  // Off the recorded loop: shifted along and across the path, turned by up to 8 degrees.
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> lateral(-0.3, 0.3);
  std::uniform_real_distribution<double> turn(-deg(8.0), deg(8.0));
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int localized = 0;
  int wrong = 0;
  double worst_position = 0.0;
  double worst_yaw = 0.0;
  for (std::size_t k = 0; k < path.size(); k += 2) {
    const Pose2 & p = path[k];
    const Pose2 truth = landfall::compose(p, {0.5, lateral(rng), turn(rng)});
    const auto result = localizer.localize(query(*world_, truth, 1000 + static_cast<int>(k)));
    ASSERT_FALSE(result.ambiguity.ambiguous) << "query " << k;
    EXPECT_TRUE(result.scan_checked);
    if (!result.pose) {
      continue;
    }
    ++localized;
    const double position = landfall::translationDistance(*result.pose, truth);
    const double yaw = landfall::rotationDistance(*result.pose, truth);
    worst_position = std::max(worst_position, position);
    worst_yaw = std::max(worst_yaw, yaw);
    wrong += position > 0.25 ? 1 : 0;
    EXPECT_EQ(result.deepest_stage, landfall::Stage::kScanPassed);
    EXPECT_DOUBLE_EQ(result.closeness, 1.0);
    ASSERT_GE(result.best, 0);
    const auto & best = result.hypotheses[static_cast<std::size_t>(result.best)];
    EXPECT_GE(best.sanity.num_inliers, 40);
    EXPECT_GE(best.scan.score.hit_ratio, 0.9);
  }
  RecordProperty("localized", localized);
  RecordProperty("worst_position_cm", std::to_string(100.0 * worst_position));
  RecordProperty("worst_yaw_deg", std::to_string(worst_yaw * 180.0 / M_PI));
  EXPECT_EQ(wrong, 0);
  EXPECT_EQ(localized, 32);
  EXPECT_LT(worst_position, 0.05);
  EXPECT_LT(worst_yaw, deg(0.5));
}

TEST_F(LocalizerTest, PosesComeWithTheirCovariance)
{
  // Every pose carries the covariance of its x, y and yaw: what its inliers fix, widened, plus the
  // map's own error (2.5 cm, 0.2 deg by default); the true pose lies inside its 95 % region. The free
  // refinement keeps the PnP solution's pose and gives a covariance too; the floor moves the pose
  // by millimetres here, where the extrinsics are exact.
  landfall::LocalizerParams free_params;
  free_params.refine_on_floor = false;
  landfall::Localizer on_floor(landfall::LocalizationMap::load(*db_path_), {});
  landfall::Localizer free(landfall::LocalizationMap::load(*db_path_), free_params);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int checked = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    const Pose2 truth = landfall::compose(path[k], {0.5, 0.1, deg(3.0)});
    const auto frame = query(*world_, truth, 2000 + static_cast<int>(k));
    const auto a = on_floor.localize(frame);
    const auto b = free.localize(frame);
    if (!a.pose || !b.pose) {
      continue;
    }
    ++checked;
    const Mat3 & c = a.covariance;
    EXPECT_TRUE(c.isApprox(c.transpose())) << k;
    EXPECT_GE(c(0, 0), 0.025 * 0.025) << k;
    EXPECT_GE(c(1, 1), 0.025 * 0.025) << k;
    EXPECT_GE(c(2, 2), std::pow(deg(0.2), 2)) << k;
    EXPECT_LT(std::sqrt(c(0, 0) + c(1, 1)), 0.1) << k;
    const Vec3 e(
      a.pose->x - truth.x, a.pose->y - truth.y, landfall::normalizeAngle(a.pose->yaw - truth.yaw));
    EXPECT_LE(e.dot(c.ldlt().solve(e)), 7.815) << k;
    const auto & winner = a.hypotheses[static_cast<std::size_t>(a.best)];
    EXPECT_TRUE(winner.covariance.isApprox(c)) << k;
    EXPECT_GT(winner.noise_px, 0.0) << k;

    const auto & h = b.hypotheses[static_cast<std::size_t>(b.best)];
    const Pose2 pnp = landfall::toPose2(h.sanity.T_map_base);
    EXPECT_NEAR(h.pose.x, pnp.x, 1e-9) << k;
    EXPECT_NEAR(h.pose.y, pnp.y, 1e-9) << k;
    EXPECT_NEAR(h.pose.yaw, pnp.yaw, 1e-9) << k;
    EXPECT_GT(b.covariance.determinant(), 0.0) << k;
    EXPECT_LT(landfall::translationDistance(*a.pose, *b.pose), 0.01) << k;
  }
  EXPECT_GE(checked, 12);
}

TEST_F(LocalizerTest, UnknownPlaceIsNoMatch)
{
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  World elsewhere = *world_;
  elsewhere.room = landfall::test::makeRoom(4000, kX0, kY0, kX1, kY1, 99);  // other descriptors
  const auto result = localizer.localize(query(elsewhere, Pose2{2.0, 0.0, 0.0}, 5));
  EXPECT_FALSE(result.pose);
  EXPECT_EQ(result.deepest_stage, landfall::Stage::kRetrieved);
  EXPECT_EQ(result.best, -1);
  // Nowhere near a pose: no place found half the matches a pose needs.
  EXPECT_LT(result.closeness, 0.5);
  double best = 0.0;
  for (const auto & h : result.hypotheses) {
    EXPECT_FALSE(h.rejection.empty());
    best = std::max(best, h.closeness);
  }
  EXPECT_DOUBLE_EQ(result.closeness, best);
}

TEST_F(LocalizerTest, SanityRejectsWrongCameraHeight)
{
  // The camera really sits 0.3 m higher than TF says: vision solves the camera, and the base it
  // implies floats 0.3 m above the floor.
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  Pose3 raised = world_->T_base_cam;
  raised.translation().z() += 0.3;
  const Pose3 truth = landfall::toPose3(Pose2{4.0, 0.2, 0.05});
  const auto result = localizer.localize(query(*world_, truth, truth, 21, raised));
  EXPECT_FALSE(result.pose);
  EXPECT_EQ(result.deepest_stage, landfall::Stage::kSolved);
  ASSERT_FALSE(result.hypotheses.empty());
  const auto & front = result.hypotheses.front();
  EXPECT_NE(front.rejection.find("height"), std::string::npos) << front.rejection;
  // About three times sanity.max_height_error (0.1 m): a third of the way.
  EXPECT_DOUBLE_EQ(front.closeness, front.sanity.closeness);
  EXPECT_LT(front.closeness, 0.4);
}

TEST_F(LocalizerTest, SanityRejectsPosesInsideObstacles)
{
  // A base pose inside the obstacle block: vision is right, the map says a robot can't stand there.
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  const auto result = localizer.localize(query(*world_, Pose2{4.0, 3.0, 0.0}, 31));
  EXPECT_FALSE(result.pose);
  EXPECT_EQ(result.deepest_stage, landfall::Stage::kSolved);
  ASSERT_FALSE(result.hypotheses.empty());
  EXPECT_NE(result.hypotheses.front().rejection.find("free"), std::string::npos)
    << result.hypotheses.front().rejection;
  EXPECT_DOUBLE_EQ(
    result.hypotheses.front().closeness, 0.0);  // no scale: a robot can't stand there
}

TEST_F(LocalizerTest, ScanRejectsAPlaceThatOnlyLooksRight)
{
  // The camera sees place A, the LiDAR scans from B, 0.5 to 5 m away (and up to 15 degrees
  // turned): vision proposes A, and the scan must refuse it every time.
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  const landfall::LikelihoodField field(world_->grid);
  std::mt19937 rng(17);
  std::uniform_real_distribution<double> distance(0.5, 5.0);
  std::uniform_real_distribution<double> direction(-M_PI, M_PI);
  std::uniform_real_distribution<double> turn(-deg(15.0), deg(15.0));
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int vision_found = 0;
  int published = 0;
  for (int trial = 0; trial < 40; ++trial) {
    const Pose2 seen = path[static_cast<std::size_t>(trial * 3) % path.size()];
    Pose2 scanned;
    do {
      const double d = distance(rng);
      const double a = direction(rng);
      scanned = {seen.x + d * std::cos(a), seen.y + d * std::sin(a), seen.yaw + turn(rng)};
    } while (field.classify(scanned.x, scanned.y) != landfall::LikelihoodField::Cell::kFree ||
             field.distance(scanned.x, scanned.y) < 0.5);
    const auto result = localizer.localize(query(
      *world_, landfall::toPose3(seen), landfall::toPose3(scanned), 300 + trial,
      world_->T_base_cam));
    vision_found += result.deepest_stage == landfall::Stage::kSanityPassed ? 1 : 0;
    published += result.pose ? 1 : 0;
  }
  EXPECT_EQ(published, 0);
  EXPECT_GE(vision_found, 36);  // the scan, not vision, is what refused them
}

TEST_F(LocalizerTest, ScanModes)
{
  const Pose2 truth{6.0, 0.1, 0.02};
  auto frame = query(*world_, truth, 41);
  const auto map = landfall::LocalizationMap::load(*db_path_);
  // Required: no scan, no pose.
  landfall::Localizer required(map, {});
  auto no_scan = frame;
  no_scan.scan.reset();
  auto r = required.localize(no_scan);
  EXPECT_FALSE(r.pose);
  ASSERT_FALSE(r.hypotheses.empty());
  EXPECT_NE(r.hypotheses.front().rejection.find("no LiDAR scan"), std::string::npos);
  // Optional: checked when there is a scan, vision only otherwise.
  landfall::LocalizerParams optional;
  optional.scan_mode = landfall::ScanCheckMode::kOptional;
  landfall::Localizer optional_localizer(map, optional);
  r = optional_localizer.localize(frame);
  ASSERT_TRUE(r.pose);
  EXPECT_TRUE(r.scan_checked);
  r = optional_localizer.localize(no_scan);
  ASSERT_TRUE(r.pose);
  EXPECT_FALSE(r.scan_checked);
  EXPECT_EQ(r.deepest_stage, landfall::Stage::kSanityPassed);
  // Disabled: a scan from elsewhere doesn't matter.
  landfall::LocalizerParams disabled;
  disabled.scan_mode = landfall::ScanCheckMode::kDisabled;
  landfall::Localizer disabled_localizer(map, disabled);
  auto elsewhere = query(
    *world_, landfall::toPose3(truth), landfall::toPose3(Pose2{2.0, 4.0, 1.0}), 43,
    world_->T_base_cam);
  r = disabled_localizer.localize(elsewhere);
  ASSERT_TRUE(r.pose);
  EXPECT_LT(landfall::translationDistance(*r.pose, truth), 0.05);
  EXPECT_FALSE(landfall::parseScanCheckMode("sometimes"));
}

TEST_F(LocalizerTest, RampQueriesAreRightOrRefused)
{
  // On a 6 degree ramp, 0.2 m up: the IMU knows the tilt, the camera and the laser are tilted, and
  // beams aimed down hit the floor.
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::LocalizerParams allow;
  allow.sanity.max_floor_elevation = 0.3;
  landfall::Localizer refusing(map, {});
  landfall::Localizer accepting(map, allow);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int refused_by_default = 0;
  int localized = 0;
  int wrong = 0;
  for (std::size_t k = 1; k < path.size(); k += 4) {
    const Pose2 & p = path[k];
    Pose3 T_map_base = landfall::test::basePose(p.x, p.y, p.yaw, -deg(6.0));
    T_map_base.translation().z() = 0.2;
    auto frame =
      query(*world_, T_map_base, T_map_base, 500 + static_cast<int>(k), world_->T_base_cam);
    landfall::ImuSample imu;
    imu.orientation = Eigen::Quaterniond(T_map_base.linear());
    const auto gravity = landfall::estimateGravity(
      landfall::GravitySource::kImu, imu, Eigen::Quaterniond::Identity(), {});
    ASSERT_TRUE(gravity);
    ASSERT_TRUE(gravity->on_ramp);
    frame.gravity = *gravity;
    const auto by_default = refusing.localize(frame);
    refused_by_default += by_default.pose ? 0 : 1;
    const auto result = accepting.localize(frame);
    if (result.pose) {
      ++localized;
      wrong += landfall::translationDistance(*result.pose, p) > 0.25 ? 1 : 0;
    }
  }
  EXPECT_EQ(refused_by_default, 16);  // sanity.max_floor_elevation 0 refuses ramp queries
  EXPECT_EQ(wrong, 0);
  EXPECT_GE(localized, 12);
}

TEST_F(LocalizerTest, SameResultWithAnyThreadCount)
{
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::LocalizerParams one;
  one.threads = 1;
  landfall::LocalizerParams four;
  four.threads = 4;
  landfall::Localizer a(map, one);
  landfall::Localizer b(map, four);
  const auto frame = query(*world_, Pose2{6.0, 0.1, 0.02}, 41);
  const auto ra = a.localize(frame);
  const auto rb = b.localize(frame);
  ASSERT_TRUE(ra.pose);
  ASSERT_TRUE(rb.pose);
  EXPECT_EQ(ra.pose->x, rb.pose->x);
  EXPECT_EQ(ra.pose->y, rb.pose->y);
  EXPECT_EQ(ra.pose->yaw, rb.pose->yaw);
  EXPECT_EQ(ra.hypotheses.size(), rb.hypotheses.size());
}

TEST(ScanTwinTest, OnlyAFitAtLeastFifteenCentimetresFromThePoseIsAnotherPlace)
{
  const landfall::ScanMatchParams window;  // alternative_distance 0.15 m
  const Pose2 pose{1.0, 2.0, 0.3};
  landfall::ScanMatch match;
  match.valid = true;
  match.pose = Pose2{1.06, 2.0, 0.3};  // the best fit, 6 cm from the pose: its own place
  match.guess_nats = 0.1;
  // A near-equal second fit 0.16 m from the best (matchScan reports them from 0.15 m) but 0.10 m
  // from the pose, which lies between them (seen live: a weak pose refused for a "twin" 0.11 m
  // away).
  match.alternative = Pose2{0.90, 2.0, 0.3};
  match.alternative_nats = 0.2;
  landfall::ScanUniqueness near;
  landfall::findScanTwin(match, pose, window, near);
  EXPECT_FALSE(near.twin);
  EXPECT_NEAR(near.twin_distance, 0.10, 1e-9);
  EXPECT_DOUBLE_EQ(near.twin_nats, 0.2);

  match.alternative = Pose2{1.40, 2.0, 0.3};  // 0.40 m from the pose: another place
  landfall::ScanUniqueness far;
  landfall::findScanTwin(match, pose, window, far);
  EXPECT_TRUE(far.twin);
  EXPECT_NEAR(far.twin_distance, 0.40, 1e-9);

  match.alternative_nats = 3.0;  // there, but clearly worse: the scan tells the two apart
  landfall::ScanUniqueness worse;
  landfall::findScanTwin(match, pose, window, worse);
  EXPECT_FALSE(worse.twin);

  match.alternative.reset();
  match.pose = Pose2{1.20, 2.0, 0.3};  // the scan fits best 0.20 m from the pose
  landfall::ScanUniqueness elsewhere;
  landfall::findScanTwin(match, pose, window, elsewhere);
  EXPECT_TRUE(elsewhere.twin);
  EXPECT_NEAR(elsewhere.twin_distance, 0.20, 1e-9);
  EXPECT_DOUBLE_EQ(elsewhere.twin_nats, -0.1);

  match.valid = false;  // the best fit on the window's edge: a corridor
  landfall::ScanUniqueness edge;
  landfall::findScanTwin(match, pose, window, edge);
  EXPECT_TRUE(edge.twin);
  EXPECT_DOUBLE_EQ(edge.twin_distance, window.search_xy);
}

TEST_F(LocalizerTest, FewInliersStandWhereTheScanIsUnique)
{
  // Frames that see 30 of the room's landmarks: fewer inliers than sanity.min_inliers (40). In the
  // one room the scan fits nowhere else nearly as well, so sanity.min_inliers_unique (20) suffice;
  // without that floor, or without the search for other places, they are refused.
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::Localizer localizer(map, {});
  landfall::LocalizerParams no_floor;
  no_floor.sanity.min_inliers_unique = 40;
  landfall::Localizer strict(map, no_floor);
  landfall::LocalizerParams no_search;
  no_search.scan.check_alternatives = false;
  landfall::Localizer unchecked(map, no_search);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int localized = 0;
  int wrong = 0;
  int queries = 0;
  double smallest_gap = 1.0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    auto frame = query(*world_, path[k], 900 + static_cast<int>(k));
    frame.features = thin(*frame.features, 30);
    ++queries;
    const auto result = localizer.localize(frame);
    if (!result.pose) {
      continue;
    }
    ++localized;
    wrong += landfall::translationDistance(*result.pose, path[k]) > 0.1 ? 1 : 0;
    const auto & best = result.hypotheses[static_cast<std::size_t>(result.best)];
    EXPECT_LT(best.sanity.num_inliers, 40) << k;
    EXPECT_GE(best.sanity.num_inliers, 20) << k;
    EXPECT_TRUE(result.uniqueness.unique) << k;
    EXPECT_EQ(best.twin_support, 0.0);
    smallest_gap = std::min(smallest_gap, result.uniqueness.alternative_gap);
    EXPECT_FALSE(strict.localize(frame).pose) << k;
    const auto refused = unchecked.localize(frame);
    EXPECT_FALSE(refused.pose) << k;
    ASSERT_FALSE(refused.hypotheses.empty());
    EXPECT_NE(refused.hypotheses.front().rejection.find("isn't checked"), std::string::npos)
      << refused.hypotheses.front().rejection;
  }
  RecordProperty("localized", localized);
  RecordProperty("smallest_alternative_gap", std::to_string(smallest_gap));
  EXPECT_EQ(wrong, 0);
  EXPECT_GE(localized, queries * 3 / 4);
}

TEST_F(LocalizerTest, BackgroundChecksTheLocalizationConfirmsSkipTheAlternativesSearch)
{
  // The kidnap watchdog's and the extrinsics monitor's checks carry the localization's pose. A pose
  // with at least sanity.min_inliers inliers within its limits needs no search for other places the
  // scan fits; the same frame searches without a prior, against a prior beyond the limits (a
  // kidnap), and with too few inliers to stand without the search (V61).
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::Localizer localizer(map, {});
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int checked = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    const Pose2 & truth = path[k];
    auto frame = query(*world_, truth, 700 + static_cast<int>(k));
    const auto plain = localizer.localize(frame);
    if (!plain.pose) {
      continue;
    }
    ++checked;
    EXPECT_FALSE(plain.alternatives_skipped) << k;
    EXPECT_TRUE(plain.uniqueness.measured) << k;

    // The localization 0.5 m and 5 degrees off: within the watchdog's limits (1 m, 20 degrees).
    frame.localization =
      landfall::LocalizationPrior{landfall::compose(truth, Pose2{0.5, 0.0, deg(5.0)}), 1.0, 20.0};
    const auto confirmed = localizer.localize(frame);
    ASSERT_TRUE(confirmed.pose) << k;
    EXPECT_TRUE(confirmed.alternatives_skipped) << k;
    EXPECT_FALSE(confirmed.uniqueness.measured) << k;
    EXPECT_FALSE(confirmed.ambiguity.ambiguous) << k;
    EXPECT_LT(landfall::translationDistance(*confirmed.pose, truth), 0.05) << k;

    // A localization 3 m away: the check may be the one that finds a kidnap, so it searches.
    frame.localization->pose = landfall::compose(truth, Pose2{3.0, 0.0, 0.0});
    const auto disagreeing = localizer.localize(frame);
    EXPECT_FALSE(disagreeing.alternatives_skipped) << k;
    EXPECT_TRUE(disagreeing.uniqueness.measured) << k;

    // 30 of the room's landmarks: fewer inliers than sanity.min_inliers, so the search decides.
    auto weak = frame;
    weak.features = thin(*weak.features, 30);
    weak.localization->pose = truth;
    const auto weak_result = localizer.localize(weak);
    EXPECT_FALSE(weak_result.alternatives_skipped) << k;
    if (weak_result.pose) {
      EXPECT_TRUE(weak_result.uniqueness.unique) << k;
    }
  }
  EXPECT_GE(checked, 4);
}

TEST_F(LocalizerTest, PosesOnFlaggedKeyframesAreAmbiguous)
{
  // The same database with every keyframe flagged as the build flags those whose scan fits a
  // second place within 1 m: a pose found from their landmarks may sit at that place, and the
  // frame is ambiguous unless scan_check.max_twin_support allows it.
  const std::string flagged = dir_->file("flagged.landfall.db");
  std::filesystem::copy_file(*db_path_, flagged, std::filesystem::copy_options::overwrite_existing);
  flagKeyframes(flagged, landfall::db::KeyframeRecord::kFlagScanAmbiguous);
  const auto map = landfall::LocalizationMap::load(flagged);
  for (const auto & k : map->keyframes()) {
    ASSERT_NE(k.flags & landfall::db::KeyframeRecord::kFlagScanAmbiguous, 0U);
  }
  const Pose2 truth{6.0, 0.1, 0.02};
  const auto frame = query(*world_, truth, 41);
  landfall::Localizer localizer(map, {});
  const auto result = localizer.localize(frame);
  EXPECT_TRUE(result.ambiguity.ambiguous);
  EXPECT_TRUE(result.twin_ambiguous);
  ASSERT_GE(result.best, 0);
  EXPECT_EQ(result.hypotheses[static_cast<std::size_t>(result.best)].twin_support, 1.0);
  // Without the LiDAR check as well: the rule is about the landmarks, not this scan.
  landfall::LocalizerParams camera_only;
  camera_only.scan_mode = landfall::ScanCheckMode::kDisabled;
  landfall::Localizer unchecked(map, camera_only);
  EXPECT_TRUE(unchecked.localize(frame).twin_ambiguous);
  landfall::LocalizerParams allow;
  allow.scan.max_twin_support = 1.0;
  landfall::Localizer allowing(map, allow);
  const auto allowed = allowing.localize(frame);
  EXPECT_FALSE(allowed.ambiguity.ambiguous);
  ASSERT_TRUE(allowed.pose);
  EXPECT_LT(landfall::translationDistance(*allowed.pose, truth), 0.05);
  // Unflagged, the same frame stands.
  landfall::Localizer plain(landfall::LocalizationMap::load(*db_path_), {});
  const auto unflagged = plain.localize(frame);
  EXPECT_FALSE(unflagged.twin_ambiguous);
  ASSERT_TRUE(unflagged.pose);
  EXPECT_EQ(unflagged.hypotheses[static_cast<std::size_t>(unflagged.best)].twin_support, 0.0);
}

landfall::LocalizerParams lidarFirst(landfall::LidarFirstMode mode)
{
  landfall::LocalizerParams params;
  params.lidar_first = mode;
  return params;
}

TEST_F(LocalizerTest, LidarFirstIsOffByDefault)
{
  // 1.x keeps 1.0's behavior unless the mode is turned on (plan D16): no search, the same results.
  EXPECT_EQ(landfall::LocalizerParams().lidar_first, landfall::LidarFirstMode::kDisabled);
  EXPECT_EQ(landfall::parseLidarFirstMode("disabled"), landfall::LidarFirstMode::kDisabled);
  EXPECT_EQ(landfall::parseLidarFirstMode("confirm"), landfall::LidarFirstMode::kConfirm);
  EXPECT_EQ(landfall::parseLidarFirstMode("standalone"), landfall::LidarFirstMode::kStandalone);
  EXPECT_FALSE(landfall::parseLidarFirstMode("on"));
  EXPECT_STREQ(landfall::toString(landfall::LidarFirstMode::kConfirm), "confirm");
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::Localizer localizer(map, {});
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  for (std::size_t k = 0; k < path.size(); k += 16) {
    auto frame = query(*world_, path[k], 1100 + static_cast<int>(k));
    frame.features = thin(*frame.features, 0);
    const auto result = localizer.localize(frame);
    EXPECT_FALSE(result.lidar.searched) << k;
    EXPECT_FALSE(result.pose) << k;
  }
}

TEST_F(LocalizerTest, TheScanAloneStandsWhereVisionSeesNothingItKnows)
{
  // Frames with no feature of the map (only the distractors): vision finds nothing. With
  // lidar_first.mode standalone, the scan's best place stands where every other place fits at
  // least lidar_first.alone_margin worse; with confirm, or disabled, nothing does. Never wrong.
  // The room's only asymmetry is the 1 m obstacle block: the scan tells the room from its mirror
  // image (turned 180 degrees) by a few hundredths, so this test takes a margin of 0.03.
  const auto map = landfall::LocalizationMap::load(*db_path_);
  auto standalone = lidarFirst(landfall::LidarFirstMode::kStandalone);
  standalone.lidar_alone_margin = 0.03;
  landfall::Localizer on(map, standalone);
  landfall::Localizer confirm(map, lidarFirst(landfall::LidarFirstMode::kConfirm));
  landfall::Localizer off(map, {});
  auto impossible = lidarFirst(landfall::LidarFirstMode::kStandalone);
  impossible.lidar_alone_margin = 2.0;
  landfall::Localizer strict(map, impossible);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int localized = 0;
  int wrong = 0;
  int queries = 0;
  double smallest_gap = 1.0;
  double largest_gap = -1.0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    auto frame = query(*world_, path[k], 1200 + static_cast<int>(k));
    frame.features = thin(*frame.features, 0);
    ++queries;
    EXPECT_FALSE(off.localize(frame).pose) << k;
    const auto confirmed = confirm.localize(frame);
    EXPECT_TRUE(confirmed.lidar.searched) << k;
    EXPECT_FALSE(confirmed.pose) << k;
    const auto refused = strict.localize(frame);
    EXPECT_FALSE(refused.pose) << k;
    if (refused.lidar.uniqueness.measured && !refused.lidar.uniqueness.twin) {
      EXPECT_NE(refused.lidar.rejection.find("lidar_first.alone_margin"), std::string::npos)
        << refused.lidar.rejection;
      EXPECT_LT(refused.closeness, 1.0);
    }
    const auto result = on.localize(frame);
    EXPECT_TRUE(result.lidar.searched) << k;
    if (result.lidar.uniqueness.measured) {
      smallest_gap = std::min(smallest_gap, result.lidar.uniqueness.alternative_gap);
      largest_gap = std::max(largest_gap, result.lidar.uniqueness.alternative_gap);
    }
    if (!result.pose) {
      EXPECT_FALSE(result.lidar.rejection.empty()) << k;
      continue;
    }
    ++localized;
    EXPECT_EQ(result.pose_source, landfall::PoseSource::kLidar);
    EXPECT_TRUE(result.lidar.accepted);
    EXPECT_EQ(result.best, -1);
    EXPECT_FALSE(result.ambiguity.ambiguous);
    EXPECT_TRUE(result.lidar.uniqueness.unique);
    EXPECT_GE(result.lidar.uniqueness.alternative_gap, 0.03);
    EXPECT_DOUBLE_EQ(result.closeness, 1.0);
    const double error = landfall::translationDistance(*result.pose, path[k]);
    wrong += error > 0.25 ? 1 : 0;
    EXPECT_LT(error, 0.05) << k;
    EXPECT_LT(landfall::rotationDistance(*result.pose, path[k]), deg(1.0)) << k;
    // A covariance of its own: positive definite, centimetres.
    const Mat3 & c = result.covariance;
    EXPECT_GT(c.determinant(), 0.0) << k;
    EXPECT_LT(std::sqrt(std::max(c(0, 0), c(1, 1))), 0.2) << k;
    // Its scores: no inliers, the scan's.
    const auto scores = landfall::summarizeScores({result});
    EXPECT_TRUE(scores.any);
    EXPECT_EQ(scores.num_inliers, 0);
    EXPECT_TRUE(scores.scan);
    EXPECT_TRUE(scores.alternative_gap_measured);
  }
  RecordProperty("localized", localized);
  RecordProperty("smallest_gap", std::to_string(smallest_gap));
  RecordProperty("largest_gap", std::to_string(largest_gap));
  EXPECT_EQ(wrong, 0);
  EXPECT_GE(localized, queries / 2) << "gaps " << smallest_gap << " to " << largest_gap;
}

TEST_F(LocalizerTest, TheScanProposesThePlaceRetrievalMissed)
{
  // Retrieval finding nothing (top_k 0): vision has no place to solve, unless the scan proposes
  // one. With lidar_first.mode confirm the frames localize by vision at the scan's best place: the
  // pose is vision's, with its inliers and every 1.0 check.
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::LocalizerParams blind;
  blind.top_k = 0;
  landfall::Localizer off(map, blind);
  blind.lidar_first = landfall::LidarFirstMode::kConfirm;
  landfall::Localizer confirm(map, blind);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int localized = 0;
  int queries = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    const auto frame = query(*world_, path[k], 1300 + static_cast<int>(k));
    ++queries;
    EXPECT_FALSE(off.localize(frame).pose) << k;
    const auto result = confirm.localize(frame);
    if (!result.pose) {
      continue;
    }
    ++localized;
    EXPECT_EQ(result.pose_source, landfall::PoseSource::kVision);
    EXPECT_GT(result.lidar.place_keyframes, 0);
    EXPECT_TRUE(result.lidar.agrees);
    ASSERT_GE(result.best, 0);
    EXPECT_GE(result.hypotheses[static_cast<std::size_t>(result.best)].sanity.num_inliers, 40);
    EXPECT_LT(landfall::translationDistance(*result.pose, path[k]), 0.05) << k;
  }
  RecordProperty("localized", localized);
  EXPECT_GE(localized, queries * 3 / 4);
}

TEST_F(LocalizerTest, BackgroundChecksSearchOnlyWhereTheScanDoesntFitTheLocalization)
{
  // The kidnap watchdog's checks carry the localization's pose: where the scan fits it, the search
  // over the map is left out; 3 m off (a kidnap), it runs.
  const auto map = landfall::LocalizationMap::load(*db_path_);
  landfall::Localizer on(map, lidarFirst(landfall::LidarFirstMode::kStandalone));
  const Pose2 truth{6.0, 0.1, 0.02};
  auto frame = query(*world_, truth, 1500);
  frame.features = thin(*frame.features, 0);
  frame.localization = landfall::LocalizationPrior{truth, 1.0, 20.0};
  const auto fits = on.localize(frame);
  EXPECT_FALSE(fits.lidar.searched);
  EXPECT_FALSE(fits.lidar.skipped.empty());
  frame.localization->pose = landfall::compose(truth, Pose2{3.0, 0.0, 0.0});
  const auto kidnapped = on.localize(frame);
  EXPECT_TRUE(kidnapped.lidar.searched);
  if (kidnapped.pose) {
    EXPECT_EQ(kidnapped.pose_source, landfall::PoseSource::kLidar);
    EXPECT_LT(landfall::translationDistance(*kidnapped.pose, truth), 0.05);
  }
}

TEST_F(LocalizerTest, RejectsAnEmptyImage)
{
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  landfall::QueryFrame frame;
  frame.camera = world_->camera;
  EXPECT_THROW(localizer.localize(frame), std::invalid_argument);
}

// Two identical rooms 20 m apart, both mapped: every image and every scan fits both.
class DuplicatedRoomTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    dir_ = new landfall::test::TempDir();
    world_ = new World(makeWorld({Vec2::Zero(), Vec2(20.0, 0.0)}, 800));
    // Only the first room's copy of the obstacle is in the grid: keep the queries away from it.
    auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
    const auto second = landfall::test::loopBothWays(20, 0, 30, 6, 1.0);
    path.insert(path.end(), second.begin(), second.end());
    db_path_ = new std::string(buildDatabase(*world_, path, dir_->file("twins.landfall.db")));
  }

  static void TearDownTestSuite()
  {
    delete db_path_;
    delete world_;
    delete dir_;
  }

  static landfall::test::TempDir * dir_;
  static World * world_;
  static std::string * db_path_;
};

landfall::test::TempDir * DuplicatedRoomTest::dir_ = nullptr;
World * DuplicatedRoomTest::world_ = nullptr;
std::string * DuplicatedRoomTest::db_path_ = nullptr;

TEST_F(DuplicatedRoomTest, IsAmbiguousAndNeverWrong)
{
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  // The obstacle block makes the first room's grid differ from the second's around (4, 3): stay on
  // the loop, where both rooms look and scan alike.
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int ambiguous = 0;
  int wrong = 0;
  int queries = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    for (const double offset : {0.0, 20.0}) {
      const Pose2 truth = landfall::compose({offset, 0.0, 0.0}, path[k]);
      const auto result = localizer.localize(query(*world_, truth, 700 + static_cast<int>(k)));
      ++queries;
      ambiguous += result.ambiguity.ambiguous ? 1 : 0;
      if (result.pose && !result.ambiguity.ambiguous) {
        wrong += landfall::translationDistance(*result.pose, truth) > 0.25 ? 1 : 0;
      }
    }
  }
  RecordProperty("ambiguous", ambiguous);
  EXPECT_EQ(wrong, 0);
  EXPECT_GE(ambiguous, queries * 9 / 10);
}

TEST_F(DuplicatedRoomTest, FewInliersAreRefusedWhereTheScanFitsTwoPlaces)
{
  // Frames that see 30 landmarks: the scan fits both rooms alike, so the floor for few inliers
  // doesn't apply, and no pose stands.
  landfall::Localizer localizer(landfall::LocalizationMap::load(*db_path_), {});
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int published = 0;
  int measured = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    for (const double offset : {0.0, 20.0}) {
      const Pose2 truth = landfall::compose({offset, 0.0, 0.0}, path[k]);
      auto frame = query(*world_, truth, 800 + static_cast<int>(k));
      frame.features = thin(*frame.features, 30);
      const auto result = localizer.localize(frame);
      published += result.pose && !result.ambiguity.ambiguous ? 1 : 0;
      if (result.uniqueness.measured) {
        ++measured;
        EXPECT_FALSE(result.uniqueness.unique);
        EXPECT_LT(result.uniqueness.alternative_gap, 0.05);
      }
      if (!result.pose) {
        // A pose refused for its inliers alone came near: another frame may see 40 of them.
        EXPECT_LT(result.closeness, 1.0);
        if (result.uniqueness.measured) {
          EXPECT_GE(result.closeness, 0.5);
        }
      }
    }
  }
  RecordProperty("measured", measured);
  EXPECT_EQ(published, 0);
}

TEST_F(DuplicatedRoomTest, TheScanAloneIsNeverWrong)
{
  // Two rooms alike, frames that see no feature of the map: wherever the scan alone gives a pose,
  // it is the right room's (the obstacle block is only in the first room's grid).
  landfall::LocalizerParams params;
  params.lidar_first = landfall::LidarFirstMode::kStandalone;
  landfall::Localizer on(landfall::LocalizationMap::load(*db_path_), params);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  int published = 0;
  int wrong = 0;
  for (std::size_t k = 0; k < path.size(); k += 4) {
    for (const double offset : {0.0, 20.0}) {
      const Pose2 truth = landfall::compose({offset, 0.0, 0.0}, path[k]);
      auto frame = query(*world_, truth, 1400 + static_cast<int>(k));
      frame.features = thin(*frame.features, 0);
      const auto result = on.localize(frame);
      if (result.pose && !result.ambiguity.ambiguous) {
        ++published;
        wrong += landfall::translationDistance(*result.pose, truth) > 0.25 ? 1 : 0;
      }
    }
  }
  RecordProperty("published", published);
  EXPECT_EQ(wrong, 0);
}

}  // namespace

#ifdef LANDFALL_TEST_ONNX

namespace
{

// The image of a camera at `base`, for a global descriptor: its color encodes where the camera is
// (red: x, green: y), so the synthetic model's normalized channel means retrieve keyframes near
// it. Orientation is left to the local features and the geometry.
cv::Mat positionImage(const landfall::CameraModel & camera, const Pose2 & base)
{
  return {
    camera.height(), camera.width(), CV_8UC3,
    cv::Scalar(128.0, 128.0 + 9.0 * base.y, 128.0 + 9.0 * base.x)};
}

}  // namespace

// The learned path end to end: a global descriptor on ONNX Runtime (the synthetic model standing
// in for EigenPlaces) through the builder, the database and the localizer.
TEST(LearnedGlobalDescriptor, BuildsAndLocalizesThroughOnnxRuntime)
{
  const std::string data = LANDFALL_TEST_DATA_DIR;
  const landfall::test::TempDir dir;
  const World world = makeWorld({Vec2::Zero()}, 400);
  const auto path = landfall::test::loopBothWays(0, 0, 10, 6, 1.0);
  landfall::BackendRegistry registry;
  landfall::registerBuiltinBackends(registry);
  landfall::onnx::registerBackends(registry);

  landfall::BuildInput input;
  input.map.grid = world.grid;
  input.map.yaml_text = "image: room.pgm\n";
  input.map.yaml_sha256 = "yaml";
  input.map.image_sha256 = "image";
  input.sessions.push_back({"synthetic", "test", "tf_with_covariance", 0, ""});
  input.cameras.push_back({"camera_optical", world.camera, world.T_base_cam});
  landfall::Mat3 covariance = landfall::Mat3::Zero();
  covariance(0, 0) = covariance(1, 1) = 0.01 * 0.01;
  covariance(2, 2) = deg(0.2) * deg(0.2);
  for (std::size_t k = 0; k < path.size(); ++k) {
    landfall::BuildKeyframe keyframe;
    keyframe.stamp_ns = static_cast<int64_t>(k) * 1'000'000'000;
    keyframe.prior = path[k];
    keyframe.covariance = covariance;
    keyframe.T_base_cam = world.T_base_cam;
    keyframe.features =
      observe(world, landfall::cameraPose(path[k], world.T_base_cam), static_cast<int>(k));
    keyframe.load_image = [&world, pose = path[k]] { return positionImage(world.camera, pose); };
    input.keyframes.push_back(keyframe);
  }
  auto config = landfall::parseBuildConfig(
    "backend: {global: eigenplaces}\nglobal: {model: synthetic_global.onnx}\n");
  config.builder.models_dir = data;
  const std::string db = dir.file("learned.landfall.db");
  landfall::buildMap(input, config, db, {}, &registry);

  landfall::LocalizationMap::Options options;
  options.registry = &registry;
  options.models_dir = data;
  landfall::Localizer localizer(landfall::LocalizationMap::load(db, options), {});
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> lateral(-0.3, 0.3);
  std::uniform_real_distribution<double> turn(-deg(8.0), deg(8.0));
  int localized = 0;
  int wrong = 0;
  for (std::size_t k = 0; k < path.size(); k += 2) {
    const Pose2 truth = landfall::compose(path[k], {0.5, lateral(rng), turn(rng)});
    auto frame = query(world, truth, 1000 + static_cast<int>(k));
    frame.image = positionImage(world.camera, truth);
    const auto result = localizer.localize(frame);
    if (result.pose) {
      ++localized;
      wrong += landfall::translationDistance(*result.pose, truth) > 0.25 ? 1 : 0;
    }
  }
  RecordProperty("localized", localized);
  EXPECT_EQ(wrong, 0);
  EXPECT_GE(localized, 29);  // of 32

  // Another model under the same file name, a missing model, no learned backends: refused.
  const landfall::test::TempDir other;
  std::filesystem::copy_file(
    data + "/synthetic_global_other.onnx", other.file("synthetic_global.onnx"));
  options.models_dir = other.file("");
  try {
    landfall::LocalizationMap::load(db, options);
    ADD_FAILURE() << "loaded with another model";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("was built with model"), std::string::npos) << e.what();
  }
  options.models_dir = dir.file("no_models");
  EXPECT_THROW(landfall::LocalizationMap::load(db, options), std::runtime_error);
  try {
    landfall::LocalizationMap::load(db);
    ADD_FAILURE() << "loaded without the learned backends";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("doesn't provide"), std::string::npos) << e.what();
  }
}

#endif  // LANDFALL_TEST_ONNX
