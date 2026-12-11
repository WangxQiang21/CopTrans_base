#include "fwis_hybrid_joint/assembly_schedule.hpp"
#include <gtest/gtest.h>
#include <cmath>

namespace h = fwis_hybrid_joint;
namespace {

h::Phase translation(double x0, double y0, double x1, double y1)
{
  h::Phase phase;
  phase.duration = 10.;
  h::Piece piece;
  for (std::size_t i = 0; i < piece.x.size(); ++i) {
    const double t = i / 5.;
    piece.x[i] = x0 + t * (x1 - x0);
    piece.y[i] = y0 + t * (y1 - y0);
  }
  phase.pieces.push_back(piece);
  return phase;
}

auto deadline()
{
  return h::Clock::now() + std::chrono::seconds(2);
}

TEST(AssemblyTiming, CrossingIsRejectedAndReleaseMakesTheSamePathsClear)
{
  h::AssemblyTrack a{{{translation(-1., 0., 1., 0.)}}, {-1., 0., 0.}, 0., {}};
  h::AssemblyTrack b{{{translation(0., -1., 0., 1.)}}, {0., -1., 0.}, 0., {}};
  constexpr std::array<double, 2> shape{.38, .30};
  const auto conflict = h::assembly_pair_clearance(a, b, shape, deadline());
  EXPECT_FALSE(conflict.passed);
  EXPECT_EQ(conflict.reason, "vehicle_footprint_overlap");
  EXPECT_DOUBLE_EQ(conflict.time_s, 5.);
  b.delay_s = 6.;
  const auto cleared = h::assembly_pair_clearance(a, b, shape, deadline());
  EXPECT_TRUE(cleared.passed) << cleared.reason;
  EXPECT_GT(cleared.min_separating_gap_m, 0.);
  EXPECT_GT(cleared.intervals, 1u);
}

TEST(AssemblyTiming, HoldsOccupyTheirExactOrientedFootprint)
{
  h::AssemblyTrack a{{{translation(-1., 0., 0., 0.)}}, {-1., 0., 0.}, 0., {}};
  h::AssemblyTrack b{{{translation(0., -1., 0., 1.)}}, {0., -1., 0.}, 12., {}};
  constexpr std::array<double, 2> shape{.38, .30};
  const auto parked_goal = h::assembly_pair_clearance(a, b, shape, deadline());
  EXPECT_FALSE(parked_goal.passed);
  EXPECT_EQ(parked_goal.reason, "vehicle_footprint_overlap");
  EXPECT_DOUBLE_EQ(parked_goal.time_s, 17.);
  a.plan.phases.clear();
  a.start = {.28, 0., std::acos(-1.) / 2.};
  b.delay_s = 0.;
  EXPECT_FALSE(h::assembly_pair_clearance(a, b, shape, deadline()).passed);
  a.start.x = 1.;
  const auto permanent_hold = h::assembly_pair_clearance(a, b, shape, deadline());
  EXPECT_TRUE(permanent_hold.passed) << permanent_hold.reason;
  EXPECT_GT(permanent_hold.min_separating_gap_m, 0.);
}

TEST(AssemblyTiming, RejectsAnInteriorSpinCornerSweep)
{
  constexpr std::array<double, 2> shape{.80, .30};
  auto spin = translation(0., 0., 0., 0.);
  spin.duration = 8.;
  spin.mode = h::Mode::S;
  spin.heading1[0] = std::acos(-1.) / 2.;
  const h::AssemblyTrack fixed{{}, {.60, .45, 0.}, 0., {}};
  h::AssemblyTrack spinning{{}, {0., 0., 0.}, 0., {}};
  ASSERT_TRUE(h::assembly_pair_clearance(spinning, fixed, shape, deadline()).passed);
  spinning.start.yaw = spin.heading1[0];
  ASSERT_TRUE(h::assembly_pair_clearance(spinning, fixed, shape, deadline()).passed);
  spinning.plan.phases.push_back(spin);
  const auto proof = h::assembly_pair_clearance(spinning, fixed, shape, deadline());
  EXPECT_FALSE(proof.passed);
  EXPECT_EQ(proof.reason, "vehicle_footprint_overlap");
  EXPECT_DOUBLE_EQ(proof.time_s, 4.);
}

TEST(AssemblyTiming, DeadlineAndMalformedClocksFailClosed)
{
  h::AssemblyTrack a, b;
  a.start = {-2., 0., 0.};
  b.start = {2., 0., 0.};
  constexpr std::array<double, 2> shape{.38, .30};
  EXPECT_EQ(h::assembly_pair_clearance(a, b, shape, h::Clock::now()).reason,
    "continuous_clearance_budget");
  b.delay_s = -1.;
  EXPECT_EQ(h::assembly_pair_clearance(a, b, shape, deadline()).reason,
    "invalid_assembly_track");
}

TEST(AssemblyTiming, RetimePreservesTheIndependentlyCertifiedGeometry)
{
  h::Request request;
  request.grid = std::make_shared<h::GridSnapshot>(80, 40, .25,
    fwis_planning_core::Point2d{-6., -5.}, std::vector<std::uint8_t>(80 * 40));
  request.vehicles = {{0., 0., .38, .30}};
  request.start.reference = {0., 0., 0.};
  request.goal.reference = {10., 0., 0.};
  auto drive = translation(0., 0., 10., 0.);
  drive.duration = 50.;
  const h::Plan original{{drive}};
  ASSERT_TRUE(h::certify(request, original, deadline()).executable);
  const auto retimed = h::retime_assembly_approach(request, original, deadline());
  ASSERT_TRUE(retimed);
  ASSERT_EQ(retimed->phases.size(), 1u);
  EXPECT_LT(retimed->phases[0].duration, 45.);
  EXPECT_EQ(retimed->phases[0].pieces[0].x, drive.pieces[0].x);
  EXPECT_EQ(retimed->phases[0].pieces[0].y, drive.pieces[0].y);
  EXPECT_EQ(retimed->phases[0].pieces[0].yaw, drive.pieces[0].yaw);
  EXPECT_TRUE(h::certify(request, *retimed, deadline()).executable);
}

h::AssemblySchedulePath scheduled_path(unsigned id, h::Phase phase, double seconds, double length)
{
  h::AssemblySchedulePath path;
  path.vehicle_id = id;
  path.length_m = length;
  path.task_duration_cap = 20.;
  path.track.limits.speed = 1.;
  phase.duration = seconds;
  path.track.plan.phases.push_back(std::move(phase));
  return path;
}

TEST(AssemblySchedule, SlowsACrossingWithoutHoldingAtSpawn)
{
  const auto a = scheduled_path(5, translation(-1., 0., 1., 0.), 4., 2.);
  const auto b = scheduled_path(6, translation(0., -1., 0., 1.), 4., 2.);
  const auto c = scheduled_path(8, translation(5., 5., 9., 5.), 8., 4.);
  const auto coordinated = h::schedule_assembly({c, b, a}, {.50, .34}, 20., deadline());
  ASSERT_TRUE(coordinated.schedule) << coordinated.reason;
  const auto& schedule = *coordinated.schedule;
  EXPECT_DOUBLE_EQ(schedule.duration_s, 8.);
  EXPECT_EQ(schedule.priority, (std::vector<std::uint32_t>{5, 6, 8}));
  ASSERT_EQ(schedule.timing.size(), 3u);
  EXPECT_DOUBLE_EQ(schedule.timing[0].delay_s, 0.);
  EXPECT_DOUBLE_EQ(schedule.timing[1].delay_s, 0.);
  EXPECT_DOUBLE_EQ(schedule.timing[2].delay_s, 0.);
  EXPECT_EQ(schedule.timing[1].vehicle_id, 6u);
  EXPECT_EQ(schedule.timing[1].retimed_phase, 0u);
  EXPECT_GT(schedule.timing[1].added_motion_time_s, 0.);
  ASSERT_EQ(schedule.simultaneous_conflicts.size(), 1u);
  EXPECT_EQ(schedule.simultaneous_conflicts[0].first, 5u);
  EXPECT_EQ(schedule.simultaneous_conflicts[0].second, 6u);
  ASSERT_EQ(schedule.pair_checks.size(), 3u);
  for (const auto& check : schedule.pair_checks) EXPECT_TRUE(check.proof.passed);
  EXPECT_DOUBLE_EQ(b.track.plan.phases[0].duration, 4.);
}

TEST(AssemblySchedule, RejectsExceededCapsAndSharedFinalDock)
{
  const auto a = scheduled_path(1, translation(-1., 0., 0., 0.), 4., 1.);
  const auto b = scheduled_path(2, translation(0., -1., 0., 0.), 4., 1.);
  const std::array<double, 2> shape{.50, .34};
  const auto capped = h::schedule_assembly({a, b}, shape, 3., deadline());
  EXPECT_FALSE(capped.schedule);
  EXPECT_EQ(capped.reason, "assembly_time_limit");
  const auto overlap = h::schedule_assembly({a, b}, shape, 20., deadline());
  EXPECT_FALSE(overlap.schedule);
  EXPECT_FALSE(overlap.rejected.empty());
  EXPECT_EQ(overlap.reason, "no_assembly_schedule");
  const auto cancelled = h::schedule_assembly({a, b}, shape, 20., deadline(), [] {return true;});
  EXPECT_FALSE(cancelled.schedule);
  EXPECT_EQ(cancelled.reason, "assembly_schedule_cancelled");
}

TEST(AssemblySchedule, CertifiesEveryPairOfAnIndependentFourCarFleet)
{
  std::vector<h::AssemblySchedulePath> paths;
  for (unsigned id = 1; id <= 4; ++id) {
    const double y = id;
    auto track = scheduled_path(id, translation(0., y, 2., y), 10., 2.);
    track.track.start = {0., y, 0.};
    paths.push_back(std::move(track));
  }
  constexpr std::array<double, 2> shape{.50, .34};
  const auto cleared = h::schedule_assembly(paths, shape, 20., deadline());
  ASSERT_TRUE(cleared.schedule) << cleared.reason;
  ASSERT_EQ(cleared.schedule->timing.size(), 4u);
  ASSERT_EQ(cleared.schedule->pair_checks.size(), 6u);
  for (const auto& pair : cleared.schedule->pair_checks) EXPECT_TRUE(pair.proof.passed);

  paths[3].track.plan.phases.front() = translation(0., 4., 2., 3.);
  const auto shared_dock = h::schedule_assembly(paths, shape, 20., deadline());
  EXPECT_FALSE(shared_dock.schedule);
  EXPECT_EQ(shared_dock.reason, "no_assembly_schedule");
}
}  // namespace
