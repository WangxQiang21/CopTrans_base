#include "fwis_hybrid_joint/assembly_timing.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>

namespace fwis_hybrid_joint {
namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double clearance_resolution_s = .008;

bool finite_pose(Pose2d p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw);
}

bool nonnegative(double value)
{
  return std::isfinite(value) && value >= 0.;
}

bool expired(Clock::time_point deadline, const Cancel& cancel)
{
  return Clock::now() >= deadline || (cancel && cancel());
}

double rectangular_gap(Pose2d a, Pose2d b, double half_length, double half_width)
{
  const double c = std::cos(a.yaw), s = std::sin(a.yaw);
  const double u = std::cos(b.yaw), v = std::sin(b.yaw);
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double parallel = std::abs(c * u + s * v);
  const double crossed = std::abs(c * v - s * u);
  const double longitudinal = half_length * (1. + parallel) + half_width * crossed;
  const double lateral = half_width * (1. + parallel) + half_length * crossed;
  return std::max({
    std::abs(dx * c + dy * s) - longitudinal, std::abs(dx * s - dy * c) - lateral,
    std::abs(dx * u + dy * v) - longitudinal, std::abs(dx * v - dy * u) - lateral});
}

struct Segment {
  const Phase* phase{};
  double start{};
  double point_speed{};
  Pose2d stationary{};

  Pose2d pose(const Request& request, double at) const
  {
    return phase ? evaluate_phase(request, *phase, at - start).bodies[0].pose : stationary;
  }
};

struct Timeline {
  std::vector<double> edges;
  std::vector<Segment> moving;
  Segment before, after;

  bool load(const AssemblyTrack& track, const Request& request, double radius,
            Clock::time_point deadline, const Cancel& cancel)
  {
    if (!nonnegative(track.delay_s) || !nonnegative(track.limits.speed) ||
      !nonnegative(track.limits.spin_speed) || !nonnegative(track.limits.yaw_rate))
    {
      return false;
    }
    edges.push_back(track.delay_s);
    if (track.plan.phases.empty()) {
      before.stationary = after.stationary = track.start;
      return finite_pose(track.start);
    }
    for (const auto& phase : track.plan.phases) {
      if (expired(deadline, cancel)) {
        return false;
      }
      const double start = edges.back(), end = start + phase.duration;
      if (!std::isfinite(end) || !(end > start) || phase.pieces.empty() ||
        (phase.mode != Mode::A && phase.mode != Mode::O && phase.mode != Mode::S) ||
        (phase.kind != Kind::Motion && phase.kind != Kind::Prepare && phase.kind != Kind::Hold) ||
        (phase.cruise_ramp_fraction != 0. && !supported_cruise_ramp(phase.cruise_ramp_fraction)))
      {
        return false;
      }
      double rate = 0.;
      if (phase.kind == Kind::Motion) {
        switch (phase.mode) {
          case Mode::A:
            rate = track.limits.speed + radius * track.limits.yaw_rate;
            break;
          case Mode::O:
            rate = track.limits.speed;
            break;
          case Mode::S:
            rate = radius * track.limits.spin_speed;
            break;
        }
      }
      if (!std::isfinite(rate)) {
        return false;
      }
      moving.push_back({&phase, start, std::nextafter(rate, inf), {}});
      edges.push_back(end);
    }
    const auto& first = track.plan.phases.front();
    const auto& last = track.plan.phases.back();
    before.stationary = evaluate_phase(request, first, 0.).bodies[0].pose;
    after.stationary = evaluate_phase(request, last, last.duration).bodies[0].pose;
    return finite_pose(before.stationary) && finite_pose(after.stationary);
  }

  const Segment& segment(double at) const
  {
    if (at < edges.front()) {
      return before;
    }
    if (at >= edges.back()) {
      return after;
    }
    return moving[std::upper_bound(edges.begin(), edges.end(), at) - edges.begin() - 1];
  }
};

// Match the eighth-order Gauss-Legendre length estimate used by assembly
// scheduling. It is a scheduling bound only; all shortened clocks are audited.
double translation_length(const Phase& phase)
{
  constexpr std::array<double, 8> nodes{
    .019855071751231912, .10166676129318664, .2372337950418355, .40828267875217511,
    .59171732124782483, .7627662049581645, .89833323870681336, .98014492824876809};
  constexpr std::array<double, 8> weights{
    .050614268145188344, .11119051722668717, .15685332293894352, .18134189168918088,
    .18134189168918088, .15685332293894352, .11119051722668717, .050614268145188344};
  auto derivative = [](const Quintic& coordinate, double station) {
      std::array<double, 5> control{};
      for (std::size_t j = 0; j < control.size(); ++j) {
        control[j] = 5. * (coordinate[j + 1] - coordinate[j]);
      }
      for (auto remaining = control.size() - 1; remaining > 0; --remaining) {
        for (std::size_t j = 0; j < remaining; ++j) {
          control[j] = (1. - station) * control[j] + station * control[j + 1];
        }
      }
      return control.front();
    };
  double length = 0.;
  for (const auto& piece : phase.pieces) {
    for (std::size_t j = 0; j < nodes.size(); ++j) {
      length += weights[j] * std::hypot(derivative(piece.x, nodes[j]), derivative(piece.y, nodes[j]));
    }
  }
  return length;
}
}  // namespace

AssemblyPairProof assembly_pair_clearance(
  const AssemblyTrack& first, const AssemblyTrack& second, std::array<double, 2> shape,
  Clock::time_point deadline, const Cancel& cancel)
{
  AssemblyPairProof result;
  if (expired(deadline, cancel)) {
    result.reason = "continuous_clearance_budget";
    return result;
  }
  if (!nonnegative(shape[0]) || !nonnegative(shape[1]) || shape[0] == 0. || shape[1] == 0.) {
    result.reason = "invalid_assembly_track";
    return result;
  }
  const double half_length = shape[0] / 2., half_width = shape[1] / 2.;
  const double radius = std::nextafter(std::hypot(half_length, half_width), inf);
  Request request;
  request.vehicles = {{0., 0., shape[0], shape[1]}};
  Timeline a, b;
  try {
    if (!a.load(first, request, radius, deadline, cancel) ||
      !b.load(second, request, radius, deadline, cancel))
    {
      result.reason = expired(deadline, cancel) ? "continuous_clearance_budget" : "invalid_assembly_track";
      return result;
    }
    std::vector<double> times{0.};
    times.insert(times.end(), a.edges.begin(), a.edges.end());
    times.insert(times.end(), b.edges.begin(), b.edges.end());
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());
    if (times.size() == 1) {
      times.push_back(times.front());
    }
    double lower = inf;
    std::vector<std::array<double, 2>> work;
    for (auto i = times.size() - 1; i > 0; --i) {
      const double left = times[i - 1], right = times[i];
      const auto& first_segment = a.segment(left);
      const auto& second_segment = b.segment(left);
      const double rate = std::nextafter(first_segment.point_speed + second_segment.point_speed, inf);
      work.push_back({left, right});
      while (!work.empty()) {
        const auto [lo, hi] = work.back();
        work.pop_back();
        const double mid = lo + (hi - lo) / 2.;
        if (expired(deadline, cancel)) {
          result.reason = "continuous_clearance_budget";
          result.time_s = mid;
          return result;
        }
        const auto qa = first_segment.pose(request, mid), qb = second_segment.pose(request, mid);
        if (!finite_pose(qa) || !finite_pose(qb)) {
          result.reason = "invalid_assembly_track";
          return result;
        }
        const double gap = rectangular_gap(qa, qb, half_length, half_width);
        const double scale = 1. + std::abs(qa.x) + std::abs(qa.y) + std::abs(qb.x) + std::abs(qb.y) +
          std::abs(qa.yaw) + std::abs(qb.yaw) + shape[0] + shape[1] + hi * rate;
        const double guard = 1e-9 + 128. * std::numeric_limits<double>::epsilon() * scale;
        ++result.intervals;
        if (gap <= guard) {
          result.reason = "vehicle_footprint_overlap";
          result.time_s = mid;
          return result;
        }
        const double clearance = gap - std::max(mid - lo, hi - mid) * rate - guard;
        if (clearance > 0.) {
          lower = std::min(lower, clearance);
        } else if (hi - lo <= clearance_resolution_s || mid <= lo || mid >= hi) {
          result.reason = "continuous_clearance_unresolved";
          result.time_s = mid;
          return result;
        } else {
          work.push_back({mid, hi});
          work.push_back({lo, mid});
        }
      }
    }
    result.passed = true;
    result.min_separating_gap_m = lower;
  } catch (const std::exception&) {
    result.reason = "invalid_assembly_track";
  }
  return result;
}

std::optional<Plan> retime_assembly_approach(
  const Request& request, const Plan& input, Clock::time_point deadline, const Cancel& cancel)
{
  if (request.vehicles.size() != 1 || request.cargo || !nonnegative(request.limits.speed) ||
    request.limits.speed == 0. || expired(deadline, cancel))
  {
    return {};
  }
  std::optional<std::size_t> longest;
  for (std::size_t i = 0; i < input.phases.size(); ++i) {
    const auto& phase = input.phases[i];
    if (phase.kind == Kind::Motion && phase.mode != Mode::S && phase.duration >= 24. &&
      (!longest || phase.duration > input.phases[*longest].duration))
    {
      longest = i;
    }
  }
  if (!longest) {
    return {};
  }
  const auto& phase = input.phases[*longest];
  const double minimum = std::max(
    request.limits.min_motion_duration, translation_length(phase) / request.limits.speed);
  Plan trial = input;
  auto& candidate = trial.phases[*longest];
  auto check = [&](double duration, double ramp) {
      if (expired(deadline, cancel)) {
        return false;
      }
      candidate.duration = duration;
      candidate.cruise_ramp_fraction = ramp;
      const auto probe_end = std::min(deadline, Clock::now() + std::chrono::milliseconds(600));
      return certify(request, trial, probe_end, cancel).executable;
    };
  double best_time = phase.duration, best_ramp = phase.cruise_ramp_fraction;
  const std::array<double, 6> ramps{best_ramp, 1. / 32., 1. / 16., 1. / 8., 1. / 64., 0.};
  for (auto it = ramps.begin(); it != ramps.end() && !expired(deadline, cancel); ++it) {
    if (std::find(ramps.begin(), it, *it) != it) {
      continue;
    }
    const double shorter = best_time - .25;
    if (!(shorter > minimum) || !check(shorter, *it)) {
      continue;
    }
    best_time = shorter;
    best_ramp = *it;
    double lo = minimum, hi = shorter;
    for (int i = 0; i < 7 && hi - lo >= .25 && !expired(deadline, cancel); ++i) {
      const double mid = lo + (hi - lo) / 2.;
      if (check(mid, *it)) {
        best_time = hi = mid;
      } else {
        lo = mid;
      }
    }
  }
  if (best_time >= phase.duration || (cancel && cancel())) {
    return {};
  }
  candidate.duration = best_time;
  candidate.cruise_ramp_fraction = best_ramp;
  return trial;
}

}  // namespace fwis_hybrid_joint
