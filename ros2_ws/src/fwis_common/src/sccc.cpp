#include "fwis_common/sccc.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace fwis_common::sccc
{
namespace
{
constexpr double epsilon = 1e-8;
constexpr double two_pi = 6.283185307179586;

Vector rotate(const Vector & v, double yaw) noexcept
{
  const auto c = std::cos(yaw);
  const auto s = std::sin(yaw);
  return {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
}

double norm(const Vector & v) noexcept {return std::hypot(v[0], v[1]);}
bool finite(const Vector & v) noexcept
{
  return std::all_of(v.begin(), v.end(), [](double x) {return std::isfinite(x);});
}

double penalty(double error, double soft, double saturation) noexcept
{
  return std::clamp((error - soft) / (saturation - soft), 0., 1.);
}

bool at_rest(const Observation & obs, const Policy & p) noexcept
{
  return obs.commanded_stop && norm(obs.twist) <= p.stop_speed && std::abs(obs.twist[2]) <= p.stop_yaw_rate;
}
}  // namespace

void Policy::validate() const
{
  for (auto value : {period, state_timeout, max_skew, stable_time, switch_timeout, settle_time, extra_wait,
    stop_speed, stop_yaw_rate, final_timeout, position_limit, heading_limit, pair_limit, alpha_min,
    alpha_rate, speed, yaw_rate, acceleration, yaw_acceleration, wheelbase, track, wheel_speed}) {
    if (!std::isfinite(value) || value <= 0.) {
      throw std::invalid_argument("SCCC limits and timing must be finite and positive");
    }
  }
  for (auto value : {kc, kv, correction_max, correction_ratio}) {
    if (!std::isfinite(value) || value < 0.) {
      throw std::invalid_argument("invalid SCCC coupling parameters");
    }
  }
  if (alpha_min > 1. || correction_ratio > 1. || max_skew > state_timeout || period * 2. > state_timeout) {
    throw std::invalid_argument("invalid SCCC rate or state window");
  }
}

Errors errors(const Reference & ref, const Observations & obs, std::size_t count, double alpha) noexcept
{
  Errors result;
  Fleet e{}, v{};
  for (std::size_t i = 0; i < count; ++i) {
    const auto ref_v = rotate(ref.twist[i], ref.pose[i][2]);
    const auto obs_v = rotate(obs[i].twist, obs[i].pose[2]);
    for (std::size_t k = 0; k < 2; ++k) {
      e[i][k] = ref.pose[i][k] - obs[i].pose[k];
      v[i][k] = alpha * ref_v[k] - obs_v[k];
    }
    result.position = std::max(result.position, norm(e[i]));
    result.heading = std::max(result.heading, std::abs(std::remainder(ref.pose[i][2] - obs[i].pose[2], two_pi)));
  }
  for (std::size_t i = 0; i < count; ++i) {
    for (std::size_t j = i + 1; j < count; ++j) {
      const double ex = e[i][0] - e[j][0], ey = e[i][1] - e[j][1];
      result.relative = std::max(result.relative, std::hypot(ex, ey));
      const auto distance = [](const Vector & a, const Vector & b) {return std::hypot(a[0]-b[0], a[1]-b[1]);};
      result.distance = std::max(result.distance, std::abs(distance(obs[i].pose, obs[j].pose) -
        distance(ref.pose[i], ref.pose[j])));
      for (std::size_t k = 0; k < 2; ++k) {
        const double dp = (e[i][k] - e[j][k]) / double(count - 1);
        const double dv = (v[i][k] - v[j][k]) / double(count - 1);
        result.differential_position[i][k] += dp;
        result.differential_position[j][k] -= dp;
        result.differential_velocity[i][k] += dv;
        result.differential_velocity[j][k] -= dv;
      }
    }
  }
  return result;
}

double compatibility(const Fleet & positions, const Fleet & world_velocity, std::size_t count) noexcept
{
  if (count < 2) {return 0.;}
  Vector p{}, v{};
  for (std::size_t i = 0; i < count; ++i) {
    for (std::size_t k = 0; k < 2; ++k) {
      p[k] += positions[i][k] / double(count);
      v[k] += world_velocity[i][k] / double(count);
    }
  }
  double numerator = 0., denominator = 0.;
  for (std::size_t i = 0; i < count; ++i) {
    const double x = positions[i][0] - p[0], y = positions[i][1] - p[1];
    numerator += x * (world_velocity[i][1] - v[1]) - y * (world_velocity[i][0] - v[0]);
    denominator += x*x + y*y;
  }
  const double turn = denominator > epsilon ? numerator / denominator : 0.;
  double result = 0.;
  for (std::size_t i = 0; i < count; ++i) {
    result = std::max(result, std::hypot(world_velocity[i][0] - v[0] + turn * (positions[i][1] - p[1]),
                                        world_velocity[i][1] - v[1] - turn * (positions[i][0] - p[0])));
  }
  return result;
}

Vector correction(Mode mode, const Vector & nominal, double yaw, const Vector & world,
                  double maximum, double ratio) noexcept
{
  if (mode == Mode::S) {return {};}
  const auto cap = std::min(maximum, ratio * norm(nominal));
  auto body = rotate(world, -yaw);
  if (mode == Mode::A) {
    if (std::abs(nominal[0]) <= epsilon) {return {};}
    const auto vx = std::clamp(body[0], -cap, cap);
    return {vx, 0., nominal[2] / nominal[0] * vx};
  }
  const auto magnitude = norm(body);
  if (magnitude > cap) {
    body[0] *= cap / magnitude;
    body[1] *= cap / magnitude;
  }
  return {body[0], body[1], 0.};
}

bool Frame::drive(double now) const noexcept
{
  return (state == State::Running || state == State::Release) && now >= release && phase_at(now) < end;
}

double Frame::phase_at(double now) const noexcept
{
  if (state == State::Release) {
    if (now < release) {return std::min(release_phase, phase + std::max(0., now - stamp));}
    return std::min(end, release_phase + rate * (now - release));
  }
  if (state == State::Running) {
    return std::min(end, phase + rate * std::max(0., now - stamp));
  }
  return phase;
}

Coordinator::Coordinator(std::vector<Segment> segments, std::size_t count, double epoch, Policy policy)
: segments_(std::move(segments)), count_(count), epoch_(epoch), policy_(policy)
{
  policy_.validate();
  if (segments_.empty() || count_ < 2 || count_ > max_vehicles || !std::isfinite(epoch_)) {
    throw std::invalid_argument("invalid SCCC schedule or fleet size");
  }
  double start = 0.;
  for (const auto & segment : segments_) {
    if (!std::isfinite(segment.start) || std::abs(segment.start - start) > epsilon ||
        !std::isfinite(segment.end) || segment.end <= start ||
        static_cast<unsigned>(segment.mode) > 2) {
      throw std::invalid_argument("invalid SCCC segment boundary");
    }
    start = segment.end;
  }
  frame_.mode = segments_.front().mode;
  frame_.end = segments_.front().end;
}

Frame Coordinator::stop(std::string_view reason) noexcept
{
  frame_.state = State::Fault;
  frame_.fault = reason;
  frame_.rate = 0.;
  frame_.request = -1;
  frame_.correction_world = {};
  return frame_;
}

void Coordinator::enter(std::size_t index, double now, bool final) noexcept
{
  const auto & segment = segments_[index];
  const auto gate = frame_.gate + 1;
  frame_ = {};
  frame_.state = final ? State::FinalStop : State::Stopping;
  frame_.gate = gate;
  frame_.segment = index;
  frame_.stamp = now;
  frame_.phase = final ? segment.end : segment.start;
  frame_.end = segment.end;
  frame_.mode = segment.mode;
  gate_begin_ = now;
  nominal_end_ = now + (segment.stationary && !final ? segment.end - segment.start : 0.);
  stopped_since_ = {};
  confirmed_since_ = {};
  filtered_velocity_ = {};
}

Frame Coordinator::step(double now, const Observations & obs, const Sampler & sample, bool geometry_clear)
{
  if (frame_.state == State::Fault || frame_.state == State::Complete) {return frame_;}
  if (!std::isfinite(now) || (last_stamp_ && (now < *last_stamp_ || now - *last_stamp_ > policy_.state_timeout))) {
    return stop("sccc_clock_jump");
  }
  const double dt = last_stamp_ ? now - *last_stamp_ : policy_.period;
  if (dt <= epsilon) {return frame_;}
  if (!last_stamp_) {
    gate_begin_ = now;
    const auto & first = segments_.front();
    nominal_end_ = epoch_ + (first.stationary ? first.end : 0.);
  }
  last_stamp_ = now;
  double earliest = now, latest = 0.;
  for (std::size_t i = 0; i < count_; ++i) {
    const auto & car = obs[i];
    if (!finite(car.pose) || !finite(car.twist) || !std::isfinite(car.stamp) || !std::isfinite(car.mode_stamp) ||
        car.mode < 0 || car.mode > 2 || now - car.stamp > policy_.state_timeout || now - car.stamp < -policy_.max_skew ||
        now - car.mode_stamp > policy_.state_timeout || now - car.mode_stamp < -policy_.max_skew) {
      return stop("sccc_stale_member");
    }
    earliest = std::min(earliest, car.stamp);
    latest = std::max(latest, car.stamp);
  }
  if (latest - earliest > policy_.max_skew + epsilon) {return stop("sccc_state_skew");}
  if (!geometry_clear) {return stop("sccc_payload_or_body_clearance");}

  if (frame_.state == State::Release && now >= frame_.release) {
    last_reference_ = sample(frame_.segment, frame_.release_phase);
    last_rate_ = frame_.rate;
    frame_.phase = frame_.phase_at(now);
    frame_.stamp = now;
    frame_.state = State::Running;
  }
  if (frame_.state == State::Running) {
    const double next = frame_.phase_at(now);
    if (next + epsilon < frame_.end) {
      frame_.phase = next;
      frame_.stamp = now;
      run(now, dt, obs, sample);
      return frame_;
    }
    if (frame_.segment + 1 == segments_.size()) {enter(frame_.segment, now, true);}
    else {enter(frame_.segment + 1, now);}
  }

  const auto & segment = segments_[frame_.segment];
  const bool final = frame_.state == State::FinalStop;
  const bool released = frame_.state == State::Release;
  const double boundary = final ? segment.end : segment.start;
  frame_.error = errors(sample(frame_.segment, boundary), obs, count_, 0.);
  if (frame_.error.position > policy_.position_limit || frame_.error.heading > policy_.heading_limit ||
      frame_.error.distance > policy_.pair_limit) {
    return stop("sccc_boundary_geometry");
  }
  bool all_stopped = true, all_ready = true;
  for (std::size_t i = 0; i < count_; ++i) {
    const auto & car = obs[i];
    if (!at_rest(car, policy_)) {stopped_since_[i].reset();}
    else if (!stopped_since_[i]) {stopped_since_[i] = car.stamp;}
    const bool stopped = stopped_since_[i] && car.stamp - *stopped_since_[i] + epsilon >= policy_.stable_time;
    all_stopped &= stopped;
    const bool confirmed = frame_.request >= 0 && car.mode == frame_.request && !car.switching &&
      car.acknowledged_mode == frame_.request && car.mode_stamp > frame_.request_since + epsilon &&
      car.acknowledged_at + epsilon >= frame_.request_since && car.acknowledged_at <= car.mode_stamp + epsilon;
    if (!confirmed || !stopped) {confirmed_since_[i].reset();}
    else if (!confirmed_since_[i]) {confirmed_since_[i] = car.mode_stamp;}
    frame_.ready[i] = confirmed_since_[i] && car.mode_stamp - *confirmed_since_[i] + epsilon >= policy_.settle_time;
    all_ready &= frame_.ready[i];
    if (!confirmed && frame_.request >= 0 && now - frame_.request_since > policy_.switch_timeout) {
      return stop("sccc_mode_confirmation_timeout");
    }
  }
  if (final) {
    if (all_stopped) {frame_.state = State::Complete;}
    else if (now - gate_begin_ > policy_.final_timeout) {return stop("sccc_final_stop_timeout");}
    frame_.stamp = now;
    return frame_;
  }
  if (released) {
    if (!all_ready) {return stop("sccc_readiness_lost_before_release");}
    frame_.phase = frame_.phase_at(now);
    frame_.stamp = now;
    return frame_;
  }
  if (now > nominal_end_ + policy_.extra_wait) {return stop("sccc_prepare_deadline");}
  if (frame_.request < 0 && all_stopped) {
    frame_.request = static_cast<int>(segment.mode);
    frame_.request_since = now;
    frame_.state = State::Preparing;
  }
  frame_.phase = segment.stationary ? std::min(segment.end, segment.start +
    std::max(0., now - std::max(epoch_, gate_begin_))) : segment.start;
  frame_.stamp = now;
  if (!all_ready || now + policy_.period < nominal_end_) {return frame_;}
  if (segment.stationary) {
    if (frame_.segment + 1 == segments_.size()) {
      if (now >= nominal_end_) {enter(frame_.segment, now, true);}
      return frame_;
    }
    const auto & next = segments_[frame_.segment + 1];
    if (next.stationary || next.mode != segment.mode) {
      if (now >= nominal_end_) {enter(frame_.segment + 1, now);}
      return frame_;
    }
    ++frame_.segment;
    frame_.end = next.end;
  }
  frame_.state = State::Release;
  frame_.release = std::max(nominal_end_, now + policy_.period);
  frame_.release = std::max(frame_.release, epoch_);
  if (frame_.release > nominal_end_ + policy_.extra_wait + epsilon) {return stop("sccc_prepare_deadline");}
  frame_.release_phase = segments_[frame_.segment].start;
  frame_.rate = frame_.goal_rate = 1.;
  return frame_;
}

void Coordinator::run(double now, double dt, const Observations & obs, const Sampler & sample)
{
  frame_.request = -1;
  frame_.ready = {};
  double observation_stamp = now;
  for (std::size_t i = 0; i < count_; ++i) {
    if (obs[i].mode != static_cast<int>(frame_.mode) || obs[i].switching) {
      stop("sccc_unconfirmed_motion_mode");
      return;
    }
    observation_stamp = std::min(observation_stamp, obs[i].stamp);
  }
  const auto & segment = segments_[frame_.segment];
  const auto measured_phase = std::max(segment.start, frame_.phase - frame_.rate * (now - observation_stamp));
  const auto current = sample(frame_.segment, frame_.phase);
  frame_.error = errors(sample(frame_.segment, measured_phase), obs, count_, frame_.rate);
  const double yaw_penalty = penalty(frame_.error.heading, .034906585, .104719755);
  if (frame_.error.position > policy_.position_limit || frame_.error.distance > policy_.pair_limit ||
    (frame_.mode == Mode::O && frame_.error.heading > policy_.heading_limit)) {
    stop("sccc_tracking_geometry");
    return;
  }
  const double stress = frame_.mode == Mode::S ? yaw_penalty : std::max({
    penalty(frame_.error.position, .02, .06), penalty(frame_.error.relative, .008, .025),
    penalty(frame_.error.distance, .006, .020), frame_.mode == Mode::A ? yaw_penalty : 0.});
  frame_.goal_rate = 1. - (1. - policy_.alpha_min) * stress;
  double candidate = std::clamp(frame_.goal_rate, frame_.rate - policy_.alpha_rate * dt,
    frame_.rate + policy_.alpha_rate * dt);
  // A fixed scaling preserves the certified reference envelope. Vary it only
  // when the actual reference increment still fits every member's limits.
  for (int trial = 0; trial < 6 && !reference_increment(current, candidate, dt); ++trial) {
    candidate = .5 * (candidate + frame_.rate);
  }
  if (reference_increment(current, candidate, dt)) {frame_.rate = candidate;}
  last_reference_ = current;
  last_rate_ = frame_.rate;
  frame_.correction_world = {};
  if (policy_.coupling && frame_.mode != Mode::S) {
    const auto lowpass = dt / (.10 + dt);
    for (std::size_t i = 0; i < count_; ++i) {
      for (std::size_t k = 0; k < 2; ++k) {
        auto & value = filtered_velocity_[i][k];
        value += lowpass * (frame_.error.differential_velocity[i][k] - value);
        frame_.correction_world[i][k] = policy_.kc * frame_.error.differential_position[i][k] + policy_.kv * value;
      }
    }
  }
}

bool Coordinator::reference_increment(const Reference & current, double rate, double dt) const noexcept
{
  for (std::size_t i = 0; i < count_; ++i) {
    const auto & u = current.twist[i];
    const auto & last = last_reference_.twist[i];
    if (rate * norm(u) > policy_.speed + epsilon || rate * std::abs(u[2]) > policy_.yaw_rate + epsilon ||
        std::hypot(rate*u[0]-last_rate_*last[0], rate*u[1]-last_rate_*last[1]) > policy_.acceleration*dt + epsilon ||
        std::abs(rate*u[2]-last_rate_*last[2]) > policy_.yaw_acceleration*dt + epsilon) {
      return false;
    }
    for (double x : {-policy_.wheelbase / 2., policy_.wheelbase / 2.}) {
      for (double y : {-policy_.track / 2., policy_.track / 2.}) {
        if (rate * std::hypot(u[0]-y*u[2], u[1]+x*u[2]) > policy_.wheel_speed + epsilon) {return false;}
      }
    }
  }
  return true;
}
}  // namespace fwis_common::sccc
