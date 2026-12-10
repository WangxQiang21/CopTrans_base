#pragma once

#include "fwis_common/sccc.hpp"
#include <fwis_v3_msgs/msg/hybrid_control_phase.hpp>
#include <algorithm>
#include <cmath>
#include <utility>

namespace hybrid_ros
{
namespace sccc = fwis_common::sccc;
using ControlPhase = fwis_v3_msgs::msg::HybridControlPhase;

class TransportSync
{
public:
  TransportSync(Context context, std::shared_ptr<const hj::Plan> plan, double epoch, sccc::Policy policy)
  : context_(std::move(context)), plan_(std::move(plan)), policy_(policy),
    schedule_(make_schedule(*plan_)), engine_(schedule_, context_.ids.size(), epoch, policy_),
    collision_(*context_.request.grid, context_.request.vehicles, context_.request.cargo)
  {
    const auto & cargo = context_.request.cargo;
    for (const auto & pt : context_.request.cargo_polygon) {
      if (!cargo || std::abs(pt.x - (*cargo)[0]) > (*cargo)[2] / 2. ||
          std::abs(pt.y - (*cargo)[1]) > (*cargo)[3] / 2.) {
        throw std::invalid_argument("SCCC live map guard requires the cargo outline inside its collision box");
      }
    }
  }

  void observe(std::size_t index, const Json::Value & value)
  {
    if (value.isNull()) {return;}
    auto vector = [&value](const char * name) {
        const auto & array = value[name];
        if (!array.isArray() || array.size() != 3) {throw std::invalid_argument("invalid SCCC feedback vector");}
        return sccc::Vector{array[0].asDouble(), array[1].asDouble(), array[2].asDouble()};
      };
    const sccc::Observation state{vector("pose"), vector("twist"), value["state_stamp"].asDouble(),
      value["mode_stamp"].asDouble(), value["acknowledged_at"].asDouble(), value["mode"].asInt(),
      value["acknowledged_mode"].asInt(), value["commanded_stop"].asBool(), value["switching"].asBool()};
    auto & history = observations_[index];
    if (history.latest && state.stamp < history.latest->stamp) {return;}
    if (!history.latest || state.stamp > history.latest->stamp) {history.previous = history.latest;}
    if (history.latest && state.mode_stamp < history.latest->mode_stamp) {return;}
    history.latest = state;
  }

  std::optional<sccc::Frame> step(double now)
  {
    if (now <= last_step_) {return {};}
    auto aligned = snapshot();
    if (!aligned) {return {};}
    last_step_ = now;
    return engine_.step(now, *aligned, [this](std::size_t index, double phase) {
      const auto sampled = hj::evaluate_phase(context_.request, plan_->phases[index], phase - schedule_[index].start);
      sccc::Reference ref;
      for (std::size_t i = 0; i < context_.ids.size(); ++i) {
        const auto & b = sampled.bodies[i];
        ref.pose[i] = {b.pose.x, b.pose.y, b.pose.yaw};
        ref.twist[i] = {b.vx, b.vy, b.wz};
      }
      return ref;
    }, clear(*aligned));
  }

  double last_step() const noexcept {return last_step_;}

  ControlPhase message(const sccc::Frame & frame, const rclcpp::Time & stamp,
    const builtin_interfaces::msg::Time & epoch, const std::string & hash)
  {
    ControlPhase wire;
    wire.plan_id = context_.id;
    wire.model_sha256 = hash;
    wire.start = epoch;
    wire.stamp = stamp;
    wire.valid_until = stamp + rclcpp::Duration::from_seconds(policy_.state_timeout);
    wire.tick_seq = ++tick_seq_;
    wire.gate = frame.gate;
    wire.segment = frame.segment;
    wire.state = static_cast<unsigned>(frame.state);
    wire.mode = static_cast<unsigned>(frame.mode);
    wire.requested_mode = frame.request;
    wire.phase = frame.phase;
    wire.phase_end = frame.end;
    wire.alpha = frame.rate;
    wire.release_s = frame.release;
    wire.release_phase = frame.release_phase;
    wire.request_s = frame.request_since;
    for (std::size_t i = 0; i < context_.ids.size(); ++i) {
      wire.vehicle_ids[i] = context_.ids[i];
      if (frame.ready[i]) {wire.ready_mask |= 1u << i;}
      wire.correction_xy[2*i] = frame.correction_world[i][0];
      wire.correction_xy[2*i+1] = frame.correction_world[i][1];
    }
    return wire;
  }

private:
  struct History {std::optional<sccc::Observation> previous, latest;};
  static std::vector<sccc::Segment> make_schedule(const hj::Plan & plan)
  {
    std::vector<sccc::Segment> schedule;
    schedule.reserve(plan.phases.size());
    double start = 0.;
    for (const auto & phase : plan.phases) {
      schedule.push_back({start, start + phase.duration, static_cast<sccc::Mode>(phase.mode),
        phase.kind != hj::Kind::Motion});
      start += phase.duration;
    }
    return schedule;
  }

  std::optional<sccc::Observations> snapshot() const
  {
    double stamp = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < context_.ids.size(); ++i) {
      if (!observations_[i].latest) {return {};}
      stamp = std::min(stamp, observations_[i].latest->stamp);
    }
    sccc::Observations result{};
    for (std::size_t i = 0; i < context_.ids.size(); ++i) {
      const auto & history = observations_[i];
      auto & car = result[i];
      car = *history.latest;
      if (car.stamp == stamp) {continue;}
      if (history.previous && history.previous->stamp <= stamp) {
        const auto & before = *history.previous;
        const double fraction = (stamp - before.stamp) / (car.stamp - before.stamp);
        for (std::size_t k = 0; k < 3; ++k) {
          const auto delta = car.pose[k] - before.pose[k];
          car.pose[k] = before.pose[k] + fraction * (k == 2 ? std::remainder(delta, 2.*M_PI) : delta);
          car.twist[k] = before.twist[k] + fraction * (car.twist[k] - before.twist[k]);
        }
        car.stamp = stamp;
      } else if (car.stamp - stamp > policy_.max_skew + 1e-8) {return {};}
    }
    return result;
  }

  bool clear(const sccc::Observations & obs) const
  {
    const auto & mounts = context_.request.vehicles;
    double x = 0., y = 0., dx = 0., dy = 0.;
    std::array<double, sccc::max_vehicles> headings{};
    for (std::size_t i = 0; i < mounts.size(); ++i) {
      x += obs[i].pose[0]; y += obs[i].pose[1];
      dx += mounts[i][0]; dy += mounts[i][1];
      headings[i] = obs[i].pose[2];
    }
    x /= mounts.size(); y /= mounts.size(); dx /= mounts.size(); dy /= mounts.size();
    double cross = 0., dot = 0.;
    for (std::size_t i = 0; i < mounts.size(); ++i) {
      const double a = mounts[i][0] - dx, b = mounts[i][1] - dy;
      const double px = obs[i].pose[0] - x, py = obs[i].pose[1] - y;
      cross += a*py - b*px;
      dot += a*px + b*py;
    }
    if (!(std::hypot(dot, cross) > 1e-9)) {return false;}
    const auto yaw = std::atan2(cross, dot);
    const auto c = std::cos(yaw), s = std::sin(yaw);
    const auto ref = hj::Pose2d{x - c*dx + s*dy, y - s*dx - c*dy, yaw};
    double residual = 0.;
    for (std::size_t i = 0; i < mounts.size(); ++i) {
      const auto px = ref.x + c*mounts[i][0] - s*mounts[i][1];
      const auto py = ref.y + s*mounts[i][0] + c*mounts[i][1];
      residual = std::max(residual, std::hypot(px - obs[i].pose[0], py - obs[i].pose[1]));
    }
    return collision_.check(ref, headings.data(), mounts.size(), residual).reason ==
      fwis_planning_core::CollisionReason::clear;
  }

  Context context_;
  std::shared_ptr<const hj::Plan> plan_;
  sccc::Policy policy_;
  std::vector<sccc::Segment> schedule_;
  sccc::Coordinator engine_;
  fwis_planning_core::CollisionKernel collision_;
  std::array<History, sccc::max_vehicles> observations_;
  double last_step_{};
  uint64_t tick_seq_{};
};
}  // namespace hybrid_ros
