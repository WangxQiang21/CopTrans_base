#include "fwis_control/tracking_core.hpp"

#include <algorithm>
#include <cmath>

namespace
{

using fwis_control::Configuration;
using fwis_control::Feedback;
using fwis_control::Mode;
using fwis_control::Pose;
using fwis_control::Twist;

Pose pose_at(const double * values, int index)
{
  const auto * pose = values + 3 * index;
  return {pose[0], pose[1], pose[2]};
}

Twist rotate(Twist velocity, double yaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return {c * velocity.vx - s * velocity.vy, s * velocity.vx + c * velocity.vy, velocity.wz};
}

}  // namespace

// Row-major arrays at the Gazebo adapter boundary: two chassis poses,
// two chassis twists, and the shared nonlinear gains in profile order.
extern "C" bool fwis_paired_tracking_command(
  int motion_mode, const double * reference, const double * observed, const double * feedforward,
  const double * gains, double max_speed, double max_yaw_rate, double switch_radius,
  double high_steer_speed, double high_steer_angle, double wheelbase, double track, double * output)
{
  const auto finite = [](const double * row) {
      return std::all_of(row, row + 6, [](double value) {return std::isfinite(value);});
    };
  if (!fwis_control::valid_mode(motion_mode) ||
    !finite(reference) || !finite(observed) || !finite(feedforward))
  {
    return false;
  }
  const auto mode = static_cast<Mode>(motion_mode);
  Configuration config;
  config.nonlinear = {gains[0], gains[1], gains[2], gains[3], gains[4]};
  Feedback feedback(config, false);
  // Nonlinear Feedback has no time-dependent or integral state.
  const std::array<Pose, 2> measured{pose_at(observed, 0), pose_at(observed, 1)};
  std::array<Twist, 2> commands{};
  for (std::size_t car = 0; car < commands.size(); ++car) {
    const auto * velocity = feedforward + 3 * car;
    const Twist twist{velocity[0], velocity[1], velocity[2]};
    commands[car] = feedback.update(
      {0., pose_at(reference, car), twist, mode}, {measured[car], {}, 0., mode, 0.}, 0., 1.);
    if (!commands[car].finite()) {
      return false;
    }
  }
  const double steering_tangent = std::tan(high_steer_angle);
  if (mode == Mode::Oblique) {
    // One translational command at the rigid reference center. Independent
    // feedback at the two supports would request different world velocities.
    const auto first = rotate(commands[0], measured[0].yaw);
    const auto second = rotate(commands[1], measured[1].yaw);
    const Twist world{(first.vx + second.vx) * .5, (first.vy + second.vy) * .5, 0.};
    commands = {};
    if (world.speed() > 1e-12) {
      double speed_cap = max_speed;
      for (std::size_t car = 0; car < commands.size(); ++car) {
        commands[car] = rotate(world, -measured[car].yaw);
        const auto & command = commands[car];
        if (high_steer_speed > 0. && std::abs(command.vy) > steering_tangent * std::abs(command.vx)) {
          speed_cap = std::min(speed_cap, high_steer_speed);
        }
      }
      const double scale = std::min(1., speed_cap / world.speed());
      for (auto & command : commands) {
        command.vx *= scale;
        command.vy *= scale;
        // The blade plant's Twist mode encoding uses nonzero lateral speed.
        if (command.vy == 0.) {
          command.vy = 1e-12;
        }
      }
    }
  } else {
    const double radius = std::max(.83, switch_radius + .03);
    const double high_steer_curvature = 2. * steering_tangent / (wheelbase + track * steering_tangent);
    for (auto & command : commands) {
      if (mode == Mode::Spin) {
        command.wz = std::clamp(command.wz, -max_yaw_rate, max_yaw_rate);
        if (std::abs(command.wz) < 1e-6) {
          command.wz = 0.;
        }
        continue;
      }
      // The current blade plan and paired actuator admit forward Ackermann.
      // The Gazebo plant owns acceleration limiting after this projection.
      command.vx = std::clamp(command.vx, 0., max_speed);
      const double yaw_cap = std::min(max_yaw_rate, command.vx / radius);
      command.wz = std::clamp(command.wz, -yaw_cap, yaw_cap);
      if (high_steer_speed > 0. && std::abs(command.wz) > high_steer_curvature * command.vx) {
        const double scale = std::min(1., high_steer_speed / command.vx);
        command.vx *= scale;
        command.wz *= scale;
      }
    }
  }
  for (std::size_t car = 0; car < commands.size(); ++car) {
    const auto & command = commands[car];
    if (!command.finite()) {
      return false;
    }
    output[3 * car] = command.vx;
    output[3 * car + 1] = command.vy;
    output[3 * car + 2] = command.wz;
  }
  return true;
}
