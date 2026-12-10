#include "fwis_common/sccc.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>

namespace sccc = fwis_common::sccc;
namespace
{
struct Replay
{
  Replay(std::vector<sccc::Segment> schedule, std::size_t cars, double epoch, sccc::Policy policy,
    const double * time, const double * samples, std::size_t points)
  : engine(std::move(schedule), cars, epoch, policy), count(cars), times(time), values(samples), size(points) {}

  sccc::Reference sample(double phase) const noexcept
  {
    const auto upper = std::clamp(std::upper_bound(times, times + size, phase) - times,
      std::ptrdiff_t(1), static_cast<std::ptrdiff_t>(size - 1));
    const auto lower = upper - 1;
    const double u = std::clamp((phase - times[lower]) / (times[upper] - times[lower]), 0., 1.);
    sccc::Reference out;
    const double * a = values + lower * count * 6;
    const double * b = values + upper * count * 6;
    for (std::size_t car = 0; car < count; ++car) {
      for (std::size_t k = 0; k < 3; ++k) {
        out.pose[car][k] = a[6*car+k] + u * (b[6*car+k] - a[6*car+k]);
        out.twist[car][k] = a[6*car+k+3] + u * (b[6*car+k+3] - a[6*car+k+3]);
      }
    }
    return out;
  }

  sccc::Coordinator engine;
  std::size_t count;
  const double * times;
  const double * values;
  std::size_t size;
};
}  // namespace

// The simulator owns immutable sample arrays for the lifetime of this handle.
extern "C" void * fwis_sccc_create(std::size_t count, const double * segments, std::size_t segment_count,
  double epoch, const double * time, const double * samples, std::size_t points, const double * limits)
{
  try {
    if (points < 2 || !std::is_sorted(time, time + points)) {return nullptr;}
    std::vector<sccc::Segment> schedule;
    schedule.reserve(segment_count);
    for (std::size_t i = 0; i < segment_count; ++i) {
      const auto row = segments + 4*i;
      schedule.push_back({row[0], row[1], static_cast<sccc::Mode>(static_cast<int>(row[2])), row[3] != 0.});
    }
    sccc::Policy policy;
    policy.period = limits[0];
    policy.max_skew = policy.period;
    policy.state_timeout = limits[1];
    policy.stop_speed = limits[2];
    policy.stop_yaw_rate = limits[3];
    policy.position_limit = limits[4];
    policy.heading_limit = limits[5];
    policy.pair_limit = limits[6];
    policy.speed = limits[7];
    policy.yaw_rate = limits[8];
    policy.acceleration = limits[9];
    policy.yaw_acceleration = limits[10];
    policy.wheelbase = limits[11];
    policy.track = limits[12];
    policy.wheel_speed = limits[13];
    return new Replay(std::move(schedule), count, epoch, policy, time, samples, points);
  } catch (...) {return nullptr;}
}

extern "C" void fwis_sccc_free(void * handle) {delete static_cast<Replay *>(handle);}

extern "C" const char * fwis_sccc_step(void * handle, double time, const double * input, bool clear, double * output)
{
  auto & replay = *static_cast<Replay *>(handle);
  try {
    sccc::Observations obs;
    for (std::size_t i = 0; i < replay.count; ++i) {
      const auto * row = input + 13*i;
      obs[i] = {{row[0], row[1], row[2]}, {row[3], row[4], row[5]}, row[6], row[7], row[8],
        static_cast<int>(row[9]), static_cast<int>(row[10]), row[11] != 0., row[12] != 0.};
    }
    const auto frame = replay.engine.step(time, obs,
      [&replay](std::size_t, double phase) {return replay.sample(phase);}, clear);
    if (frame.state == sccc::State::Fault) {return frame.fault.data();}
    output[0] = frame.phase_at(time);
    output[1] = frame.rate;
    output[2] = frame.end;
    output[3] = static_cast<unsigned>(frame.mode);
    output[4] = frame.request;
    output[5] = frame.drive(time);
    output[6] = frame.state == sccc::State::Complete;
    output[7] = frame.gate;
    output[8] = frame.release;
    output[9] = static_cast<unsigned>(frame.state);
    output[10] = frame.error.relative;
    output[11] = frame.error.distance;
    output[12] = frame.request_since;
    for (std::size_t i = 0; i < replay.count; ++i) {output[13+i] = frame.ready[i];}
    return nullptr;
  } catch (...) {return "invalid_sccc_sample";}
}
