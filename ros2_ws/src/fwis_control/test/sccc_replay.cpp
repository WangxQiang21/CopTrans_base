#include "fwis_control/tracking_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace sccc = fwis_common::sccc;
namespace ctrl = fwis_control;
using sccc::Mode;
using sccc::State;

namespace
{
constexpr std::size_t fleet_size = 3;
constexpr double period = .04, epoch = 1., pi = 3.141592653589793;
using YawDeltas = std::array<double, sccc::max_vehicles>;

void check(bool pass, const char * question)
{
  if (!pass) {throw std::runtime_error(question);}
}

// Analytic rest-to-rest fixtures, independent of the planner. The bend uses
// concentric mount paths, so the three nominal body speeds are distinct.
struct Piece
{
  sccc::Segment time;
  sccc::Fleet initial;
  std::size_t count;
  double distance, lateral, curvature;
  YawDeltas spin;

  sccc::Reference sample(double phase) const
  {
    sccc::Reference result{initial, {}};
    if (time.stationary) {return result;}
    const double duration = time.end - time.start;
    const double u = std::clamp((phase - time.start) / duration, 0., 1.);
    const double p = u*u*u*(10.+u*(-15.+6.*u));
    const double dp = 30.*u*u*(1.-u)*(1.-u)/duration;
    for (std::size_t i = 0; i < count; ++i) {
      auto & pose = result.pose[i];
      auto & twist = result.twist[i];
      if (time.mode == Mode::S) {
        pose[2] += spin[i]*p;
        twist[2] = spin[i]*dp;
      } else if (curvature != 0.) {
        const double radius = 1./curvature - initial[i][1];
        const double theta = curvature*distance*p;
        pose = {initial[i][0] + radius*std::sin(theta),
          1./curvature - radius*std::cos(theta), theta};
        twist = {radius*curvature*distance*dp, 0., curvature*distance*dp};
      } else {
        const auto heading = pose[2];
        pose[0] += p * (distance*std::cos(heading) - lateral*std::sin(heading));
        pose[1] += p * (distance*std::sin(heading) + lateral*std::cos(heading));
        twist = {dp*distance, dp*lateral, 0.};
      }
    }
    return result;
  }
};

struct Fixture
{
  explicit Fixture(std::size_t vehicles = fleet_size) : count(vehicles) {}

  const std::size_t count;
  std::vector<Piece> pieces;
  void add(Mode mode, double duration, double distance = 0., double lateral = 0.,
    double curvature = 0., YawDeltas spin = {})
  {
    const auto end = pieces.empty() ? 0. : pieces.back().time.end;
    sccc::Fleet initial{};
    if (pieces.empty()) {
      for (std::size_t i = 0; i < count; ++i) {initial[i][1] = double(i) - 1.;}
    } else {
      initial = pieces.back().sample(end).pose;
    }
    const bool stationary = distance == 0. && lateral == 0. && spin == YawDeltas{};
    pieces.push_back({{end, end + duration, mode, stationary}, initial, count, distance, lateral, curvature, spin});
  }

  ctrl::PreparedPlan prepared(std::size_t i) const
  {
    ctrl::PreparedPlan plan;
    plan.trajectory.stamp_ns = 1000000000;
    plan.trajectory.points.resize(2);
    plan.trajectory.points.back().time_ns = std::llround(pieces.back().time.end*1e9);
    plan.model_sample = [this, i](double t) {
      const auto found = std::find_if(pieces.begin(), pieces.end(), [t](const Piece & piece) {
        return t + 1e-9 < piece.time.end;
      });
      const auto & piece = found == pieces.end() ? pieces.back() : *found;
      const auto reference = piece.sample(t);
      const auto & p = reference.pose[i];
      const auto & v = reference.twist[i];
      return ctrl::Reference{t, {p[0],p[1],p[2]}, {v[0],v[1],v[2]}, static_cast<ctrl::Mode>(piece.time.mode)};
    };
    plan.matching_mode.valid = plan.different_mode.valid = true;
    Mode mode = Mode::A;
    for (const auto & piece : pieces) {
      if (piece.time.mode != mode) {
        check(piece.time.stationary && piece.time.end - piece.time.start + 1e-8 >= ctrl::Timing{}.minimum_hold(),
          "fixture needs a valid stationary mode switch");
        mode = piece.time.mode;
        plan.matching_mode.switches.push_back({piece.time.start, piece.time.end, static_cast<ctrl::Mode>(mode)});
      }
    }
    plan.different_mode = plan.matching_mode;
    return plan;
  }
};

struct Plant
{
  ctrl::Pose pose;
  ctrl::Twist twist, command;
  ctrl::Mode mode{ctrl::Mode::Ackermann};
  std::optional<ctrl::Mode> target;
  double since{}, acknowledgement{};

  void step(double now, double response, double gain, double latency)
  {
    twist = twist.interpolate({gain*command.vx, gain*command.vy, gain*command.wz}, response);
    pose = ctrl::advance(pose, twist, period);
    if (target && now - since + 1e-9 >= latency) {mode = *target;}
  }

  void apply(double now, const ctrl::Output & output)
  {
    command = output.command;
    if (!output.requested_mode) {target.reset();return;}
    if (target != output.requested_mode) {since = now;}
    target = output.requested_mode;
    acknowledgement = now;
  }
};

void replay(const char * label, const Fixture & fixture, int variant, double latency, bool should_complete)
{
  std::vector<sccc::Segment> schedule;
  for (const auto & piece : fixture.pieces) {schedule.push_back(piece.time);}
  const auto sample = [&fixture](std::size_t j, double t) {return fixture.pieces[j].sample(t);};
  sccc::Policy policy;
  policy.coupling = variant == 2;
  const auto count = fixture.count;
  sccc::Coordinator coordinator(schedule, count, epoch, policy);
  std::vector<ctrl::PreparedPlan> plans;
  plans.reserve(count);
  ctrl::Configuration config;
  std::vector<ctrl::Execution> engines;
  engines.reserve(count);
  std::vector<Plant> plant(count);
  for (std::size_t i = 0; i < count; ++i) {
    plans.push_back(fixture.prepared(i));
    engines.emplace_back(config, false);
    plant[i].pose = plans[i].model_sample(0.).pose;
    check(engines[i].admit(plans[i], plant[i].mode, .6, .5).valid, "fixture admission");
  }
  double peak_distance = 0., peak_relative = 0., min_alpha = 1., last_phase = 0.;
  double max_cycle_us = 0.;
  bool completed = false, failed = false;
  std::string_view fault;
  double now = .6;
  for (int k = 0; now <= epoch + 2.*schedule.back().end + 3.; ++k, now = .6 + k*period) {
    sccc::Observations obs{};
    for (std::size_t i = 0; i < count; ++i) {
      auto & car = plant[i];
      const bool delayed = i + 1 == count;
      const auto response = delayed && latency >= .24 ? .10 : i == 1 ? .43 : .64;
      car.step(now, response, i == 1 ? .94 : 1., delayed ? latency : .04);
      const auto mode = static_cast<int>(car.mode);
      obs[i] = {{car.pose.x,car.pose.y,car.pose.yaw}, {car.twist.vx,car.twist.vy,car.twist.wz},
        now, now, car.acknowledgement, mode, car.target ? static_cast<int>(*car.target) : -1,
        car.command.zero(), car.target && *car.target != car.mode};
    }
    const auto begin = std::chrono::steady_clock::now();
    std::optional<sccc::Frame> frame;
    if (variant) {
      frame = coordinator.step(now, obs, sample, true);
      fault = frame->fault;
      check(frame->phase + 1e-8 >= last_phase, "phase rewind");
      check(frame->phase - last_phase <= period + 1e-8, "phase jump");
      last_phase = frame->phase;
      if (frame->drive(now)) {min_alpha = std::min(min_alpha, frame->rate);}
    }
    sccc::Reference reference;
    bool all_complete = true;
    for (std::size_t i = 0; i < count; ++i) {
      auto local = frame;
      if (local) {local->correction_world[0] = frame->correction_world[i];}
      auto & car = plant[i];
      const ctrl::Observation feedback{car.pose, car.twist, now, car.mode, now};
      const auto out = local ? engines[i].tick_shared(now, feedback, local, true) : engines[i].tick(now, feedback);
      if (frame && !frame->drive(now)) {
        check(out.raw.zero() && !out.coupling_requested, "tracking feedback escaped the stationary gate");
      }
      if (out.requested_mode) {check(out.command.zero(), "mode request with a drive command");}
      check(out.command.finite(), "invalid command");
      if (car.mode == ctrl::Mode::Spin) {check(out.command.speed() == 0., "spin translation");}
      if (car.mode == ctrl::Mode::Oblique) {check(out.command.wz == 0., "oblique yaw");}
      if (car.mode == ctrl::Mode::Ackermann) {check(out.command.vy == 0., "Ackermann lateral command");}
      car.apply(now, out);
      all_complete &= out.phase == ctrl::Phase::Complete;
      failed |= out.phase == ctrl::Phase::Stopped;
      const auto ref = plans[i].model_sample(variant ? frame->phase_at(now) : std::max(0., now - epoch));
      reference.pose[i] = {ref.pose.x,ref.pose.y,ref.pose.yaw};
    }
    const auto deviation = sccc::errors(reference, obs, count, 0.);
    peak_distance = std::max(peak_distance, deviation.distance);
    peak_relative = std::max(peak_relative, deviation.relative);
    max_cycle_us = std::max(max_cycle_us,
      std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin).count());
    if (all_complete || failed) {completed = all_complete;break;}
  }
  const std::array<const char *, 3> names{"B0", "SEC", "SCCC"};
  std::cout << label << ',' << names.at(variant) << ',' << (completed ? "pass" : "fail") << ',' << now - epoch << ','
            << 1000.*peak_distance << ',' << 1000.*peak_relative << ',' << min_alpha << ',' << max_cycle_us << ','
            << fault << std::endl;
  check(completed == should_complete, "unexpected replay completion status");
  if (!should_complete) {check(fault == "sccc_mode_confirmation_timeout", "wrong timeout cause");}
}

void guards()
{
  const auto a = sccc::correction(Mode::A, {-.12, 0., .08}, 0., {.04,.07,0.}, .03, .2);
  check(std::abs(a[0] - .024) < 1e-9 && a[1] == 0. && std::abs(a[2] + .016) < 1e-9,
    "reverse Ackermann correction must keep curvature");
  check(sccc::correction(Mode::S, {0.,0., .2}, 0., {.03,.03,0.}, .03, .2) == sccc::Vector{}, "spin coupling");
  const auto o = sccc::correction(Mode::O, {.1,.1,0.}, pi/2., {.02,0.,0.}, .03, .2);
  check(std::abs(o[0]) < 1e-9 && std::abs(o[1] + .02) < 1e-9 && o[2] == 0., "oblique world projection");
  check(sccc::correction(Mode::A, {}, 0., {.03,0.,0.}, .03, .2) == sccc::Vector{}, "zero speed correction");
  const sccc::Reference ref{{{{0.,-1.,0.}, {0.,0.,0.}, {0.,1.,0.}}},
    {{{.20,0.,.04}, {.16,0.,.04}, {.12,0.,.04}}}};
  check(sccc::compatibility(ref.pose, ref.twist, fleet_size) < 1e-12,
    "concentric support speeds are compatible with one rigid body motion");
  auto incompatible_velocity = ref.twist;
  incompatible_velocity[1][1] = .03;
  check(sccc::compatibility(ref.pose, incompatible_velocity, fleet_size) > .015,
    "support velocity that changes spacing must have a compatibility residual");
  sccc::Observations obs{};
  for (std::size_t i = 0; i < fleet_size; ++i) {
    obs[i] = {ref.pose[i], ref.twist[i], 1., 1., 0., 0, -1, true, false};
    obs[i].pose[0] -= .015;
  }
  auto exact = sccc::errors(ref, obs, fleet_size, 1.);
  check(exact.relative == 0. && exact.differential_velocity == sccc::Fleet{}, "common offset with unequal nominal speeds");
  obs[0].pose[0] -= .02;
  exact = sccc::errors(ref, obs, 2, 1.);
  check(exact.differential_position[0][0] > 0. && exact.differential_position[1][0] < 0., "pair correction signs");

  const auto sampler = [&ref](std::size_t, double) {return ref;};
  sccc::Coordinator stale({{0.,1.,Mode::A,true}}, fleet_size, 1., {});
  for (auto & car : obs) {car.twist = {};}
  for (int k = 0; k <= 5; ++k) {
    const auto hold = stale.step(1. + k*.04, obs, sampler, true);
    check(hold.request == -1 && !hold.drive(1. + k*.04), "duplicate feedback incorrectly marked a vehicle ready");
  }
  check(stale.step(1.24, obs, sampler, true).fault == "sccc_stale_member", "stale member is a group fault");
  sccc::Coordinator rollback({{0.,1.,Mode::A,true}}, fleet_size, 1., {});
  rollback.step(1., obs, sampler, true);
  check(rollback.step(.97, obs, sampler, true).fault == "sccc_clock_jump", "ROS clock rollback");

  sccc::Coordinator holds({{0.,.43,Mode::A,true}, {.43,.86,Mode::A,true}}, fleet_size, 1., {});
  int requested = -1;
  double request_time = 0.;
  double next_hold = 0.;
  for (int k = 0; k <= 30; ++k) {
    const double now = 1. + k*period;
    for (auto & car : obs) {
      car.stamp = car.mode_stamp = now;
      car.acknowledged_mode = requested;
      car.acknowledged_at = request_time;
    }
    const auto hold = holds.step(now, obs, sampler, true);
    check(!hold.drive(now), "hold emitted drive");
    if (hold.segment == 1 && next_hold == 0.) {next_hold = now;}
    if (hold.state == State::FinalStop) {
      check(next_hold >= 1.43 && now >= next_hold + .43, "a certified Hold was shortened");
      return;
    }
    requested = hold.request;
    request_time = hold.request_since;
  }
  check(false, "consecutive holds did not finish");
}
}  // namespace

int main()
{
  try {
    guards();
    Fixture straight, bend, oblique, spin, mixed, late;
    straight.add(Mode::A, 20., 2.40);
    bend.add(Mode::A, 15., 1.50, 0., .25);
    oblique.add(Mode::O, .56);
    oblique.add(Mode::O, 16., 1.8*std::cos(pi/5.), 1.8*std::sin(pi/5.));
    spin.add(Mode::S, .56);
    spin.add(Mode::S, 5., 0., 0., 0., {pi/3.,pi/6.,0.});
    mixed.add(Mode::A, 4., .35);
    mixed.add(Mode::S, .56);
    mixed.add(Mode::S, 4., 0., 0., 0., {pi/4.,pi/4.,pi/4.});
    mixed.add(Mode::O, .56);
    mixed.add(Mode::O, 4., .32, .24);
    mixed.add(Mode::A, .56);
    mixed.add(Mode::A, 4., .30);
    late.add(Mode::A, 4., .35);
    late.add(Mode::O, .54);
    late.add(Mode::O, 4., .32, .24);
    late.add(Mode::O, .54);  // Same-mode preparation still requires a fresh acknowledgement.
    late.add(Mode::O, 4., .24, .32);
    Fixture four(4);
    four.add(Mode::A, 15., 1.50, 0., .25);
    four.add(Mode::O, .56);
    four.add(Mode::O, 4., .32, .24);
    four.add(Mode::S, .56);
    four.add(Mode::S, 5., 0., 0., 0., {pi/6.,pi/6.,pi/6.,pi/6.});
    std::cout << "fixture,variant,status,sim_s,peak_spacing_mm,peak_relative_mm,min_alpha,max_replay_step_us,fault\n";
    for (int variant = 0; variant < 3; ++variant) {
      replay("T1", straight, variant, .04, true);
      replay("T2", bend, variant, .04, true);
      replay("T3", oblique, variant, .12, true);
      replay("T4", spin, variant, .12, true);
      replay("T5", mixed, variant, .16, true);
      replay("T6_late", late, variant, .28, true);
      replay("four_cars", four, variant, .12, true);
    }
    replay("T6_timeout", late, 1, .36, false);
    replay("fourth_car_timeout", four, 1, .36, false);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
