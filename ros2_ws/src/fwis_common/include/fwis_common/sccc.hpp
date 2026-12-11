#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string_view>
#include <vector>

namespace fwis_common::sccc
{
// One bit per configured vehicle in the transport readiness mask.
constexpr std::size_t max_vehicles = std::numeric_limits<std::uint8_t>::digits;
using Vector = std::array<double, 3>;
using Fleet = std::array<Vector, max_vehicles>;

enum class Mode : uint8_t {A, O, S};
enum class State : uint8_t {Stopping, Preparing, Release, Running, FinalStop, Complete, Fault};

struct Segment
{
  double start, end;
  Mode mode;
  bool stationary;
};

struct Policy
{
  double period{.04}, state_timeout{.20}, max_skew{.040};
  double stable_time{.08}, switch_timeout{.30}, settle_time{.08}, extra_wait{.50};
  double stop_speed{.012}, stop_yaw_rate{.020}, final_timeout{1.5};
  double position_limit{.10}, heading_limit{.10}, pair_limit{.10};
  double alpha_min{.50}, alpha_rate{1.}, kc{.80}, kv{0.}, correction_max{.03}, correction_ratio{.20};
  double speed{.28}, yaw_rate{.55}, acceleration{.45}, yaw_acceleration{.70};
  double wheelbase{.494}, track{.364}, wheel_speed{1.};
  bool coupling{};
  void validate() const;
};

struct Observation
{
  Vector pose{}, twist{};
  double stamp{}, mode_stamp{}, acknowledged_at{};
  int mode{-1}, acknowledged_mode{-1};
  bool commanded_stop{}, switching{};
};
using Observations = std::array<Observation, max_vehicles>;

struct Reference {Fleet pose{}, twist{};};
using Sampler = std::function<Reference(std::size_t segment, double phase)>;

struct Errors
{
  double position{}, relative{}, distance{}, heading{};
  Fleet differential_position{}, differential_velocity{};
};

Errors errors(const Reference &, const Observations &, std::size_t count, double alpha) noexcept;
double compatibility(const Fleet & positions, const Fleet & world_velocity, std::size_t count) noexcept;
Vector correction(Mode, const Vector & nominal, double measured_yaw, const Vector & world,
                  double maximum, double ratio) noexcept;

struct Frame
{
  State state{State::Stopping};
  std::size_t segment{};
  uint64_t gate{1};
  double stamp{}, phase{}, end{}, rate{}, goal_rate{}, release{}, release_phase{}, request_since{};
  Mode mode{Mode::A};
  int request{-1};
  std::array<bool, max_vehicles> ready{};
  Fleet correction_world{};
  Errors error;
  std::string_view fault;

  bool drive(double now) const noexcept;
  double phase_at(double now) const noexcept;
};

// Plan schedule and sampling are bound once before the first update. Measured
// clocks are supplied by the caller. Only shared phase and value state change.
class Coordinator
{
public:
  Coordinator(std::vector<Segment>, std::size_t count, double epoch, Policy);
  Frame step(double now, const Observations &, const Sampler &, bool geometry_clear);

private:
  Frame stop(std::string_view reason) noexcept;
  void enter(std::size_t segment, double now, bool final = false) noexcept;
  void run(double now, double dt, const Observations &, const Sampler &);
  bool reference_increment(const Reference &, double alpha, double dt) const noexcept;

  std::vector<Segment> segments_;
  std::size_t count_;
  double epoch_;
  Policy policy_;
  Frame frame_;
  double gate_begin_{}, nominal_end_{};
  std::optional<double> last_stamp_;
  std::array<std::optional<double>, max_vehicles> stopped_since_, confirmed_since_;
  Reference last_reference_;
  double last_rate_{1.};
  Fleet filtered_velocity_{};
};
}  // namespace fwis_common::sccc
