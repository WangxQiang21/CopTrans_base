#include "fwis_hybrid_joint_ros/transport.hpp"
#include "model_build_digest.hpp"
#include <openssl/sha.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace hybrid_ros
{
namespace
{
using J = Json::Value;
using LimitMember = double hj::Limits::*;
constexpr size_t legacy_vehicle_slots = 3;
const std::pair<const char *, LimitMember> limit_fields[] = {
  {"radius", &hj::Limits::radius}, {"speed", &hj::Limits::speed}, {"acceleration", &hj::Limits::acceleration},
  {"jerk", &hj::Limits::jerk}, {"lateral_acceleration", &hj::Limits::lateral_acceleration},
  {"spin_speed", &hj::Limits::spin_speed}, {"spin_acceleration", &hj::Limits::spin_acceleration},
  {"spin_jerk", &hj::Limits::spin_jerk}, {"yaw_rate", &hj::Limits::yaw_rate},
  {"yaw_acceleration", &hj::Limits::yaw_acceleration},
  {"yaw_jerk", &hj::Limits::yaw_jerk}, {"wheelbase", &hj::Limits::wheelbase}, {"track", &hj::Limits::track},
  {"wheel_speed", &hj::Limits::wheel_speed}, {"steer_angle", &hj::Limits::steer_angle},
  {"steer_rate", &hj::Limits::steer_rate},
  {"steer_acceleration", &hj::Limits::steer_acceleration}, {"prepare_time", &hj::Limits::prepare_time}, {"min_motion_duration", &hj::Limits::min_motion_duration}};
const std::pair<const char *, LimitMember> supplementary_limit_fields[] = {
  {"cargo_center_speed", &hj::Limits::cargo_center_speed},
  {"high_steer_angle", &hj::Limits::high_steer_angle},
  {"high_steer_speed", &hj::Limits::high_steer_speed}};
void require(bool condition, const char * reason)
{
  if (!condition) {
    throw std::invalid_argument(reason);
  }
}
template<class V> J array(const V & data, size_t count)
{
  J a(Json::arrayValue);
  for (size_t i = 0; i < count; ++i) {
    a.append(data[i]);
  }
  return a;
}
template<class V> J array(const V & data)
{
  return array(data, data.size());
}
double number(const J & j)
{
  require(j.isNumeric() && std::isfinite(j.asDouble()), "invalid numeric model field");
  return j.asDouble();
}
template<class T> T scalar(const J & j)
{
  if constexpr (std::is_same_v<T, bool>) {
    require(j.isBool(), "invalid boolean");
    return j.asBool();
  } else if constexpr (std::is_same_v<T, int>) {
    require(j.isInt(), "invalid integer");
    return j.asInt();
  } else {
    return number(j);
  }
}
template<class T, size_t N> std::array<T, N> fixed(const J & j)
{
  require(j.isArray() && j.size() == N, "invalid vector length");
  std::array<T, N> a{};
  for (Json::ArrayIndex i = 0; i < N; ++i) {
    a[i] = scalar<T>(j[i]);
  }
  return a;
}
template<class T, size_t N>
std::array<T, N> body_fields(const J & j, size_t vehicles, std::array<T, N> fields)
{
  require(j.isArray() && vehicles <= N &&
    (j.size() == vehicles || (vehicles < legacy_vehicle_slots && j.size() == legacy_vehicle_slots)),
    "invalid vehicle field length");
  for (Json::ArrayIndex i = 0; i < j.size(); ++i) {
    const auto value = scalar<T>(j[i]);
    if (i < vehicles) {fields[i] = value;}
  }
  return fields;
}
J boundary(const hj::Boundary & b, size_t vehicles)
{
  J j;
  j["reference"] = array(std::array<double, 3>{b.reference.x, b.reference.y, b.reference.yaw});
  j["heading"] = array(b.heading, vehicles);
  j["reference_yaw_constrained"] = b.constrain_reference_yaw;
  j["headings_constrained"] = array(b.constrain_heading, vehicles);
  return j;
}
hj::Boundary decode_boundary(const J & j, size_t vehicles)
{
  hj::Boundary b;
  auto p = fixed<double, 3>(j["reference"]);
  b.reference = {p[0], p[1], p[2]};
  b.heading = body_fields(j["heading"], vehicles, b.heading);
  require(j["reference_yaw_constrained"].isBool(), "invalid yaw constraint");
  b.constrain_reference_yaw = j["reference_yaw_constrained"].asBool();
  b.constrain_heading = body_fields(j["headings_constrained"], vehicles, b.constrain_heading);
  return b;
}
J phase(const hj::Phase & p, size_t vehicles)
{
  J j;
  j["kind"] = int(p.kind);
  j["mode"] = int(p.mode);
  j["duration"] = p.duration;
  j["cruise_ramp_fraction"] = p.cruise_ramp_fraction;
  j["gear"] = array(p.gear, vehicles);
  j["heading0"] = array(p.heading0, vehicles);
  j["heading1"] = array(p.heading1, vehicles);
  j["pieces"] = J(Json::arrayValue);
  for (const auto & piece:p.pieces) {
    J s;
    s["x"] = array(piece.x);
    s["y"] = array(piece.y);
    s["yaw"] = array(piece.yaw);
    j["pieces"].append(s);
  }
  return j;
}
hj::Phase decode_phase(const J & j, size_t vehicles, unsigned clock_version)
{
  hj::Phase p;
  for (auto key:{"kind", "mode"}) {
    require(j[key].isInt() && j[key].asInt() >= 0 && j[key].asInt() <= 2, "invalid phase tag");
  }
  p.kind = hj::Kind(j["kind"].asInt());
  p.mode = hj::Mode(j["mode"].asInt());
  const auto & gears = j["gear"];
  p.gear = body_fields(gears, vehicles, p.gear);
  for (Json::ArrayIndex i = 0; i < gears.size(); ++i) {
    const auto gear = gears[i].asInt();
    require(gear == 1 || gear == -1 || (i >= vehicles && gear == 0), "invalid gear");
  }
  p.cruise_ramp_fraction = j.isMember("cruise_ramp_fraction") ? number(j["cruise_ramp_fraction"]) : 0.;
  require(p.cruise_ramp_fraction == 0. ||
    (p.kind == hj::Kind::Motion && p.mode != hj::Mode::S &&
     ((clock_version >= 2 && p.cruise_ramp_fraction == .125) ||
      (clock_version == 3 && hj::supported_cruise_ramp(p.cruise_ramp_fraction)))),
    "unsupported phase clock");
  p.duration = number(j["duration"]);
  require(p.duration > 0. && p.duration <= 86400., "invalid phase time");
  p.heading0 = body_fields(j["heading0"], vehicles, p.heading0);
  p.heading1 = body_fields(j["heading1"], vehicles, p.heading1);
  const auto & pieces = j["pieces"];
  require(pieces.isArray() && pieces.size() > 0 && pieces.size() <= 1024, "invalid phase mesh");
  for (const auto & s:pieces) {
    p.pieces.push_back({fixed<double, 6>(s["x"]), fixed<double, 6>(s["y"]), fixed<double, 6>(s["yaw"])});
  }
  return p;
}
}
std::string build_digest()
{
  return HYBRID_BUILD_DIGEST;
}
std::string digest(const std::string & s)
{
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(s.data()), s.size(), hash);
  std::ostringstream stream;
  stream << std::hex << std::setfill('0');
  for (auto byte:hash) {
    stream << std::setw(2) << unsigned(byte);
  }
  return stream.str();
}
std::string json(const J & j)
{
  Json::StreamWriterBuilder w;
  w["indentation"] = "";
  w["precision"] = 17;
  return Json::writeString(w, j);
}
J parse(const std::string & s)
{
  if (s.size() > 16000000) {
    throw std::invalid_argument("oversized model");
  }
  Json::CharReaderBuilder b;
  b["rejectDupKeys"] = true;
  b["allowComments"] = false;
  b["failIfExtra"] = true;
  b["stackLimit"] = 64;
  auto reader = std::unique_ptr<Json::CharReader>(b.newCharReader());
  J j;
  std::string err;
  require(reader->parse(s.data(), s.data() + s.size(), &j, &err), "invalid JSON");
  return j;
}
J contract(const Context & c)
{
  const auto & r = c.request;
  require(bool(r.grid) && !r.grid->hash().empty(), "missing map identity");
  require(!c.ids.empty() && c.ids.size() == r.vehicles.size() && c.ids.size() <= hj::max_vehicle_count,
    "invalid vehicles");
  J j;
  j["grid"] = r.grid->hash();
  j["occupancy"] = "nonzero_or_outside_occupied";
  j["id"] = c.id;
  j["formation_id"] = c.formation_id;
  j["vehicle_ids"] = array(c.ids);
  j["vehicles"] = J(Json::arrayValue);
  for (const auto & v:r.vehicles) {
    j["vehicles"].append(array(v));
  }
  j["cargo"] = r.cargo ? array(*r.cargo) : J();
  if (!r.cargo_polygon.empty()) {
    auto & polygon = j["cargo_polygon"];
    polygon = J(Json::arrayValue);
    for (const auto & p : r.cargo_polygon) {
      polygon.append(array(std::array<double, 2>{p.x, p.y}));
    }
  }
  if (!c.gates.empty()) {
    auto & gates = j["ordered_reference_gates"];
    gates = J(Json::arrayValue);
    for (const auto & gate : c.gates) {gates.append(array(gate));}
  }
  j["start"] = boundary(r.start, c.ids.size());
  j["goal"] = boundary(r.goal, c.ids.size());
  j["allow_reverse"] = r.allow_reverse;
  if (r.align_terminal_chassis) {j["align_terminal_chassis"] = true;}
  j["task_duration_cap"] = r.task_duration_cap;
  for (auto [name, member]:limit_fields) {
    j["limits"][name] = r.limits.*member;
  }
  for (auto [name, member]:supplementary_limit_fields) {
    j["limits"][name] = r.limits.*member;
  }
  return j;
}
Envelope encode(const Context & c,const hj::Plan & p,int64_t epoch)
{
  return encode(c,p,epoch,0,0);
}
Envelope encode(const Context & c, const hj::Plan & p, int64_t epoch, int64_t publication_steady_ns,
                int64_t publication_ros_ns)
{
  require(c.id && epoch > 0, "invalid plan identity");
  J j;
  j["schema"] = schema;
  const bool has_narrow_ramp = std::any_of(p.phases.begin(), p.phases.end(), [](const hj::Phase & ph) {
      return ph.cruise_ramp_fraction > 0. && ph.cruise_ramp_fraction < .125;
    });
  j["numeric_contract"] = has_narrow_ramp ? "bernstein5/unwrapped_yaw/dual_ramp/v3" :
    "bernstein5/unwrapped_yaw/phase_clock/v2";
  j["certificate_version"] = "hybrid_continuous/v1";
  j["solver_build"] = HYBRID_BUILD_DIGEST;
  j["request"] = contract(c);
  j["epoch_ns"] = Json::Int64(epoch);
  j["publication_ros_ns"] = Json::Int64(publication_ros_ns);
  j["publication_steady_ns"] = Json::Int64(publication_steady_ns);
  j["phases"] = J(Json::arrayValue);
  for (const auto & v:p.phases) {
    j["phases"].append(phase(v, c.ids.size()));
  }
  Envelope m;
  m.header.frame_id = "map";
  m.header.stamp = rclcpp::Time(epoch).operator builtin_interfaces::msg::Time();
  m.plan_id = c.id;
  m.formation_id = c.formation_id;
  m.backend = "hybrid_joint";
  m.model_version = schema;
  m.semantic_version = "hybrid_joint_transport/v1";
  m.certification = "native_continuous";
  m.model_json = json(j);
  m.model_sha256 = digest(m.model_json);
  return m;
}
Decoded decode(const Envelope & m, std::shared_ptr<const hj::GridSnapshot> grid, const Context * expected)
{
  require(
    m.header.frame_id == "map" && m.backend == "hybrid_joint" && m.model_version == schema && m.semantic_version == "hybrid_joint_transport/v1" &&
    m.certification == "native_continuous" && m.plan_id && ns(
      m.header.stamp) > 0 && m.header.stamp.nanosec < 1000000000, "invalid envelope");
  require(m.model_json.size() <= 16000000 && digest(m.model_json) == m.model_sha256, "model digest mismatch");
  auto j = parse(m.model_json);
  const auto & v = j["request"];
  const auto & contract_name = j["numeric_contract"];
  unsigned clock_version = 0;
  if (contract_name == "bernstein5/unwrapped_yaw/quintic_time/v1") clock_version = 1;
  if (contract_name == "bernstein5/unwrapped_yaw/phase_clock/v2") clock_version = 2;
  if (contract_name == "bernstein5/unwrapped_yaw/dual_ramp/v3") clock_version = 3;
  require(
    j["schema"] == schema && clock_version != 0 &&
    j["certificate_version"] == "hybrid_continuous/v1" && j["solver_build"] == HYBRID_BUILD_DIGEST &&
    j["epoch_ns"].isInt64() && j["epoch_ns"].asInt64() == ns(m.header.stamp), "model contract mismatch");
  require(
    grid && v["grid"] == grid->hash() && v["occupancy"] == "nonzero_or_outside_occupied" &&
    v["id"].isUInt() && v["id"].asUInt() == m.plan_id && v["formation_id"] == m.formation_id,
    "request identity mismatch");
  Decoded out;
  require(
    j["publication_steady_ns"].isInt64() && j["publication_steady_ns"].asInt64() >= 0 &&
    j["publication_ros_ns"].isInt64() && j["publication_ros_ns"].asInt64() >= 0 &&
    j["publication_ros_ns"].asInt64() < ns(m.header.stamp),
    "invalid publication timestamp");
  auto & c = out.context;
  auto & r = c.request;
  c.id = m.plan_id;
  c.formation_id = m.formation_id;
  r.grid = std::move(grid);
  require(
    v["vehicle_ids"].isArray() && !v["vehicle_ids"].empty() &&
    v["vehicle_ids"].size() <= hj::max_vehicle_count &&
    v["vehicles"].isArray() && v["vehicles"].size() == v["vehicle_ids"].size(), "invalid vehicles");
  const bool coupled = v["vehicle_ids"].size() > 1;
  for (unsigned i = 0; i < v["vehicle_ids"].size(); ++i) {
    const auto & field = v["vehicle_ids"][i];
    require(field.isUInt(), "unknown vehicle");
    const auto id = field.asUInt();
    require(id && id <= std::numeric_limits<int32_t>::max() &&
      std::find(c.ids.begin(), c.ids.end(), id) == c.ids.end(), "invalid or duplicate vehicle ID");
    require(coupled || id == 1 || c.formation_id == "single" ||
      c.formation_id == "assembly/robot" + std::to_string(id), "unknown vehicle");
    c.ids.push_back(id);
    r.vehicles.push_back(fixed<double, 4>(v["vehicles"][i]));
  }
  if (!v["cargo"].isNull()) {
    r.cargo = fixed<double, 4>(v["cargo"]);
  }
  require(coupled == r.cargo.has_value(), "invalid cargo contract");
  if (v.isMember("cargo_polygon")) {
    const auto & polygon = v["cargo_polygon"];
    require(coupled && polygon.isArray() && polygon.size() >= 3 && polygon.size() <= 256,
      "invalid cargo polygon contract");
    for (const auto & vertex : polygon) {
      const auto point = fixed<double, 2>(vertex);
      r.cargo_polygon.push_back({point[0], point[1]});
    }
  }
  if (v.isMember("ordered_reference_gates")) {
    const auto & gates = v["ordered_reference_gates"];
    require(gates.isArray() && !gates.empty() && gates.size() <= 64, "invalid route gate contract");
    for (const auto & entry : gates) {
      const auto gate = fixed<double, 4>(entry);
      require(valid_route_gate(gate), "invalid route gate bounds");
      c.gates.push_back(gate);
    }
  }
  const auto count = v["vehicle_ids"].size();
  r.start = decode_boundary(v["start"], count);
  r.goal = decode_boundary(v["goal"], count);
  if (expected) {
    // Older envelopes reserved three slots even for a one- or two-car request.
    auto normalized = v;
    for (auto endpoint : {"start", "goal"}) {
      normalized[endpoint]["heading"].resize(count);
      normalized[endpoint]["headings_constrained"].resize(count);
    }
    require(json(normalized) == json(contract(*expected)), "local request contract mismatch");
  }
  require(v["allow_reverse"].isBool(), "invalid reverse flag");
  r.allow_reverse = v["allow_reverse"].asBool();
  if (v.isMember("align_terminal_chassis")) {
    require(v["align_terminal_chassis"].isBool(), "invalid terminal alignment flag");
    r.align_terminal_chassis = v["align_terminal_chassis"].asBool();
  }
  r.task_duration_cap = number(v["task_duration_cap"]);
  for (auto [name, member]:limit_fields) {
    r.limits.*member = number(v["limits"][name]);
  }
  for (auto [name, member]:supplementary_limit_fields) {
    if (v["limits"].isMember(name)) {
      r.limits.*member = number(v["limits"][name]);
    }
  }
  require(j["phases"].isArray() && j["phases"].size() > 0 && j["phases"].size() <= 256,
    "invalid phase count");
  for (auto & p:j["phases"]) {
    out.plan.phases.push_back(decode_phase(p, c.ids.size(), clock_version));
  }
  require(hj::duration(out.plan) <= std::min(r.task_duration_cap, 86400.) + .000001, "duration cap");
  return out;
}
void display_samples(Envelope & m, const Context & c, const hj::Plan & p)
{
  auto & t = m.trajectory;
  t.header = m.header;
  t.plan_id = m.plan_id;
  t.formation_id = m.formation_id;
  t.trajectories.resize(c.ids.size());
  for (size_t i = 0; i < c.ids.size(); ++i) {
    t.trajectories[i].vehicle_id = c.ids[i];
  }
  double elapsed = 0.;
  int64_t previous = -1;
  auto record = [&](double time, const auto & s) {
      auto stamp = std::llround(time * 1e9);
      if (stamp <= previous) {
        return;
      }
      previous = stamp;
      const auto offset =
        rclcpp::Duration::from_nanoseconds(stamp).operator builtin_interfaces::msg::Duration();
      t.times_from_start.push_back(offset);
      t.formation_poses.push_back(pose2(s.reference));
      for (size_t i = 0; i < c.ids.size(); ++i) {
        auto & row = t.trajectories[i].points.emplace_back();
        const auto & b = s.bodies[i];
        row.time_from_start = offset;
        row.center_pose = pose2(b.pose);
        row.mode = uint8_t(s.mode);
        row.center_speed_mps = s.mode == hj::Mode::A ? b.vx : std::copysign(std::hypot(b.vx, b.vy), b.vx);
        row.center_yaw_rate_radps = b.wz;
        row.mode_control = s.mode == hj::Mode::A ? b.curvature : b.oblique_angle;
      }
    };
  for (const auto & ph:p.phases) {
    const size_t n = std::max<size_t>(1, std::ceil(ph.duration / .1));
    for (size_t k = 0; k < n; ++k) {
      double local = ph.duration * k / n;
      record(elapsed + local, hj::evaluate_phase(c.request, ph, local));
    }
    elapsed += ph.duration;
  }
  record(elapsed, hj::evaluate(c.request, p, elapsed));
}
} // namespace hybrid_ros
