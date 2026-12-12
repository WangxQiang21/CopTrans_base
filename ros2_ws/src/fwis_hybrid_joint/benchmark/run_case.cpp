// JSON interface for native planning, certification and assembly search.
#include "fwis_hybrid_joint/model.hpp"
#include "fwis_hybrid_joint/assembly_search.hpp"
#include "fwis_hybrid_joint/assembly_geometry.hpp"
#include "fwis_hybrid_joint/route.hpp"
#include "../src/clock.hpp"
#include "fwis_hybrid_joint/formation_collision.hpp"
#include "../src/mtcg_sections.hpp"
#include "../src/search_internal.hpp"
#include "fwis_hybrid_joint/single_planner.hpp"
#include <json/json.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace hj = fwis_hybrid_joint;
using Json::Value;
namespace {
template <typename T, std::size_t N>
std::array<T,N> array(const Value& value) {
  if (!value.isArray() || value.size() != N) throw std::invalid_argument("invalid array length");
  std::array<T,N> out{};
  for (unsigned i=0; i<N; ++i) out[i] = static_cast<T>(value[i].asDouble());
  return out;
}
template <typename T> Value json_array(const T& values) {
  Value out(Json::arrayValue);
  for (auto x: values) out.append(x);
  return out;
}
template <typename T>
hj::VehicleSlots<T> vehicle_array(const Value& value,std::size_t count,T inactive) {
  // Read existing one-/two-vehicle records whose arrays had three slots.
  if (!value.isArray() || (value.size()!=count && !(count<3 && value.size()==3)))
    throw std::invalid_argument("expected one array entry per vehicle");
  auto out=hj::uniform_vehicle_slots(inactive);
  for (Json::ArrayIndex i=0; i<count; ++i) {
    if constexpr (std::is_same_v<T,bool>) out[i]=value[i].asBool();
    else out[i]=static_cast<T>(value[i].asDouble());
  }
  return out;
}
template <typename T> Value json_vehicle_array(const hj::VehicleSlots<T>& values,std::size_t count) {
  Value out(Json::arrayValue);
  for (std::size_t i=0;i<count;++i) out.append(values[i]);
  return out;
}
hj::Boundary boundary(const Value& v,std::size_t count) {
  hj::Boundary b;
  auto q=array<double,3>(v["reference"]);
  b.reference={q[0],q[1],q[2]};
  b.heading=vehicle_array(v["heading"],count,0.);
  b.constrain_reference_yaw=v["constrain_reference_yaw"].asBool();
  b.constrain_heading=vehicle_array(v["constrain_heading"],count,false);
  return b;
}
hj::Request request(const Value& v, bool footprint_only) {
  hj::Request r;
  auto& g=v["grid"];
  unsigned n=g["width"].asUInt(), m=g["height"].asUInt();
  if (!n || !m || n>8192 || m>8192) throw std::invalid_argument("invalid map size");
  std::vector<uint8_t> cells(n*m,0);
  for (auto& run:g["occupied_runs"]) {
    unsigned start=run[0].asUInt(), count=run[1].asUInt();
    if (start>cells.size() || count>cells.size()-start) throw std::invalid_argument("invalid RLE");
    std::fill_n(cells.begin()+start,count,100);
  }
  r.grid=std::make_shared<hj::GridSnapshot>(n,m,g["resolution"].asDouble(),
    fwis_planning_core::Point2d{g["origin"][0].asDouble(),g["origin"][1].asDouble()},std::move(cells));
  for (auto& car:v["vehicles"]) r.vehicles.push_back(array<double,4>(car));
  const auto count=r.vehicles.size();
  if (count==0 || count>hj::max_vehicle_count)
    throw std::invalid_argument("vehicle count exceeds the supported storage range");
  if (!v["cargo"].isNull()) r.cargo=array<double,4>(v["cargo"]);
  if (footprint_only) return r;
  r.start=boundary(v["start"],count); r.goal=boundary(v["goal"],count);
  r.allow_reverse=v["allow_reverse"].asBool();
  r.task_duration_cap=v["task_duration_cap"].asDouble();
  r.align_terminal_chassis=v.get("align_terminal_chassis",false).asBool();
  const auto& l=v["limits"];
#define READ_LIMIT(field) r.limits.field=l[#field].asDouble()
  READ_LIMIT(radius); READ_LIMIT(speed); READ_LIMIT(acceleration); READ_LIMIT(jerk);
  READ_LIMIT(lateral_acceleration); READ_LIMIT(spin_speed); READ_LIMIT(spin_acceleration);
  READ_LIMIT(spin_jerk); READ_LIMIT(yaw_rate); READ_LIMIT(yaw_acceleration); READ_LIMIT(yaw_jerk);
  READ_LIMIT(wheelbase); READ_LIMIT(track); READ_LIMIT(wheel_speed); READ_LIMIT(steer_angle);
  READ_LIMIT(steer_rate); READ_LIMIT(steer_acceleration); READ_LIMIT(prepare_time);
  if (l.isMember("min_motion_duration")) READ_LIMIT(min_motion_duration);
  if (l.isMember("cargo_center_speed")) READ_LIMIT(cargo_center_speed);
  if (l.isMember("high_steer_angle")) READ_LIMIT(high_steer_angle);
  if (l.isMember("high_steer_speed")) READ_LIMIT(high_steer_speed);
#undef READ_LIMIT
  return r;
}
hj::CargoPolygon cargo_polygon(const Value& v) {
  if (!v.isNull() && (!v.isArray() || v.size()<3 || v.size()>256))
    throw std::invalid_argument("cargo_polygon requires 3 to 256 ordered vertices");
  hj::CargoPolygon out;
  for (const auto& vertex:v) {
    const auto p=array<double,2>(vertex);
    out.push_back({p[0],p[1]});
  }
  return out;
}
std::vector<hj::RouteGate> route_gates(const Value& v) {
  if (!v.isNull() && (!v.isArray() || v.size()>64))
    throw std::invalid_argument("ordered_reference_gates requires an array of at most 64 boxes");
  std::vector<hj::RouteGate> out;
  for (const auto& box:v) {
    const auto gate=array<double,4>(box);
    if (!hj::valid_route_gate(gate)) throw std::invalid_argument("invalid reference gate bounds");
    out.push_back(gate);
  }
  return out;
}
Value check_footprint(const hj::Request& r,const hj::CargoPolygon& polygon,const Value& input) {
  const auto count=r.vehicles.size();
  const auto& poses=input["poses"];
  if (!poses.isArray() || poses.empty())
    throw std::invalid_argument("expected non-empty footprint poses");
  const hj::FormationCollision map(r,polygon);
  Value out;
  const double default_padding=input.get("padding_m",0.).asDouble();
  for (Json::ArrayIndex i=0; i<poses.size(); ++i) {
    const auto& p=poses[i];
    const auto columns=3+count;
    if (!p.isArray() || (p.size()!=columns && p.size()!=columns+1))
      throw std::invalid_argument("expected x, y, yaw, one heading per vehicle and optional padding");
    for (const auto& v:p) if (!v.isNumeric() || !std::isfinite(v.asDouble()))
      throw std::invalid_argument("footprint poses require finite coordinates");
    hj::Headings head{};
    for (Json::ArrayIndex j=0; j<count; ++j) head[j]=p[3+j].asDouble();
    const double padding=p.size()==columns ? default_padding : p[Json::ArrayIndex(columns)].asDouble();
    const auto hit=map.check({p[0].asDouble(),p[1].asDouble(),p[2].asDouble()},head.data(),count,padding);
    if (hit.reason!=fwis_planning_core::CollisionReason::clear) {
      out["status"]="collision";
      out["reason"]=map.reason(hit.reason);
      out["samples_checked"]=i+1;
      out["sample_index"]=i;
      out["vehicle"]=Json::UInt64(hit.first);
      return out;
    }
  }
  out["status"]="clear";
  out["reason"]="ALL_FOOTPRINTS_CLEAR";
  out["samples_checked"]=poses.size();
  return out;
}
char letter(hj::Mode m) { return m==hj::Mode::A?'A':m==hj::Mode::O?'O':'S'; }
hj::Mode mode(char c) {
  if (c=='A') return hj::Mode::A;
  if (c=='O') return hj::Mode::O;
  if (c=='S') return hj::Mode::S;
  throw std::invalid_argument("unknown mode");
}
hj::Plan plan(const Value& raw,std::size_t count) {
  hj::Plan p;
  for (auto& v:raw) {
    hj::Phase ph;
    ph.mode=mode(v["mode"].asString().at(0));
    auto k=v["kind"].asString();
    if (k!="motion" && k!="prepare" && k!="hold") throw std::invalid_argument("unknown phase");
    ph.kind=k=="motion"?hj::Kind::Motion:k=="prepare"?hj::Kind::Prepare:hj::Kind::Hold;
    ph.gear=vehicle_array(v["gear"],count,1);
    ph.duration=v["duration"].asDouble();
    ph.cruise_ramp_fraction=v.get("cruise_ramp_fraction",0.0).asDouble();
    ph.heading0=vehicle_array(v["heading0"],count,0.); ph.heading1=vehicle_array(v["heading1"],count,0.);
    for (auto& q:v["pieces"])
      ph.pieces.push_back({array<double,6>(q[0]),array<double,6>(q[1]),array<double,6>(q[2])});
    p.phases.push_back(std::move(ph));
  }
  return p;
}
Value encode(const hj::Plan& p,std::size_t count) {
  Value output(Json::arrayValue);
  for (auto& ph:p.phases) {
    Value v;
    v["mode"]=std::string(1,letter(ph.mode));
    v["kind"]=ph.kind==hj::Kind::Motion?"motion":ph.kind==hj::Kind::Prepare?"prepare":"hold";
    v["cruise_ramp_fraction"]=ph.cruise_ramp_fraction;
    v["gear"]=json_vehicle_array(ph.gear,count); v["duration"]=ph.duration;
    v["heading0"]=json_vehicle_array(ph.heading0,count);
    v["heading1"]=json_vehicle_array(ph.heading1,count);
    v["pieces"]=Value(Json::arrayValue);
    for (auto& q:ph.pieces) {
      Value piece(Json::arrayValue);
      piece.append(json_array(q.x)); piece.append(json_array(q.y)); piece.append(json_array(q.yaw));
      v["pieces"].append(piece);
    }
    output.append(v);
  }
  return output;
}
Value audit(const hj::Audit& a) {
  Value out;
  out["executable"]=a.executable; out["reason"]=a.reason;
  out["phase"]=Json::UInt64(a.phase); out["vehicle"]=Json::UInt64(a.vehicle);
  out["u0"]=a.u0; out["u1"]=a.u1;
  return out;
}

hj::AssemblyTrack assembly_track(const Value& v) {
  const auto start=array<double,3>(v["start"]);
  hj::AssemblyTrack track;
  track.plan=plan(v["plan"],1);
  track.start={start[0],start[1],start[2]};
  track.delay_s=v.get("delay_s",0.).asDouble();
  const auto& limits=v["limits"];
  track.limits.speed=limits["speed"].asDouble();
  track.limits.yaw_rate=limits["yaw_rate"].asDouble();
  track.limits.spin_speed=limits["spin_speed"].asDouble();
  return track;
}

Value assembly_proof(const hj::AssemblyPairProof& proof) {
  Value out;
  out["passed"]=proof.passed;
  out["intervals"]=Json::UInt64(proof.intervals);
  if (proof.passed) out["min_separating_gap_m"]=proof.min_separating_gap_m;
  else {
    out["time_s"]=proof.time_s;
    out["reason"]=proof.reason;
  }
  return out;
}

template <typename Rows> Value assembly_checks(const Rows& checks,bool include_delay=false) {
  Value out(Json::arrayValue);
  for (const auto& row:checks) {
    auto v=assembly_proof(row.proof);
    v["first"]=row.first;
    v["second"]=row.second;
    if (include_delay) v["delay_s"]=row.delay_s;
    out.append(std::move(v));
  }
  return out;
}

Value assembly_schedule(const hj::AssemblySchedule& schedule) {
  Value out;
  out["duration_s"]=schedule.duration_s;
  out["weighted_wait_s"]=schedule.weighted_wait_s;
  out["priority"]=json_array(schedule.priority);
  out["pair_checks"]=assembly_checks(schedule.pair_checks);
  out["simultaneous_conflicts"]=assembly_checks(schedule.simultaneous_conflicts);
  return out;
}

Value assembly_operation(const Value& input,const std::string& operation,hj::Clock::time_point begin) {
  const double budget=input.get("budget_s",4.).asDouble();
  if (!std::isfinite(budget) || budget<=0. || budget>60.)
    throw std::invalid_argument("invalid assembly scheduling budget");
  const auto deadline=begin+std::chrono::duration_cast<hj::Clock::duration>(std::chrono::duration<double>(budget));
  const auto shape=array<double,2>(input["shape"]);
  const auto& paths=input["paths"];
  if (!paths.isArray() || paths.size()>hj::max_assembly_vehicles || paths.empty())
    throw std::invalid_argument("assembly track count is outside the supported range");
  if (operation=="assembly_pair") {
    if (paths.size()!=2) throw std::invalid_argument("pair clearance requires two tracks");
    return assembly_proof(hj::assembly_pair_clearance(assembly_track(paths[0]),assembly_track(paths[1]),shape,deadline));
  }
  std::vector<hj::AssemblySchedulePath> entries;
  for (const auto& value:paths)
    entries.push_back({value["vehicle_id"].asUInt(),assembly_track(value),value["length_m"].asDouble(),
                       value["task_duration_cap"].asDouble()});
  const double limit=input["time_limit_s"].isNull()?std::numeric_limits<double>::infinity():input["time_limit_s"].asDouble();
  const auto result=hj::schedule_assembly(entries,shape,limit,deadline);
  Value out;
  out["reason"]=result.reason;
  out["rejected"]=assembly_checks(result.rejected,true);
  if (result.schedule) {
    const auto& selected=*result.schedule;
    auto& v=out["schedule"];
    v=assembly_schedule(selected);
    v["timing"]=Value(Json::arrayValue);
    for (const auto& timing:selected.timing) {
      Value t;
      t["vehicle_id"]=timing.vehicle_id;
      t["delay_s"]=timing.delay_s;
      if (timing.retimed_phase) {
        t["retimed_phase"]=Json::UInt64(*timing.retimed_phase);
        t["added_motion_time_s"]=timing.added_motion_time_s;
      }
      v["timing"].append(std::move(t));
    }
  }
  return out;
}

Value assembly_search(const Value& input,hj::Clock::time_point begin) {
  const double budget=input["budget_s"].asDouble();
  if (!std::isfinite(budget) || budget<=0. || budget>3600.)
    throw std::invalid_argument("invalid assembly search budget");
  const auto strategy=input["strategy"].asString();
  if (strategy!="full" && strategy!="lazy" && strategy!="hungarian" && strategy!="spatial_st")
    throw std::invalid_argument("unknown assembly strategy");
  hj::AssemblySearchRequest query{};
  query.single=request(input["request"],false);
  if(strategy=="lazy")query.strategy=hj::AssemblyStrategy::Lazy;
  if(strategy=="hungarian")query.strategy=hj::AssemblyStrategy::Hungarian;
  if(strategy=="spatial_st")query.strategy=hj::AssemblyStrategy::SpatialST;
  const auto& ids=input["vehicle_ids"];
  const auto count=ids.size();
  const auto& starts=input["starts"];
  const auto& docks=input["docks"];
  const auto& fixed=input["fixed"];
  if (!ids.isArray() || count<2 || count>hj::max_assembly_vehicles ||
      !starts.isArray() || starts.size()!=count || !docks.isArray() || docks.size()!=count ||
      (!fixed.isNull() && (!fixed.isArray() || fixed.size()!=count)))
    throw std::invalid_argument("assembly fleet count or dimensions are invalid");
  for (const auto& id:ids) {
    if (!id.isUInt()) throw std::invalid_argument("invalid assembly vehicle ID");
    query.ids.push_back(id.asUInt());
  }
  query.pair_shape=array<double,2>(input["shape"]);
  query.chassis_length_m=input["chassis_length_m"].asDouble();
  query.approach_guide=input.get("assembly_approach",false).asBool();
  query.solve_budget_s=input["solve_budget_s"].asDouble();
  if (!fixed.isNull()) {
    query.fixed.emplace();
    for (const auto& slot:fixed) {
      if (!slot.isUInt()) throw std::invalid_argument("invalid assembly dock assignment");
      query.fixed->push_back(slot.asUInt());
    }
  }
  for (unsigned i=0; i<count; ++i) {
    const auto start=array<double,3>(starts[i]);
    const auto dock=array<double,3>(docks[i]);
    query.starts.push_back({start[0],start[1],start[2]});
    query.docks.push_back({dock[0],dock[1],dock[2]});
  }
  const auto deadline=begin+std::chrono::duration_cast<hj::Clock::duration>(std::chrono::duration<double>(budget));
  const auto result=hj::search_assembly(query,deadline);
  Value out;
  out["status"]=result.status;
  out["reason"]=result.reason;
  out["wall_s"]=result.wall_s;
  out["computation_backend"]="cpp_native_search";
  out["assembly_strategy"]=result.strategy==hj::AssemblyStrategy::SpatialST ? "spatial_st" :
                           result.strategy==hj::AssemblyStrategy::Hungarian ? "hungarian" :
                           result.strategy==hj::AssemblyStrategy::Lazy ? "lazy" : "full";
  out["assignment_policy"]=result.assignment_policy;
  if(result.spatial_conflict_pairs)out["spatial_conflict_pairs"]=Json::UInt64(*result.spatial_conflict_pairs);
  out["assignment_distance_resolution_m"]=result.resolution;
  out["dock_pair_queries"]=Json::UInt64(result.dock_pair_queries);
  out["route_search_calls"]=Json::UInt64(result.evidence.size());
  out["schedule_calls"]=Json::UInt64(result.schedule_calls);
  out["distinct_assignments_evaluated"]=Json::UInt64(result.distinct_assignments_evaluated);
  if(result.static_assignment)out["static_assignment"]=json_array(*result.static_assignment);
  if(result.static_cost_s){
    for(const auto& costs:*result.static_cost_s){
      Value row(Json::arrayValue);
      for(const auto& cost:costs)row.append(cost?Value(*cost):Value());
      out["static_cost_s"].append(std::move(row));
    }
  }
  out["planning_stages_s"]=Value(Json::objectValue);
  for (const auto& [name,time] : result.stages) out["planning_stages_s"][name]=time;
  out["evidence"]=Value(Json::arrayValue);
  for (const auto& entry:result.evidence) {
    Value row;
    row["vehicle"]=entry.vehicle_id;
    row["dock"]=Json::UInt64(entry.slot);
    if (!entry.status.empty()) row["status"]=entry.status;
    if (!entry.reason.empty()) row["reason"]=entry.reason;
    if (!entry.operation.empty()) row["operation"]=entry.operation;
    if (!entry.modes.empty()) row["modes"]=entry.modes;
    row["wall_s"]=entry.wall_s;
    row["worker_wall_s"]=entry.worker_wall_s;
    row["native_retime_s"]=entry.native_retime_s;
    row["budget_s"]=entry.budget_s;
    row["docking_timeout"]=entry.docking_timeout;
    if (entry.native_graph_path) row["native_graph_path"]=true;
    if (entry.retimed_motion) row["retimed_motion"]=true;
    if (entry.prefetched) row["prefetched"]=true;
    if (entry.length_m) row["length_m"]=*entry.length_m;
    if (entry.certificate) row["certificate"]=audit(*entry.certificate);
    if (!entry.reserved_docks.empty())
      row["reserved_docks"]=json_array(entry.reserved_docks);
    if (!entry.guided_candidates.empty()) {
      for (const auto& proof:entry.guided_candidates)
        row["guided_candidates"].append(audit(proof));
    }
    out["evidence"].append(std::move(row));
  }
  out["conflicts"]=Value(Json::arrayValue);
  for (const auto& entry:result.conflicts) {
    Value row;
    row["assignment"]=json_array(entry.assignment);
    row["conflicts"]=assembly_checks(entry.conflicts,true);
    out["conflicts"].append(std::move(row));
  }
  if (!result.schedule) return out;
  auto schedule=assembly_schedule(*result.schedule);
  for (const auto& name:schedule.getMemberNames())
    out[name]=std::move(schedule[name]);
  out["motion_extensions_s"]=Value(Json::objectValue);
  auto& cost=out["assignment_cost"];
  double total_length=0., extra_length=0.;
  const char* nearest=result.strategy==hj::AssemblyStrategy::Lazy ? "nearest_evaluated" : "nearest_feasible";
  for (std::size_t i=0; i<result.paths.size(); ++i) {
    const auto& path=result.paths[i];
    const auto key=std::to_string(path.vehicle_id);
    out["assignment"][key]=Json::UInt64(path.slot);
    auto& track=out["tracks"][key];
    track["plan"]=encode(path.plan,1);
    track["duration_s"]=hj::duration(path.plan);
    track["start"]=json_array(std::array{path.start.x,path.start.y,path.start.yaw});
    const auto end_heading=path.plan.phases.empty()?path.start.yaw:
      hj::evaluate(path.request,path.plan,hj::duration(path.plan)).bodies[0].pose.yaw;
    track["goal"]=json_array(std::array{path.dock.x,path.dock.y,end_heading});
    track["length_m"]=path.length_m;
    track["source"]=path.source;
    cost["distance_m"][key]=path.length_m;
    cost[nearest][key]=Json::UInt64(result.nearest_slots[i]);
    total_length+=path.length_m;
    extra_length=std::max(extra_length,path.length_m-result.nearest_lengths[i]);
  }
  cost["total_distance_m"]=total_length;
  cost["max_extra_distance_m"]=extra_length;
  for (const auto& timing:result.schedule->timing) {
    const auto key=std::to_string(timing.vehicle_id);
    auto& track=out["tracks"][key];
    out["delays"][key]=timing.delay_s;
    track["delay_s"]=timing.delay_s;
    if (timing.retimed_phase) {
      track["retimed_phase"]=Json::UInt64(*timing.retimed_phase);
      track["added_motion_time_s"]=timing.added_motion_time_s;
      out["motion_extensions_s"][key]=timing.added_motion_time_s;
    }
  }
  return out;
}

Value sample_coupled_plan(const hj::Request& r,const hj::Plan& p,double period) {
  if (!std::isfinite(period) || period<.005 || period>.1 || r.vehicles.size()<2 ||
      hj::duration(p)/period+static_cast<double>(p.phases.size())>200000.)
    throw std::invalid_argument("invalid coupled sampling period or trajectory size");
  const auto& a=r.vehicles[0];
  const auto& b=r.vehicles[1];
  const double span=std::hypot(b[0]-a[0],b[1]-a[1]);
  if (!(span>1e-8)) throw std::invalid_argument("sampling requires distinct mounts");
  const auto& l=r.limits;
  // Tangential and lateral acceleration are certified for every mount.
  // The rigid difference of two mount positions bounds the reference yaw
  // derivatives. Their midpoint gives a tighter positional bound for a blade.
  const double mount_accel=std::hypot(l.acceleration,l.lateral_acceleration);
  const double reference_rate=2.*l.speed/span;
  const double reference_accel=2.*mount_accel/span;
  const double midpoint_offset=.5*std::hypot(a[0]+b[0],a[1]+b[1]);
  const double translation_accel=mount_accel+midpoint_offset*(reference_accel+reference_rate*reference_rate);
  Value out;
  for (const char* key:{"time","cargo","vehicles","feedforward","motion_mode","interpolation_error"})
    out[key]=Value(Json::arrayValue);
  auto append=[&](const hj::Sample& s,double time){
    out["time"].append(time);
    out["cargo"].append(json_array(std::array{s.reference.x,s.reference.y,s.reference.yaw}));
    Value poses(Json::arrayValue),twists(Json::arrayValue);
    for (std::size_t i=0;i<r.vehicles.size();++i) {
      const auto& v=s.bodies[i];
      poses.append(json_array(std::array{v.pose.x,v.pose.y,v.pose.yaw}));
      twists.append(json_array(std::array{v.vx,v.vy,v.wz}));
    }
    out["vehicles"].append(std::move(poses));
    out["feedforward"].append(std::move(twists));
    out["motion_mode"].append(static_cast<int>(s.mode));
  };
  double elapsed=0.;
  for (const auto& phase:p.phases) {
    const auto count=static_cast<unsigned>(std::ceil(phase.duration/period));
    const double dt=phase.duration/count;
    const double second_order=dt*dt/8.;
    const bool moving=phase.kind==hj::Kind::Motion;
    const bool translation=moving && phase.mode!=hj::Mode::S;
    double chassis_error=0.;
    if (moving && phase.mode==hj::Mode::A)
      chassis_error=l.yaw_acceleration>0.?l.yaw_acceleration*second_order:l.yaw_rate*dt/2.;
    if (moving && phase.mode==hj::Mode::S) chassis_error=l.spin_acceleration*second_order;
    std::vector<double> error(r.vehicles.size()+2,chassis_error);
    error[0]=translation?translation_accel*second_order:0.;
    error[1]=translation && phase.mode==hj::Mode::A?reference_accel*second_order:0.;
    for (unsigned i=0;i<count;++i) {
      append(hj::evaluate_phase(r,phase,i*dt),elapsed+i*dt);
      out["interpolation_error"].append(json_array(error));
    }
    elapsed+=phase.duration;
  }
  append(hj::evaluate(r,p,elapsed),elapsed);
  return out;
}
double angle_error(double a,double b) {return std::abs(std::remainder(a-b,2.*std::acos(-1.)));}
std::string mode_sequence(const hj::Plan& plan) {
  std::string modes;
  for (const auto& phase : plan.phases) {
    if (phase.kind == hj::Kind::Motion) modes += letter(phase.mode);
  }
  return modes;
}
Value diagnostics(const hj::Request& r,const hj::Plan& p) {
  const size_t n=r.vehicles.size();
  Value v;
  double pos=0,yaw=0,speed=0,curvature=0,odist=0,spin=0,cruise=0,longest=0;
  unsigned internal_stops=0,aux=0;
  const hj::Phase* previous=nullptr;
  for(const auto& ph:p.phases) {
    if(ph.kind!=hj::Kind::Motion)continue;
    if(previous && ph.mode==hj::Mode::A && previous->mode==hj::Mode::A &&
        std::equal(ph.gear.begin(),ph.gear.begin()+n,previous->gear.begin())) ++internal_stops;
    previous=&ph;
    if(ph.mode!=hj::Mode::A)++aux;
    if(ph.mode==hj::Mode::S)
      for(size_t b=0;b<n;++b)spin+=std::abs(ph.heading1[b]-ph.heading0[b]);
    double distance=0;
    auto last=hj::evaluate_phase(r,ph,0.0);
    const unsigned steps=static_cast<unsigned>(std::ceil(ph.duration/.04));
    bool moving=false;unsigned slow=0;
    for(unsigned j=1;j<=steps;++j) {
      const auto sample=hj::evaluate_phase(r,ph,ph.duration*j/steps);
      distance+=std::hypot(sample.reference.x-last.reference.x,sample.reference.y-last.reference.y);
      if(ph.mode==hj::Mode::A) {
        bool stopped=true;
        for(size_t b=0;b<n;++b) stopped=stopped && std::abs(sample.bodies[b].vx)<.012;
        if(stopped && moving)++slow;
        if(!stopped){if(moving && slow*ph.duration/steps>=.08)++internal_stops;moving=true;slow=0;}
      }
      last=sample;
    }
    if(ph.mode==hj::Mode::O)odist+=distance;
    if(ph.mode!=hj::Mode::A)continue;
    cruise+=distance;longest=std::max(longest,distance);
    for(size_t j=1;j<ph.pieces.size();++j) {
      const double target=double(j)/ph.pieces.size();
      double low=0,high=1;
      for(int k=0;k<60;++k){double u=(low+high)/2.;
        if(hybrid_clock::state(u,ph.cruise_ramp_fraction)[0]<target)low=u;else high=u;}
      // A symmetric physical-time probe straddles the knot to avoid rounding to the same side.
      const auto left=hj::evaluate_phase(r,ph,(low-1e-11)*ph.duration);
      const auto right=hj::evaluate_phase(r,ph,(high+1e-11)*ph.duration);
      for(size_t b=0;b<n;++b){const auto& a=left.bodies[b];const auto& c=right.bodies[b];
        pos=std::max(pos,std::hypot(a.pose.x-c.pose.x,a.pose.y-c.pose.y));
        yaw=std::max(yaw,angle_error(a.pose.yaw,c.pose.yaw));speed=std::max(speed,std::abs(a.vx-c.vx));
        curvature=std::max(curvature,std::abs(a.curvature-c.curvature));}
    }
  }
  const auto last=hj::evaluate(r,p,hj::duration(p));
  v["terminal_position_m"]=std::hypot(last.reference.x-r.goal.reference.x,last.reference.y-r.goal.reference.y);
  double endpoint_yaw=r.goal.constrain_reference_yaw?angle_error(last.reference.yaw,r.goal.reference.yaw):0.;
  for(size_t i=0;i<n;++i)if(r.goal.constrain_heading[i])
    endpoint_yaw=std::max(endpoint_yaw,angle_error(last.bodies[i].pose.yaw,r.goal.heading[i]));
  v["constrained_terminal_yaw_rad"]=endpoint_yaw;v["aux_blocks"]=aux;
  v["oblique_distance_m"]=odist;v["total_spin_rad"]=spin;v["a_length_m"]=cruise;v["longest_A_m"]=longest;
  v["internal_stops"]=internal_stops;v["join_position_m"]=pos;v["join_yaw_rad"]=yaw;
  v["join_speed_mps"]=speed;v["curvature_jump"]=curvature;
  return v;
}
Value analyze_sections(const hj::Request& r,const Value& input,hj::Clock::time_point deadline) {
  std::vector<hj::mtcg::Station> stations;
  for (const auto& row:input["stations"]) {
    const auto s=array<double,6>(row);
    stations.push_back({s[0],s[1],s[2],s[3],s[4],s[5]});
  }
  const bool joint=input.get("joint_portals",false).asBool();
  std::optional<hj::SeedGeometry> geometry;
  if(joint)geometry.emplace(r);
  const auto result=(joint?hj::mtcg::analyze_joint(r,stations,input.get("prefilter",true).asBool(),deadline,*geometry):
                            hj::mtcg::analyze(r,stations,input.get("prefilter",true).asBool(),deadline));
  const auto station_count=joint?result.station_count:stations.size();
  Value out;
  out["status"]=result.complete?"ANALYZED":"INCOMPLETE";
  const auto time_witness=[&](const std::vector<std::size_t>& ids) {
    Value out;
    hj::Plan motions;
    std::size_t station=0;
    for (auto id:ids) {
      if (!std::binary_search(result.spatially_certified.begin(),result.spatially_certified.end(),id))
        throw std::invalid_argument("uncertified MTCG witness id");
      const auto& edge=result.trials[id];
      if (edge.from!=station) throw std::invalid_argument("disconnected MTCG witness");
      station=edge.to;
      auto ph=edge.motion;
      if (ph.mode!=hj::Mode::S) {
        auto prev=hj::evaluate_geometry(r,ph,0.);
        hj::Headings travel{};
        for (int j=1;j<=12;++j) {
          auto next=hj::evaluate_geometry(r,ph,j/12.);
          for (std::size_t i=0;i<r.vehicles.size();++i) {
            const auto& p=prev.bodies[i].pose;
            const auto& q=next.bodies[i].pose;
            travel[i]+=std::hypot(q.x-p.x,q.y-p.y);
          }
          prev=next;
        }
        const auto& l=r.limits;
        hj::search_detail::time_linear_phase(ph,*std::max_element(travel.begin(),travel.end()),
          l.speed,l.acceleration,l.jerk,l.min_motion_duration);
      }
      motions.phases.push_back(std::move(ph));
    }
    if (station+1!=station_count || motions.phases.empty())
      throw std::invalid_argument("MTCG witness did not reach terminal station");
    const auto timed=[&](const hj::Plan& shape) {
      auto solution=hj::retime_geometry(r,shape,deadline);
      hj::search_detail::align_terminal(r,{deadline,{}},solution);
      if (solution.plan && !hj::route_satisfied(r.ordered_reference_gates,*solution.plan,deadline)) {
        solution.plan.reset();
        solution.reason="ORDERED_REFERENCE_GATES";
      }
      return solution;
    };
    if(joint){
      auto solved=hj::mtcg::time_joint(r,motions,deadline,*geometry);
      out["shared_cruise_clock"]=true;
      out["reason"]=solved.reason; out["terminal_alignment"]=solved.terminal_alignment;
      out["status"]=solved.plan?"CERTIFIED_WITNESS":"UNCERTIFIED_WITNESS";
      if(solved.plan){
        out["plan"]=encode(*solved.plan,r.vehicles.size());out["duration_s"]=hj::duration(*solved.plan);
        out["mode_sequence"]=mode_sequence(*solved.plan);
      }
      return out;
    }
    auto solved=timed(motions);
    const auto aligned=[](const hj::Result& result) {
      return result.terminal_alignment=="aligned" || result.terminal_alignment=="already_aligned";
    };
    if (solved.plan) out["section_stop_duration_s"]=hj::duration(*solved.plan);
    out["shared_cruise_clock"]=false;
    const auto continuous=hj::mtcg::join_cruises(r,motions,deadline);
    if (continuous.phases.size()<motions.phases.size() && hj::Clock::now()<deadline) {
      auto refined=timed(continuous);
      out["refinement_reason"]=refined.reason;
      if (refined.plan && (!solved.plan || (aligned(refined)!=aligned(solved) ? aligned(refined) :
                                     hj::duration(*refined.plan)<hj::duration(*solved.plan)))) {
        solved=std::move(refined);
        out["shared_cruise_clock"]=true;
      }
    }
    out["reason"]=solved.reason;
    out["terminal_alignment"]=solved.terminal_alignment;
    if (solved.plan) {
      out["status"]="CERTIFIED_WITNESS";
      out["plan"]=encode(*solved.plan,r.vehicles.size());
      out["duration_s"]=hj::duration(*solved.plan);
      out["mode_sequence"]=mode_sequence(*solved.plan);
    } else {
      out["status"]="UNCERTIFIED_WITNESS";
    }
    return out;
  };
  if (input.isMember("witness_ids") && result.complete) {
    std::vector<std::size_t> ids;
    for (const auto& id:input["witness_ids"]) {
      if (!id.isUInt64()) throw std::invalid_argument("invalid MTCG witness id");
      ids.push_back(id.asUInt64());
    }
    return time_witness(ids);
  }
  if (input.get("probe",false).asBool() && result.complete) {
    const auto started=hj::Clock::now();
    const auto probe=hj::mtcg::connect(r,result,station_count,deadline);
    out["connection_s"]=std::chrono::duration<double>(hj::Clock::now()-started).count();
    out["connected"]=!probe.edges.empty();
    out["furthest"]=Json::UInt64(probe.furthest);
    out["earliest"]=Json::UInt64(probe.earliest);
    if(!probe.edges.empty())out["meeting"]=Json::UInt64(probe.meeting);
    if (!probe.complete) out["status"]="INCOMPLETE";
    if (!probe.edges.empty()) out["witness"]=time_witness(probe.edges);
  }
  for(const auto& [why,n]:result.rejections)out["rejections"][why]=Json::UInt64(n);
  out["construction_s"]=result.construction_s;
  out["assessment_s"]=result.assessment_s;
  out["trials"]=Json::UInt64(result.trials.size());
  out["screened_out"]=Json::UInt64(result.screened_out);
  out["swept"]=Json::UInt64(result.swept);
  out["inconclusive"]=Json::UInt64(result.inconclusive);
  out["certified_ids"]=json_array(result.spatially_certified);
  out["sections"]=Value(Json::arrayValue);
  for (std::size_t k=0;k<station_count;++k) {
    Value counts;
    for (const char* name:{"A","O","S","A_pivot"}) counts[name]=0;
    out["sections"].append(counts);
  }
  for (auto index:result.spatially_certified) {
    const auto& edge=result.trials[index];
    const std::string kind=edge.from==edge.to && edge.motion.mode==hj::Mode::A ?
      "A_pivot" : std::string(1,letter(edge.motion.mode));
    auto& count=out["sections"][Json::ArrayIndex(edge.from)][kind];
    count=count.asUInt()+1;
    if (input.get("boundaries",false).asBool()) {
      Value witness;
      witness["id"]=Json::UInt64(index);
      witness["from"]=Json::UInt64(edge.from); witness["to"]=Json::UInt64(edge.to);
      witness["mode"]=std::string(1,letter(edge.motion.mode));
      witness["gear"]=json_vehicle_array(edge.motion.gear,r.vehicles.size());
      for (auto u:{0.,1.}) {
        auto s=hj::evaluate_geometry(r,edge.motion,u);
        Value b;
        b["reference"]=json_array(std::array{s.reference.x,s.reference.y,s.reference.yaw});
        for (std::size_t i=0;i<r.vehicles.size();++i) {
          b["heading"].append(s.bodies[i].pose.yaw);
          b["curvature"].append(s.bodies[i].curvature);
          b["oblique_angle"].append(s.bodies[i].oblique_angle);
        }
        witness[u==0.?"entry":"exit"]=b;
      }
      out["relations"].append(witness);
    }
  }
  return out;
}

Value run(const Value& input) {
  auto begin=hj::Clock::now();
  const auto operation=input["operation"].asString();
  if (operation=="assembly_search")
    return assembly_search(input,begin);
  if (operation=="assembly_schedule" || operation=="assembly_pair")
    return assembly_operation(input,operation,begin);
  auto r=request(input["request"],operation=="check_footprint");
  const auto polygon=cargo_polygon(input["request"]["cargo_polygon"]);
  if (operation=="check_footprint") return check_footprint(r,polygon,input);
  r.cargo_polygon=polygon;
  const auto& opt=input["options"];
  if (opt.isObject()) {
    r.replay_cargo_polygon=cargo_polygon(opt["replay_cargo_polygon"]);
    r.replay_cargo_padding=opt.get("replay_cargo_padding",0.).asDouble();
  }
  const auto gates=route_gates(input["request"]["ordered_reference_gates"]);
  r.ordered_reference_gates=gates;
  const double budget=input["budget_s"].asDouble();
  auto deadline=begin+std::chrono::duration_cast<hj::Clock::duration>(std::chrono::duration<double>(budget));
  Value out;
  if (operation=="mtcg_sections") {
    if (input.isMember("plan") || input.isMember("motion"))
      throw std::invalid_argument("MTCG section analysis requires blind inputs");
    return analyze_sections(r,input,deadline);
  }
  if (operation=="certify" || operation=="sample") {
    const auto trajectory=plan(input["plan"],r.vehicles.size());
    auto proof=hj::certify(r,trajectory,deadline);
    if (proof.executable && !hj::route_satisfied(gates,trajectory,deadline))
      proof={false,"ORDERED_REFERENCE_GATES"};
    if (operation=="certify") return audit(proof);
    out["audit"]=audit(proof);
    if (proof.executable)
      out["trajectory"]=sample_coupled_plan(r,trajectory,input.get("period_s",.025).asDouble());
    return out;
  }
  if (!gates.empty() && (operation=="docking" || operation=="docking_graph"))
    throw std::invalid_argument("docking cannot satisfy ordered reference gates");
  if (!polygon.empty() && operation!="solve" && operation!="retime_geometry")
    throw std::invalid_argument("only coupled transport planning supports a polygonal payload");
  if ((operation!="solve" && operation!="docking" && operation!="docking_graph" &&
       operation!="assembly_approach" && operation!="retime_geometry" && operation!="hybrid_astar_a") ||
      input.isMember("plan") || (input.isMember("motion") && operation!="retime_geometry"))
    throw std::invalid_argument("unrecognized or non-blind solve");
  hj::SolveOptions options;
  options.single_passage=operation=="solve" && r.vehicles.size()==1 && !r.cargo;
  if (opt.isObject()) {
    for (char c:opt["sequence"].asString()) options.initial_sequence.push_back(mode(c));
    options.enable_edits=opt.get("enable_edits",options.enable_edits).asBool();
    options.movable_switches=opt.get("movable_switches",options.movable_switches).asBool();
    const auto& seed=opt["reference_seed"];
    if (!seed.isNull() && (!seed.isArray() || seed.size()<2 || seed.size()>4096))
      throw std::invalid_argument("reference_seed requires 2 to 4096 reference points");
    for (const auto& point:seed) {
      const auto xy=array<double,2>(point);
      if (!std::isfinite(xy[0]) || !std::isfinite(xy[1]))
        throw std::invalid_argument("reference_seed requires finite coordinates");
      options.reference_seed.push_back({xy[0],xy[1]});
    }
    const auto& headings=opt["reference_seed_yaw"];
    if (!headings.isNull() && (!headings.isArray() || headings.size()!=seed.size()))
      throw std::invalid_argument("reference_seed_yaw requires one heading per point");
    for (const auto& heading:headings) {
      if (!heading.isNumeric() || !std::isfinite(heading.asDouble()))
        throw std::invalid_argument("reference_seed_yaw requires finite headings");
      options.reference_seed_yaw.push_back(heading.asDouble());
    }
  }
  const bool ackermann=operation=="hybrid_astar_a";
  const bool standalone=ackermann || (options.single_passage && !input.get("assembly_compact",false).asBool()
    && options.initial_sequence.empty() && options.reference_seed.empty() && options.enable_edits);
  hj::SingleStats stats;
  auto solution=standalone?hj::solve_single(r,deadline,{},ackermann,&stats):
    operation=="retime_geometry"?hj::retime_geometry(r,plan(input["motion"],r.vehicles.size()),deadline):
    operation=="docking_graph"?hj::solve_docking_graph(r,deadline):
    operation=="assembly_approach"?hj::solve_assembly_approach(r,deadline,{},options):
    operation=="docking"?hj::solve_docking(r,deadline):hj::solve(r,deadline,{},options);
  if (solution.plan && !hj::route_satisfied(gates,*solution.plan,hj::Clock::now()+std::chrono::seconds(2))) {
    solution.plan.reset();
    solution.status="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
    solution.reason="ORDERED_REFERENCE_GATES";
  }
  auto wall=std::chrono::duration<double>(hj::Clock::now()-begin).count();
  out["wall_s"]=wall; out["deadline_overrun_s"]=std::max(0.,wall-budget);
  out["status"]=solution.status; out["reason"]=solution.reason;
  out["terminal_alignment"]=solution.terminal_alignment;
  out["first_certified_s"]=solution.first_certified_s;
  out["first_policy_compliant_s"]=solution.first_policy_compliant_s;
  out["trace"]=json_array(solution.trace);
  out["stage_times"]["seed_s"]=solution.seed_seconds;
  out["stage_times"]["edit_s"]=solution.edit_seconds;
  if (standalone) {
    auto& times=out["stage_times"];
    times["search_s"]=stats.search_s;
    times["geometry_s"]=stats.geometry_s;
    times["retime_s"]=stats.retime_s;
    times["internal_certify_s"]=stats.internal_certify_s;
    out["expansions"]=out["expanded_nodes"]=Json::UInt64(stats.expanded_nodes);
    out["collision_queries"]=Json::UInt64(stats.collision_queries);
    out["analytic_attempts"]=Json::UInt64(stats.analytic_attempts);
    out["accepted_shortcuts"]=Json::UInt64(stats.accepted_shortcuts);
    out["feasible_candidates"]=Json::UInt64(stats.feasible_candidates);
    out["rejected_candidates"]=Json::UInt64(stats.rejected_candidates);
    if(stats.feasible_candidates)out["minimum_duration_s"]=stats.minimum_s;
    if(stats.clock_parent_plan)out["clock_parent_plan"]=encode(*stats.clock_parent_plan,1);
    auto& trace=out["candidate_trace"];
    trace=Value(Json::arrayValue);
    for(const auto& row:stats.candidates){
      Value item;
      item["source"]=row.source;
      item["reason"]=row.reason;
      item["elapsed_s"]=row.elapsed;
      item["selected"]=row.selected;
      if(row.parent_index>=0)item["parent_index"]=row.parent_index;
      if(row.seconds>0.)item["pure_a"]=row.pure_a;
      if(row.seconds>0.){
        item["duration_s"]=row.seconds;
        item["length_m"]=row.length;
        item["switches"]=row.switches;
        item["stops"]=row.stops;
        item["reversals"]=row.reversals;
      }
      trace.append(item);
    }
  }
  out["stage_times"]["attempts"]=Value(Json::arrayValue);
  for(const auto& a:solution.attempts) {
    Value x;
    x["proposal"]=a.proposal;x["status"]=a.status;x["nlp_build_s"]=a.nlp_build_s;
    x["nlp_solve_s"]=a.nlp_solve_s;x["certify_s"]=a.certify_s;x["wall_s"]=a.wall_s;
    out["stage_times"]["attempts"].append(x);
  }
  if (solution.plan) {
    const bool assembly_compact = r.vehicles.size() == 1 && !r.cargo &&
      input.get("assembly_compact", false).asBool();
    if (assembly_compact && solution.reason=="CERTIFIED_REVERSE_DOCK_GUIDE")
      out["assembly_graph_path"]=true;
    auto proof=hj::certify(r,*solution.plan,hj::Clock::now()+std::chrono::seconds(5));
    if (assembly_compact && input.get("assembly_retime",false).asBool() && proof.executable) {
      const auto start=hj::Clock::now();
      const auto revised=hj::retime_assembly_approach(r,*solution.plan,start+std::chrono::seconds(2));
      out["retimed_motion"]=false;
      if (revised) {
        solution.plan=*revised;
        out["retimed_motion"]=true;
      }
      out["assembly_retime_s"]=std::chrono::duration<double>(hj::Clock::now()-start).count();
    }
    out["plan"]=encode(*solution.plan,r.vehicles.size());
    out["duration_s"]=hj::duration(*solution.plan);
    if (!assembly_compact) {
      out["metrics"]=diagnostics(r,*solution.plan);
      const auto scored=hj::score_policy(r,*solution.plan,hj::Clock::now()+std::chrono::seconds(5));
      auto& m=out["metrics"];
      m["aux_blocks"]=scored.auxiliary_blocks;m["auxiliary_cost"]=scored.auxiliary_cost;m["execution_cost"]=scored.execution_cost;
      m["policy_reference_length_m"]=scored.reference_length;m["steering_effort"]=scored.steering_effort;
      m["jerk_effort"]=scored.jerk_effort;m["clearance_effort"]=scored.clearance_effort;
    }
    out["metrics"]["mode_sequence"]=mode_sequence(*solution.plan);
    out["audit"]=audit(proof);
  }
  out["actual_backend"]=ackermann?"hybrid_astar_a":
    r.vehicles.size()==1?"single_hybrid_joint_cpp":"formation_hybrid_joint_cpp";
  return out;
}
}
int main() {
  std::string line;
  Json::CharReaderBuilder reader;
  Json::StreamWriterBuilder writer; writer["indentation"]="";
  while (std::getline(std::cin,line)) {
    try {
      Value input; std::string err;
      std::unique_ptr<Json::CharReader> parser(reader.newCharReader());
      if (!parser->parse(line.data(),line.data()+line.size(),&input,&err)) throw std::runtime_error(err);
      std::cout << Json::writeString(writer,run(input)) << std::endl;
    } catch (const std::exception& e) {
      Value error; error["status"]="input_or_runtime_error"; error["reason"]=e.what();
      std::cout << Json::writeString(writer,error) << std::endl;
    }
  }
}
