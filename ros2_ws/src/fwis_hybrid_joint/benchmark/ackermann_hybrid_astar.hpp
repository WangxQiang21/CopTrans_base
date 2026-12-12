#pragma once

#include "../src/search_internal.hpp"
#include <fwis_common/reeds_shepp.hpp>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace fwis_hybrid_joint::benchmark {
constexpr double position_bin = .10;
constexpr int heading_bins = 36;
constexpr double primitive_length = .20;
constexpr double max_arc_span_angle = .045;
constexpr double pi = search_detail::pi;

struct Arc {
  double travel, curvature;  // Travel is signed, curvature is relative to the body.
};

struct AckermannResult {
  Result timed;
  Plan geometry;
  std::vector<Pose2d> waypoints;
  std::vector<Arc> arcs;
  double search_s{}, geometry_s{}, retime_s{};
  std::size_t expansions{};
};

inline Pose2d advance(Pose2d q, Arc a) {
  // Exact signed Ackermann circle integration, also used by the historical
  // Hybrid A* node. The centred form has a well-conditioned straight limit.
  const double half = .5*a.travel*a.curvature;
  const double chord = a.travel*(std::abs(half)<1e-9 ? 1. : std::sin(half)/half);
  return {q.x+chord*std::cos(q.yaw+half), q.y+chord*std::sin(q.yaw+half),
          std::remainder(q.yaw+2.*half,2.*pi)};
}

inline Quintic arc_axis(double x, double end, double v, double end_v, double a, double end_a) {
  return {x, x+v/5., x+2.*v/5.+a/20., end-2.*end_v/5.+end_a/20., end-end_v/5., end};
}

inline Plan arc_geometry(const Request& request, const std::vector<Arc>& arcs, std::vector<Pose2d>& poses) {
  Plan plan;
  auto q = request.start.reference;
  poses = {q};
  for (auto arc : arcs) {
    const int gear = arc.travel > 0. ? 1 : -1;
    const auto end = advance(q, arc);
    // Fifth-order Hermite circle approximations match position, tangent and
    // curvature exactly. Subdivide by angle until the residual third
    // derivative mismatch is below the common C3 check. A straight is exact.
    const unsigned pieces = std::max(1., std::ceil(std::abs(arc.travel*arc.curvature)/max_arc_span_angle));
    const double s = arc.travel / pieces;
    Phase phase;
    phase.gear[0] = gear;
    phase.heading0[0] = q.yaw;
    phase.heading1[0] = end.yaw;
    for (unsigned i=0; i<pieces; ++i) {
      const auto a = advance(q, {i*s, arc.curvature});
      const auto b = advance(q, {(i+1)*s, arc.curvature});
      const double normal = s*s*arc.curvature;
      phase.pieces.push_back({
        arc_axis(a.x, b.x, s*std::cos(a.yaw), s*std::cos(b.yaw), -normal*std::sin(a.yaw), -normal*std::sin(b.yaw)),
        arc_axis(a.y, b.y, s*std::sin(a.yaw), s*std::sin(b.yaw), normal*std::cos(a.yaw), normal*std::cos(b.yaw)),
        {}});
    }
    const auto& l = request.limits;
    const double speed = std::min(l.speed, arc.curvature == 0. ? l.speed : l.yaw_rate/std::abs(arc.curvature));
    search_detail::time_linear_phase(phase, std::abs(arc.travel), speed, l.acceleration, l.jerk, l.min_motion_duration);
    plan.phases.push_back(std::move(phase));
    q = end;
    poses.push_back(q);
  }
  return plan;
}

inline std::vector<Arc> merge_constant_arcs(const std::vector<Arc>& input) {
  std::vector<Arc> arcs;
  for (auto arc : input) {
    if (!arcs.empty() && arc.curvature == arcs.back().curvature && arc.travel*arcs.back().travel > 0.)
      arcs.back().travel += arc.travel;
    else
      arcs.push_back(arc);
  }
  return arcs;
}

inline AckermannResult hybrid_astar_a(const Request& r, Clock::time_point deadline) {
  const auto begin = Clock::now();
  AckermannResult output;
  output.timed.status = "NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
  output.timed.reason = "HYBRID_ASTAR_OPEN_EMPTY";
  if (r.vehicles.size() != 1 || r.cargo || r.limits.radius <= 0. || !r.grid)
    throw std::invalid_argument("Ackermann Hybrid A* requires a single chassis");
  const Pose2d start = r.start.reference, goal = r.goal.reference;
  const auto seconds = [](auto t) {return std::chrono::duration<double>(Clock::now()-t).count();};
  const fwis_planning_core::CollisionKernel collision(*r.grid, r.vehicles);
  const auto clear = [&](Pose2d q, double padding=0.) {
    return collision.check(q, &q.yaw, 1, padding).reason == fwis_planning_core::CollisionReason::clear;
  };
  if (!clear(start) || !clear(goal)) {
    output.timed.reason = "HYBRID_ASTAR_ENDPOINT_COLLISION";
    return output;
  }
  const double corner = .5*std::hypot(r.vehicles[0][2], r.vehicles[0][3]);
  const auto swept = [&](Pose2d p, Arc arc) {
    const int intervals = std::max(1., std::ceil(std::abs(arc.travel)/.04));
    const double step = arc.travel/intervals;
    const double padding = .5*std::abs(step)*(1.+corner*std::abs(arc.curvature));
    for (int i=0; i<intervals; ++i)
      if (!clear(advance(p, {(i+.5)*step, arc.curvature}), padding)) return false;
    return true;
  };
  const auto origin = r.grid->origin();
  const int width = std::ceil(r.grid->width()*r.grid->resolution()/position_bin);
  const int height = std::ceil(r.grid->height()*r.grid->resolution()/position_bin);
  const auto cell = [&](Pose2d q) {
    return std::clamp(int(std::floor((q.x-origin.x)/position_bin)), 0, width-1) +
           width*std::clamp(int(std::floor((q.y-origin.y)/position_bin)), 0, height-1);
  };
  using Queue = std::priority_queue<std::pair<double,int>, std::vector<std::pair<double,int>>, std::greater<>>;
  Queue wave;
  std::vector<double> distance(width*height, std::numeric_limits<double>::infinity());
  const int target = cell(goal);
  wave.emplace(0., target);
  distance[target] = 0.;
  while (!wave.empty() && Clock::now() < deadline) {
    const auto [cost, id] = wave.top();
    wave.pop();
    if (distance[id] != cost) continue;
    for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
      if (!dx && !dy) continue;
      const int x=id%width+dx, y=id/width+dy;
      if (x<0 || y<0 || x>=width || y>=height) continue;
      const int to=y*width+x;
      const double next=cost+position_bin*std::hypot(dx,dy);
      if (next >= distance[to] ||
          r.grid->occupied((x+.5)*position_bin/r.grid->resolution(),
                           (y+.5)*position_bin/r.grid->resolution())) continue;
      distance[to]=next;
      wave.emplace(next,to);
    }
  }
  // The grid guide ranks the open queue. It is not an optimality certificate.
  const auto heuristic = [&](Pose2d q) {
    const double d = std::hypot(q.x-goal.x,q.y-goal.y);
    const double guide = distance[cell(q)];
    return std::max({d, std::isfinite(guide) ? guide : d,
                     r.limits.radius*std::abs(search_detail::delta(q.yaw,goal.yaw))});
  };
  const auto key = [&](Pose2d q, int gear) {
    const int yaw = (int(std::lround(q.yaw*heading_bins/(2*pi)))+heading_bins)%heading_bins;
    return (std::uint64_t(cell(q))*heading_bins+yaw)*2+(gear < 0);
  };
  struct Node {Pose2d pose; double cost; int gear, parent; Arc arc;};
  std::vector<Node> nodes{{start,0.,1,-1,{}}};
  std::unordered_map<std::uint64_t,int> closed{{key(start,1),0}};
  Queue open;
  open.emplace(heuristic(start),0);
  // A small curvature reserve prevents the polynomial representation of the
  // analytic arc from exceeding the same certified minimum radius.
  const double radius = r.limits.radius*1.001;
  const auto join = [&](Pose2d p) -> std::optional<std::vector<Arc>> {
    const auto path = fwis::reeds_shepp(p.x,p.y,p.yaw,goal.x,goal.y,goal.yaw,radius);
    std::vector<Arc> suffix;
    for (const auto& segment : path.segs) {
      if (segment.length < 1e-7) continue;
      const Arc arc{segment.direction*segment.length,
                    (segment.type=='L' ? 1. : segment.type=='R' ? -1. : 0.)/radius};
      if ((!r.allow_reverse && arc.travel < 0.) || !swept(p,arc)) return std::nullopt;
      suffix.push_back(arc);
      p=advance(p,arc);
    }
    if (std::hypot(p.x-goal.x,p.y-goal.y) > 1e-5 ||
        std::abs(search_detail::delta(p.yaw,goal.yaw)) > 1e-5) return std::nullopt;
    return suffix;
  };
  double geometry_s=0., retime_s=0.;
  while (!open.empty() && Clock::now() < deadline) {
    const auto id=open.top().second;
    open.pop();
    const auto node=nodes[id];
    if (closed.at(key(node.pose,node.gear)) != id) continue;
    const double to_goal=std::hypot(node.pose.x-goal.x,node.pose.y-goal.y);
    ++output.expansions;
    if ((id==0 || (to_goal<3.5 && (output.expansions%5==0 || to_goal<.30)))) {
      if (const auto suffix=join(node.pose)) {
        std::vector<Arc> arcs;
        for (int k=id; nodes[k].parent>=0; k=nodes[k].parent) arcs.push_back(nodes[k].arc);
        std::reverse(arcs.begin(),arcs.end());
        arcs.insert(arcs.end(),suffix->begin(),suffix->end());
        if (!arcs.empty()) {
          output.arcs=arcs;
          auto stage=Clock::now();
          output.geometry=arc_geometry(r,merge_constant_arcs(arcs),output.waypoints);
          geometry_s+=seconds(stage);
          stage=Clock::now();
          output.timed=retime_geometry(r,output.geometry,deadline);
          retime_s+=seconds(stage);
          if (output.timed.plan) {
            output.timed.first_certified_s=seconds(begin);
            output.timed.first_policy_compliant_s=output.timed.first_certified_s;
            break;
          }
        }
      }
    }
    for (int gear : {1,-1}) {
      if (gear<0 && !r.allow_reverse) continue;
      for (int turn : {-2,-1,0,1,2}) {
        const Arc arc{gear*primitive_length,turn/(2.*radius)};
        const auto pose=advance(node.pose,arc);
        const auto k=key(pose,gear);
        const double cost=node.cost + primitive_length*(gear>0 ? 1. : 1.15) +
                          (node.parent>=0 && gear!=node.gear ? .35 : 0.);
        const auto known=closed.find(k);
        if ((known!=closed.end() && nodes[known->second].cost<=cost) || !swept(node.pose,arc)) continue;
        const int next=nodes.size();
        nodes.push_back({pose,cost,gear,id,arc});
        closed[k]=next;
        open.emplace(cost+heuristic(pose),next);
      }
    }
  }
  output.geometry_s=geometry_s;
  output.retime_s=retime_s;
  output.search_s=std::max(0.,seconds(begin)-geometry_s-retime_s);
  if (!output.timed.plan && Clock::now()>=deadline)
    output.timed.reason="HYBRID_ASTAR_DEADLINE:"+output.timed.reason;
  return output;
}
}  // namespace fwis_hybrid_joint::benchmark
