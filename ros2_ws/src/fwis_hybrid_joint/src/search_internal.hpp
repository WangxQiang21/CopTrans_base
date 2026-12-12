#pragma once
#include "fwis_hybrid_joint/model.hpp"
#include "seed_geometry.hpp"
#include <cmath>

namespace fwis_hybrid_joint::search_detail {
using Point=fwis_planning_core::Point2d;
using Route=std::vector<Point>;
constexpr double pi=3.14159265358979323846;
inline double delta(double a,double b){return std::remainder(b-a,2*pi);}
inline double distance(Point a,Point b){return std::hypot(a.x-b.x,a.y-b.y);}
struct Run {
  Clock::time_point end;
  const Cancel& cancel;
  SeedGeometry* geometry{};
  bool stop()const{return Clock::now()>=end || (cancel && cancel());}
  Run until(Clock::time_point limit)const{return {std::min(end,limit),cancel,geometry};}
  Audit check(const Request& r,const Plan& plan)const{
    return geometry?geometry->check(r,plan,end,cancel):certify(r,plan,end,cancel);
  }
};
Result retime_selected(const Request&,const Plan&,const Run&);
Point interpolate(const Route&,double fraction);
double central_tangent(const Route&);
Piece stationary_piece(const Pose2d&);
void time_linear_phase(Phase&,double length,double speed,double acceleration,double jerk,double dwell);
void append_motion(const Request&,Plan&,Phase);
Phase stationary_spin(const Request&,const Sample&,const Headings&);
Phase straight_motion(const Request&,const Pose2d&,const Pose2d&,int gear);
std::optional<Plan> single_cruise(const Request&,const Route& guide,const Run&,
    const fwis_planning_core::CollisionKernel* map=nullptr);
std::optional<Plan> single_corridor_cruise(const Request&,const Route& guide,const Run&);
std::optional<Plan> forward_trees(const Request&,const Run&,const std::function<double(Pose2d,bool)>&);
std::optional<Plan> single_channel_motion(const Request&,const Route&,const Run&);
std::optional<Plan> single_channel_motion(const Request&,const Plan&,const Run&);
void refine_standalone_junctions(const Request&,Plan&,const Run&);
void refine_passage_junctions(const Request&,Plan&,const Run&);
std::optional<Plan> single_forward_fit(const Request&,const Route&,const Run&);
std::optional<Plan> single_narrow_docking(const Request&,const Route& guide,const Run&);
void align_terminal(const Request&,const Run&,Result&);
class ActionCandidates;
void plan_formation_actions(const Request&,const std::vector<std::array<double,4>>& obstacles,
                            const Run&,ActionCandidates&,Result&);
double refine_formation_actions(const Request&,const std::vector<std::array<double,4>>& obstacles,
                                const Run&,Plan,ActionCandidates&);
}
