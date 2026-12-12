#include "single_lattice.hpp"
#include "single_links.hpp"
#include "fwis_hybrid_joint/assembly_geometry.hpp"
#include "fwis_hybrid_joint/route.hpp"
#include <tuple>

namespace fwis_hybrid_joint {
namespace {
using namespace lattice;
using namespace std::chrono_literals;
double seconds(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
struct Timer {
  double& sum;
  Clock::time_point begin=Clock::now();
  ~Timer(){sum+=seconds(begin);}
};

// An absolute window anchored at the fastest certified plan. In particular,
// near-ties cannot chain across the window in a different insertion order.
struct Pool {
  const Request& r;
  const World& map;
  Clock::time_point start;
  bool only_a;
  SingleStats& stats;
  Result result;
  struct Entry {std::size_t trace; Plan plan;};
  std::vector<Entry> feasible;
  Pool(const Request& req,const World& m,Clock::time_point t,bool pure)
    : r(req),map(m),start(t),only_a(pure),stats(m.stats) {
    result.status="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
    result.reason="HYBRID_ASTAR_OPEN_EMPTY";
  }
  bool reject(std::string source,std::string reason) {
    ++stats.rejected_candidates;
    if(feasible.empty())result.reason=reason;
    if(stats.candidates.size()<512)stats.candidates.push_back({source,reason,seconds(start)});
    return false;
  }
  bool offer(const std::string& name,Plan plan,int parent=-1,bool already_checked=false) {
    if(map.run.stop())return reject(name,"DEADLINE");
    Timer scope{stats.internal_certify_s};
    if(!already_checked){
      const auto proof=certify(r,plan,map.run.end,map.run.cancel);
      if(!proof.executable)return reject(name,proof.reason);
    }
    if(!route_satisfied(r.ordered_reference_gates,plan,map.run.end,map.run.cancel))
      return reject(name,"ORDERED_REFERENCE_GATES");
    SingleCandidate row{name,"CERTIFIED",seconds(start),duration(plan)};
    row.parent_index=parent;
    const Phase* previous=nullptr;
    for(const auto& ph:plan.phases){
      if(ph.kind!=Kind::Motion)continue;
      row.pure_a &= ph.mode==Mode::A;
      if(only_a && ph.mode!=Mode::A)return reject(name,"NOT_ACKERMANN");
      if(previous){
        ++row.stops;
        row.switches+=previous->mode!=ph.mode;
        row.reversals+=previous->mode==Mode::A && ph.mode==Mode::A && previous->gear[0]!=ph.gear[0];
      }
      previous=&ph;
      if(ph.mode==Mode::S)continue;
      // Distance is only the last tiebreaker. Integrate the same continuous
      // spatial curve, independently of the station clock.
      auto p=evaluate_geometry(r,ph,0.).reference;
      const int n=std::max<int>(32,ph.pieces.size()*8);
      for(int i=1;i<=n;++i){
        auto q=evaluate_geometry(r,ph,double(i)/n).reference;
        row.length+=dist(p,q);
        p=q;
      }
    }
    if(map.run.stop())return reject(name,"DEADLINE");
    if(feasible.empty()){
      result.first_policy_compliant_s=result.first_certified_s=row.elapsed;
      stats.minimum_s=row.seconds;
    }
    ++stats.feasible_candidates;
    stats.minimum_s=std::min(stats.minimum_s,row.seconds);
    feasible.push_back({stats.candidates.size(),std::move(plan)});
    stats.candidates.push_back(row);
    return true;
  }
  bool fit(const std::string& name,const Plan& motion){
    Result raw;
    {
      Timer t{stats.retime_s};
      if(name=="bidirectional")raw=retime_geometry(r,motion,map.run.end,map.run.cancel);
      else {
        SeedGeometry proof(r);
        raw=search_detail::retime_selected(r,motion,{map.run.end,map.run.cancel,&proof});
      }
    }
    if(!raw.plan)return reject(name,raw.reason);
    // retime_selected has already certified the entire plan (including
    // an uncached certificate when timing used the request-local cache).
    return offer(name,std::move(*raw.plan),-1,true);
  }
  void refine(std::size_t i,Clock::time_point until){
    if(i>=feasible.size() || Clock::now()>=until)return;
    Plan joined=feasible[i].plan;
    {
      Timer t{stats.geometry_s};
      search_detail::refine_standalone_junctions(r,joined,map.run.until(until));
    }
    if(duration(joined)<duration(feasible[i].plan)-1.e-7)
      offer("rolling_fit",std::move(joined),int(feasible[i].trace));
  }
  std::size_t best()const {
    const double limit=stats.minimum_s+std::max(.10,.01*stats.minimum_s);
    auto key=[&](const Entry& e){
      const auto& row=stats.candidates[e.trace];
      return std::tuple{row.seconds>limit,row.switches,row.stops,row.reversals,row.length,row.seconds,row.source};
    };
    return std::min_element(feasible.begin(),feasible.end(),
      [&](const Entry& a,const Entry& b){return key(a)<key(b);})-feasible.begin();
  }
  // Tighten the duration of individual rest-to-rest motions. The previous
  // geometry, all polynomial joins, gears, and real wheel preparations are
  // preserved. A speed envelope only bounds the search; the interval proof
  // still checks steering acceleration, angular jerk and translational jerk.
  void adjust_clock(){
    if(feasible.empty() || map.run.stop())return;
    const auto k=best();
    auto adjusted=feasible[k].plan;
    const auto& l=r.limits;
    {
      Timer stage{stats.retime_s};
      SeedGeometry proof(r);
      for(auto& phase:adjusted.phases){
        if(phase.kind!=Kind::Motion || map.run.stop())continue;
        double lower=l.min_motion_duration;
        const unsigned count=std::clamp<unsigned>(phase.pieces.size()*6,32,480);
        for(unsigned j=0;j<=count;++j){
          auto b=evaluate_phase(r,phase,phase.duration*j/count).bodies[0];
          const double v=std::hypot(b.vx,b.vy),w=std::abs(b.wz);
          double ratio=std::max(v/l.speed,w/(phase.mode==Mode::S?l.spin_speed:l.yaw_rate));
          if(phase.mode==Mode::A){
            ratio=std::max(ratio,std::hypot(v+.5*l.track*w,.5*l.wheelbase*w)/l.wheel_speed);
            if(l.lateral_acceleration>0.)ratio=std::max(ratio,std::sqrt(v*w/l.lateral_acceleration));
          }
          lower=std::max(lower,phase.duration*ratio);
        }
        double hi=phase.duration;
        for(int i=0;i<8 && hi-lower>.006 && !map.run.stop();++i){
          phase.duration=(lower+hi)*.5;
          if(proof.check_timing(r,phase,map.run.end,map.run.cancel).audit.executable)
            hi=phase.duration;
          else lower=phase.duration;
        }
        phase.duration=hi;
      }
    }
    if(duration(adjusted)+.001<duration(feasible[k].plan) &&
       offer("clock_adjusted",std::move(adjusted),int(feasible[k].trace)) &&
       best()+1==feasible.size())stats.clock_parent_plan=feasible[k].plan;
  }
  Result finish(){
    if(map.run.cancel && map.run.cancel())result.status=result.reason="CANCELLED";
    else if(!feasible.empty()){
      auto& chosen=feasible[best()];
      auto& row=stats.candidates[chosen.trace];
      row.selected=true;
      result.status="CERTIFIED_POLICY_COMPLIANT";
      result.reason="CERTIFIED_"+row.source;
      result.plan=std::move(chosen.plan);
    }else if(map.run.stop())result.reason="SEARCH_BUDGET";
    return std::move(result);
  }
};

void search(Pool& pool){
  const auto& r=pool.r;
  const auto& map=pool.map;
  auto& stats=pool.stats;
  Pose2d p=r.start.reference,q=r.goal.reference;
  if(!map.clear(p)||!map.clear(q)){
    pool.result.reason="HYBRID_ASTAR_ENDPOINT_COLLISION";
    return;
  }
  std::vector<double> scale;
  Tree f(map,p,q,false,scale),b(map,q,p,true,scale);
  Path arcs;
  const auto split=Clock::now()+(map.run.end-Clock::now())/5*3;
  for(size_t step=0;!f.open.empty()||!b.open.empty();++step){
    map.poll();
    if(!pool.only_a && Clock::now()>=split)break;
    auto& tree=step%2?b:f;
    int i=tree.pop(map);
    if(i<0)continue;
    ++stats.expanded_nodes;
    auto path=connect(map,tree,i,step%2?f:b);
    if(!path.empty()){
      Plan motion;
      {
        Timer stage{stats.geometry_s};
        path=shorten(map,r,path);
        std::vector<Pose2d> points;
        motion=arc_geometry(r,path,points);
        for(size_t k=0;k<path.size();++k)seed_time(motion.phases[k],path[k],r.limits);
      }
      if(pool.fit("bidirectional",motion)){arcs=std::move(path);break;}
    }
    tree.expand(map,i);
  }
  auto graph=[&](bool pure){
    for(auto& motion:LinkGraph(map,r).paths(f.field,arcs,pure)){
      if(pool.fit(pure?"arc_links":"mode_links",motion))break;
    }
  };
  if(!arcs.empty())graph(true);
  const auto a=pool.best();
  if(!pool.only_a){
    graph(false);
    // A route with many reversals may hide a much shorter homotopy class.
    // Only use the old aisle fitter to propose geometry; never inherit its
    // preference between complete routes or its separate clock budget.
    if(pool.feasible.empty() || pool.stats.candidates[pool.feasible[pool.best()].trace].reversals>=4){
      std::string why;
      const auto until=map.run.until(Clock::now()+2000ms);
      auto plan=single_vehicle_aisle_guide(r,until.end,until.cancel,why,true);
      if(plan)pool.offer("aisle_fit",*plan);
      else pool.reject("aisle_fit",why);
    }
  }
  if(pool.feasible.empty())return;
  const auto first=pool.best();
  // Keep a proof window for the final per-motion clock adjustment.
  const auto until=map.run.end-std::min<Clock::duration>(500ms,
      std::max(Clock::duration::zero(),map.run.end-Clock::now())/5);
  pool.refine(first,until);
  if(first!=a && duration(pool.feasible[a].plan)<1.5*stats.minimum_s)pool.refine(a,until);
  if(a!=0 && first!=0 && duration(pool.feasible[0].plan)<1.5*stats.minimum_s)
    pool.refine(0,until);
  pool.adjust_clock();

}
} // namespace

Result solve_single(const Request& r,Clock::time_point deadline,const Cancel& cancel,
                    bool only_a,SingleStats* diagnostics){
  const auto begin=Clock::now();
  SingleStats local;
  auto& stats=diagnostics?*diagnostics:local;
  stats={};
  Result fail;
  if(cancel && cancel()){fail.status=fail.reason="CANCELLED";return fail;}
  fail.status="INVALID_REQUEST";
  fail.reason="INVALID_SINGLE_REQUEST";
  if(!r.grid || !r.grid->width() || !r.grid->height() || r.vehicles.size()!=1 || r.cargo || r.vehicles[0][0] || r.vehicles[0][1] ||
     !(r.limits.radius>0.) || !(r.limits.speed>0.) || !(r.limits.yaw_rate>0.) ||
     !(r.limits.steer_rate>0.) || !(r.limits.steer_acceleration>0.) ||
     !(r.vehicles[0][2]>0.) || !(r.vehicles[0][3]>0.))return fail;
  for(auto* boundary:{&r.start,&r.goal}){
    const auto& p=boundary->reference;
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.yaw))return fail;
  }
  fail.status="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
  fail.reason="SEARCH_BUDGET";
  if(deadline<=begin)return fail;
  // Reserve a small part of the caller's budget for destruction and dispatch.
  const auto end=deadline-std::min<Clock::duration>(45ms,(deadline-begin)/20);
  try{
    World map(r,{end,cancel},stats);
    Pool pool(r,map,begin,only_a);
    try{search(pool);}catch(const Interrupted&){}
    stats.search_s=std::max(0.,seconds(begin)-stats.retime_s-stats.geometry_s-stats.internal_certify_s);
    return pool.finish();
  }catch(const Interrupted&){
    if(cancel && cancel())fail.status=fail.reason="CANCELLED";
    return fail;
  }
}
} // namespace fwis_hybrid_joint
