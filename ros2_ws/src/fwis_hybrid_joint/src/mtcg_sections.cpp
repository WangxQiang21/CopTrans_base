#include "mtcg_sections.hpp"
#include "search_internal.hpp"
#include "channel_spline.hpp"
#include "action_search.hpp"
#include "fwis_hybrid_joint/route.hpp"

namespace fwis_hybrid_joint::search_detail {
Phase fit_mtcg_sections(const Request&,const std::vector<mtcg::Station>&,const Run&);
}
#include <algorithm>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>

namespace fwis_hybrid_joint::mtcg {
namespace {
using search_detail::pi;
using fwis_planning_core::CollisionReason;
using Point = fwis_planning_core::Point2d;
double angle(double x) { return std::remainder(x, 2*pi); }
double elapsed(Clock::time_point since) {
  return std::chrono::duration<double>(Clock::now()-since).count();
}
Point offset(const Station& station, int lane) {
  return {station.x-lane*station.shift*std::sin(station.tangent),
          station.y+lane*station.shift*std::cos(station.tangent)};
}
// Quintic Hermite curve with specified unit tangents and zero endpoint
// acceleration. The reference yaw has an independent Bernstein polynomial.
Quintic axis(double a, double b, double da, double db) {
  return {a, a+da/5, a+2*da/5, b-2*db/5, b-db/5, b};
}
Headings headings(const Request& r, const Sample& sample) {
  Headings h{};
  for (std::size_t i=0; i<r.vehicles.size(); ++i) h[i]=sample.bodies[i].pose.yaw;
  return h;
}
bool equivalent(const Headings& a, const Headings& b, std::size_t n) {
  for (std::size_t i=0; i<n; ++i) if (std::abs(angle(a[i]-b[i]))>1e-9) return false;
  return true;
}
struct Portal {
  Pose2d pose;
  std::vector<Headings> incoming, outgoing;
};
using Portals = std::vector<std::vector<Portal>>;
Portal& portal(std::vector<Portal>& list, Pose2d pose) {
  for (auto& p:list)
    if (std::hypot(p.pose.x-pose.x,p.pose.y-pose.y)<1e-8 && std::abs(angle(p.pose.yaw-pose.yaw))<1e-9)
      return p;
  list.push_back({pose,{},{}});
  return list.back();
}
void insert(std::vector<Headings>& list, Headings h, std::size_t n) {
  if (std::none_of(list.begin(),list.end(),[&](const auto& a){return equivalent(a,h,n);}))
    list.push_back(h);
}
void drive_trials(const Request& r, const std::vector<Station>& stations, std::size_t k,
                  std::vector<Relation>& out, bool refine=false) {
  const auto& a=stations[k];
  const auto& b=stations[k+1];
  const auto count=r.vehicles.size();
  const auto add=[&](Phase ph) {
    out.push_back({k,k+1,std::move(ph)});
  };
  for (int l:{0,-1,1}) for (int m:{0,-1,1}) {
    if ((l && !a.shift) || (m && !b.shift) || l*m<0) continue;
    const Point p=offset(a,l), q=offset(b,m);
    const double length=std::hypot(q.x-p.x,q.y-p.y);
    if (length<1e-5) continue;
    Piece shape;
    shape.x=axis(p.x,q.x,length*std::cos(a.tangent),length*std::cos(b.tangent));
    shape.y=axis(p.y,q.y,length*std::sin(a.tangent),length*std::sin(b.tangent));
    // Include a tangent-following and fixed payload charts. The latter also
    // allow A with chassis tangent different from payload yaw.
    const double turn=angle(b.tangent-a.tangent);
    std::vector<Quintic> charts;
    const auto chart=[&](double yaw, double change, double slope_in, double slope_out) {
      const auto curve=axis(yaw,yaw+change,slope_in,slope_out);
      const auto same=[&](const Quintic& other){
        for (std::size_t j=0;j<curve.size();++j)
          if (std::abs(angle(curve[j]-other[j]))>1e-9) return false;
        return true;
      };
      if (std::none_of(charts.begin(),charts.end(),same)) charts.push_back(curve);
    };
    // A transverse displacement of one portal sample at the furthest tip
    // sets the yaw resolution. Neighbouring portals can change yaw bins;
    // a fixed angular offset over the whole corridor would miss transitions.
    const auto& cargo=*r.cargo;
    const double reach=std::hypot(cargo[0],cargo[1])+.5*std::hypot(cargo[2],cargo[3]);
    const double lean_a=std::atan2(a.shift,reach), lean_b=std::atan2(b.shift,reach);
    if (refine) {
      for (int i:{0,-1,1}) for (int j:{0,-1,1}) {
        if ((!i && !j) || (i && !a.shift) || (j && !b.shift) || i*j<0) continue;
        const double yaw=a.cargo_yaw+i*lean_a;
        chart(yaw,angle(b.cargo_yaw+j*lean_b-yaw),a.yaw_per_metre*length,b.yaw_per_metre*length);
      }
    } else {
      chart(a.cargo_yaw,angle(b.cargo_yaw-a.cargo_yaw),a.yaw_per_metre*length,b.yaw_per_metre*length);
      chart(a.tangent,turn,turn,turn);
      for (double yaw:{a.cargo_yaw,a.tangent,r.start.reference.yaw,r.goal.reference.yaw})
        chart(yaw,0.,0.,0.);
    }
    for (const auto& yaw:charts) {
      shape.yaw=yaw;
      Phase ph;
      ph.pieces={shape};
      add(ph);
      if (r.allow_reverse) {
        std::fill_n(ph.gear.begin(),count,-1);
        add(ph);
      }
      if (!std::all_of(yaw.begin(),yaw.end(),[&](double v){return v==yaw.front();})) continue;
      ph.mode=Mode::O;
      Headings tangent{};
      tangent.fill(a.tangent);
      std::vector<Headings> fixed;
      for (const auto& h:{tangent,r.start.heading,r.goal.heading}) insert(fixed,h,count);
      for (const auto& h:fixed) {
        ph.heading0=ph.heading1=h;
        ph.gear.fill(1);
        for (std::size_t i=0;i<count;++i)
          if (r.allow_reverse && std::cos(angle(a.tangent-h[i]))<0.) ph.gear[i]=-1;
        add(ph);
      }
    }
  }
}

// The cargo may turn about the reference when all mounts can roll around it.
// This is an A relation with non-zero mount radii, independently of S.
void turn_in_place(const Request& r, std::size_t k, const std::vector<Portal>& list,
                   std::vector<Relation>& out) {
  for (const auto& f:r.vehicles)
    if (std::hypot(f[0],f[1])+1e-10<r.limits.radius) return;
  for (auto& p:list) for (auto& q:list) {
    if (&p==&q || p.pose.x!=q.pose.x || p.pose.y!=q.pose.y) continue;
    const double turn=angle(q.pose.yaw-p.pose.yaw);
    if (std::abs(turn)<1e-8) continue;
    Phase ph;
    auto piece=search_detail::stationary_piece(p.pose);
    for (int j=0;j<6;++j) piece.yaw[j]=p.pose.yaw+turn*(j/5.);
    ph.pieces.push_back(piece);
    for (int gear:{1,-1}) {
      if (gear<0 && !r.allow_reverse) continue;
      std::fill_n(ph.gear.begin(),r.vehicles.size(),gear);
      out.push_back({k,k,ph});
    }
  }
}

// Reject only a collision witnessed on this exact curve. Sharing a cargo
// hit is sound across modes/gears at exactly the same cargo pose. An entire
// surviving curve must still pass the continuous native sweep.
class PlacementScreen {
public:
  PlacementScreen(const Request& r, const SeedGeometry& geometry): r_(r), geometry_(geometry) {}
  bool rejects(const Phase& ph) {
    for (double u:{0.,1.,.5}) {
      Sample s;
      try { s=evaluate_geometry(r_,ph,u); }
      catch (const std::domain_error&) { return true; }
      for (std::size_t i=0;i<r_.vehicles.size();++i) {
        const auto& body=s.bodies[i];
        if (ph.mode==Mode::A && std::abs(body.curvature)>1./r_.limits.radius+1e-8) return true;
        if (ph.mode==Mode::O && std::abs(body.oblique_angle)>r_.limits.steer_angle+1e-8) return true;
      }
      const std::array<double,3> pose{s.reference.x,s.reference.y,s.reference.yaw};
      if (cargo_hits_.count(pose)) return true;
      const auto h=headings(r_,s);
      const auto key=std::make_pair(pose,h);
      const auto found=placements_.find(key);
      if (found!=placements_.end()) {
        if (!found->second) return true;
        continue;
      }
      const auto hit=geometry_.placement(s.reference,h);
      if (hit==CollisionReason::cargo_map) cargo_hits_.insert(pose);
      placements_.emplace(key,hit==CollisionReason::clear);
      if (hit!=CollisionReason::clear) return true;
    }
    return false;
  }
private:
  const Request& r_;
  const SeedGeometry& geometry_;
  std::set<std::array<double,3>> cargo_hits_;
  std::map<std::pair<std::array<double,3>,Headings>,bool> placements_;
};
void validate_stations(const Request& r,const std::vector<Station>& stations) {
  if (!r.grid || !r.cargo || r.vehicles.size()<2 || r.vehicles.size()>max_vehicle_count ||
      stations.size()<2 || stations.size()>2048 || !(r.limits.radius>0))
    throw std::invalid_argument("MTCG requires a supported rigid fleet and 2 to 2048 stations");
  for (const auto& s:stations)
    if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.tangent) ||
        !std::isfinite(s.shift) || s.shift<0 || !std::isfinite(s.cargo_yaw) ||
        !std::isfinite(s.yaw_per_metre)) throw std::invalid_argument("invalid MTCG station");
}
}

Assessment analyze(const Request& r, const std::vector<Station>& stations, bool prefilter,
                   Clock::time_point deadline, const Cancel& cancel) {
  validate_stations(r,stations);
  const auto stopped=[&] {return Clock::now()>=deadline || (cancel && cancel());};
  Assessment result;
  auto stage=Clock::now();
  SeedGeometry geometry(r);
  PlacementScreen screen(r,geometry);
  result.assessment_s=elapsed(stage);
  Portals portals(stations.size());
  portal(portals.front(),r.start.reference).incoming.push_back(r.start.heading);
  portal(portals.back(),r.goal.reference).outgoing.push_back(r.goal.heading);
  if (r.align_terminal_chassis) {
    Headings aligned{};
    aligned.fill(r.goal.reference.yaw);
    insert(portal(portals.back(),r.goal.reference).outgoing,aligned,r.vehicles.size());
  }
  // A rotation is useful only between actual entry/exit states. Construct
  // these relations after the translating curves have supplied witnesses.
  std::size_t cursor=0;
  const auto assess=[&](bool register_boundaries) {
    const auto start=Clock::now();
    for (;cursor<result.trials.size() && !stopped();++cursor) {
      const auto& edge=result.trials[cursor];
      const auto& ph=edge.motion;
      if (prefilter && screen.rejects(ph)) { ++result.screened_out; continue; }
      ++result.swept;
      const auto proof=geometry.sweep(ph,deadline,cancel);
      if (proof.executable) {
        result.spatially_certified.push_back(cursor);
        if (register_boundaries) {
          const auto first=evaluate_geometry(r,ph,0), last=evaluate_geometry(r,ph,1);
          insert(portal(portals[edge.from],first.reference).outgoing,headings(r,first),r.vehicles.size());
          insert(portal(portals[edge.to],last.reference).incoming,headings(r,last),r.vehicles.size());
        }
      } else if (proof.reason=="CERTIFICATION_BUDGET" || proof.reason=="SWEPT_CLEARANCE_INCONCLUSIVE")
        ++result.inconclusive;
    }
    result.assessment_s+=elapsed(start);
  };
  stage=Clock::now();
  for (std::size_t k=0;k+1<stations.size();++k) {
    if (stopped()) return result;
    drive_trials(r,stations,k,result.trials);
  }
  result.construction_s+=elapsed(stage);
  assess(true);
  std::vector<bool> through(stations.size()-1), refine(through.size());
  for (auto i:result.spatially_certified) {
    const auto& edge=result.trials[i];
    if (edge.motion.mode==Mode::A) through[edge.from]=true;
  }
  // Refine a failed A section and its neighbours so the displaced yaw at
  // either end has an actual way into and out of the adjoining section.
  for (std::size_t k=0;k<through.size();++k) {
    const bool shared=std::any_of(portals[k].begin(),portals[k].end(),
      [](const auto& p){return !p.incoming.empty() && !p.outgoing.empty();});
    if (!through[k] || !shared) {
      if (k) refine[k-1]=true;
      refine[k]=true;
      if (k+1<refine.size()) refine[k+1]=true;
    }
  }
  stage=Clock::now();
  for (std::size_t k=0;k<refine.size();++k) {
    if (stopped()) return result;
    if (refine[k]) drive_trials(r,stations,k,result.trials,true);
  }
  result.construction_s+=elapsed(stage);
  assess(true);
  stage=Clock::now();
  for (std::size_t k=0;k<portals.size();++k) {
    if (stopped()) return result;
    turn_in_place(r,k,portals[k],result.trials);
  }
  result.construction_s+=elapsed(stage);
  assess(true);
  stage=Clock::now();
  for (std::size_t k=0;k<portals.size();++k) {
    if (stopped()) return result;
    for (const auto& p:portals[k]) for (const auto& from:p.incoming) for (const auto& to:p.outgoing) {
      if (equivalent(from,to,r.vehicles.size())) continue;
      Sample rest;
      rest.reference=p.pose;
      for (std::size_t i=0;i<r.vehicles.size();++i) rest.bodies[i].pose.yaw=from[i];
      result.trials.push_back({k,k,search_detail::stationary_spin(r,rest,to)});
    }
  }
  result.construction_s+=elapsed(stage);
  assess(false);
  result.complete=!stopped() && result.swept+result.screened_out==result.trials.size();
  return result;
}

Assessment analyze_joint(const Request& r,const std::vector<Station>& stations,bool prefilter,
                         Clock::time_point deadline,SeedGeometry& geometry) {
  Assessment graph;
  validate_stations(r,stations);
  const auto begin=Clock::now();
  const auto shape=search_detail::fit_mtcg_sections(r,stations,{deadline,{},&geometry});
  if(shape.pieces.empty())return graph;
  const auto count=shape.pieces.size();
  graph.station_count=count+1;
  Portals bounds(count+1);
  portal(bounds.front(),r.start.reference).incoming.push_back(r.start.heading);
  portal(bounds.back(),r.goal.reference).outgoing.push_back(r.goal.heading);
  PlacementScreen screen(r,geometry);
  graph.construction_s=elapsed(begin);
  const auto assess=[&](std::size_t a,std::size_t b,Phase motion,bool spin=false){
    const auto id=graph.trials.size();
    graph.trials.push_back({a,b,std::move(motion)});
    const auto& ph=graph.trials.back().motion;
    if(prefilter && screen.rejects(ph)){++graph.screened_out;return;}
    ++graph.swept;
    const auto proof=geometry.sweep(ph,deadline,{});
    if(!proof.executable){
      if(proof.reason=="SWEPT_CLEARANCE_INCONCLUSIVE" || proof.reason=="CERTIFICATION_BUDGET")
        ++graph.inconclusive;
      graph.rejections[proof.reason]++;
      return;
    }
    graph.spatially_certified.push_back(id);
    if(!spin){
      const auto first=evaluate_geometry(r,ph,0.), last=evaluate_geometry(r,ph,1.);
      insert(portal(bounds[a],first.reference).outgoing,headings(r,first),r.vehicles.size());
      insert(portal(bounds[b],last.reference).incoming,headings(r,last),r.vehicles.size());
    }
  };
  for(std::size_t k=0;k<count && Clock::now()<deadline;++k){
    Phase ph;
    ph.pieces.push_back(shape.pieces[k]);
    assess(k,k+1,ph);
    if(r.allow_reverse){
      std::fill_n(ph.gear.begin(),r.vehicles.size(),-1);
      assess(k,k+1,ph);
    }
    const auto& yaw=ph.pieces[0].yaw;
    if(std::all_of(yaw.begin(),yaw.end(),[&](double h){return std::abs(h-yaw.front())<1e-12;})){
      ph.mode=Mode::O;
      for(const auto& h:{r.start.heading,r.goal.heading}){
        ph.heading0=ph.heading1=h;
        const auto& p=ph.pieces.front();
        for(std::size_t i=0;i<r.vehicles.size();++i)
          ph.gear[i]=r.allow_reverse && (p.x[1]-p.x[0])*std::cos(h[i])+(p.y[1]-p.y[0])*std::sin(h[i])<0.?-1:1;
        assess(k,k+1,ph);
      }
    }
  }
  for(std::size_t k=0;k<=count && Clock::now()<deadline;++k){
    for(const auto& p:bounds[k])for(const auto& from:p.incoming)for(const auto& to:p.outgoing){
      if(equivalent(from,to,r.vehicles.size()))continue;
      Sample rest;rest.reference=p.pose;
      for(std::size_t i=0;i<r.vehicles.size();++i)rest.bodies[i].pose.yaw=from[i];
      assess(k,k,search_detail::stationary_spin(r,rest,to),true);
    }
  }
  graph.assessment_s=elapsed(begin)-graph.construction_s;
  graph.complete=Clock::now()<deadline;
  return graph;
}

Result time_joint(const Request& r,const Plan& motions,Clock::time_point deadline,SeedGeometry& geometry) {
  Plan joined;
  const auto count=r.vehicles.size();
  for(const auto& ph:motions.phases){
    if(ph.mode!=Mode::S && !joined.phases.empty() && joined.phases.back().mode==ph.mode &&
       same_vehicle_values(joined.phases.back().gear,ph.gear,count) &&
       (ph.mode!=Mode::O || same_vehicle_values(ph.heading0,joined.phases.back().heading0,count))){
      auto& drive=joined.phases.back();
      drive.pieces.insert(drive.pieces.end(),ph.pieces.begin(),ph.pieces.end());
      drive.duration+=ph.duration;
    }else joined.phases.push_back(ph);
  }
  const Cancel cancel;
  const search_detail::Run run{deadline,cancel,&geometry};
  std::size_t next_gate=0;
  for(auto& ph:joined.phases){
    const auto reached=advance_route(r.ordered_reference_gates,next_gate,ph,deadline,cancel);
    const auto first_gate=next_gate;
    next_gate=reached;
    if(ph.mode==Mode::S)continue;
    if(search_detail::fit_action_clock(r,ph,run)){
      adjust_cruise_timing(r,ph,run,first_gate,reached);
    }
  }
  auto solved=search_detail::retime_selected(r,joined,run);
  search_detail::align_terminal(r,run,solved);
  if(solved.plan && !route_satisfied(r.ordered_reference_gates,*solved.plan,deadline)){
    solved.plan.reset();
    solved.status="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
    solved.reason="ORDERED_REFERENCE_GATES";
  }
  return solved;
}

Connection connect(const Request& r, const Assessment& graph, std::size_t stations,
                   Clock::time_point deadline) {
  struct Edge { std::size_t to, index; Mode mode; double seconds, reverse_seconds; };
  struct Vertex { std::size_t station; Pose2d pose; Headings heading; std::array<std::vector<Edge>,2> edges; };
  std::vector<Vertex> states;
  std::vector<std::vector<std::size_t>> groups(stations);
  const auto near_xy=[](Pose2d p,Pose2d q){return std::hypot(p.x-q.x,p.y-q.y)<1e-8;};
  const auto intern=[&](std::size_t k, const Sample& s) {
    const auto h=headings(r,s);
    for (auto idx:groups[k]) {
      const auto& v=states[idx];
      if (near_xy(v.pose,s.reference) && std::abs(angle(v.pose.yaw-s.reference.yaw))<1e-9 &&
          equivalent(v.heading,h,r.vehicles.size())) return idx;
    }
    const auto idx=states.size();
    groups[k].push_back(idx); states.push_back({k,s.reference,h,{}});
    return idx;
  };
  Connection result;
  result.earliest=stations?stations-1:0;
  for (auto i:graph.spatially_certified) {
    if (Clock::now()>=deadline) return result;
    const auto& e=graph.trials[i];
    const auto a=evaluate_geometry(r,e.motion,0.), b=evaluate_geometry(r,e.motion,1.);
    const auto left=intern(e.from,a), right=intern(e.to,b);
    double seconds=0., reverse_seconds=0.;
    for(std::size_t j=0;j<r.vehicles.size();++j){
      const auto& p=a.bodies[j].pose;const auto& q=b.bodies[j].pose;
      const auto estimate=e.motion.mode==Mode::S?std::abs(angle(p.yaw-q.yaw))/r.limits.spin_speed:
        std::hypot(p.x-q.x,p.y-q.y)/r.limits.speed;
      seconds=std::max(seconds,estimate);
      if(e.motion.mode==Mode::A && e.motion.gear[j]<0) reverse_seconds=std::max(reverse_seconds,estimate);
    }
    states[left].edges[0].push_back({right,i,e.motion.mode,seconds,reverse_seconds});
    states[right].edges[1].push_back({left,i,e.motion.mode,seconds,reverse_seconds});
  }
  const auto matches=[&](const Vertex& v,const Boundary& task) {
    if (!near_xy(v.pose,task.reference) ||
        (task.constrain_reference_yaw && std::abs(angle(v.pose.yaw-task.reference.yaw))>=1e-8)) return false;
    for (std::size_t i=0;i<r.vehicles.size();++i)
      if (task.constrain_heading[i] && std::abs(angle(v.heading[i]-task.heading[i]))>=1e-8) return false;
    return true;
  };
  // The reverse frontier traverses the transpose of the certified directed
  // graph. A meeting requires the same cargo pose and every chassis heading.
  // Keep the incoming/outgoing modes to charge the switch at the meeting once.
  // A sustained reverse cruise should not win merely by saving one stationary
  // switch. Charge its duration in units of a half-turn and two preparations.
  const double reversal_time=pi/r.limits.spin_speed+2.*r.limits.prepare_time;
  using Cost=std::tuple<int,double,double,double,std::size_t>;
  using Label=std::pair<Cost,std::size_t>;
  const auto absent=std::numeric_limits<std::size_t>::max();
  const auto add=[](Cost a,Cost b,int change){
    return Cost{std::get<0>(a)+std::get<0>(b),std::get<1>(a)+std::get<1>(b)+change,
                std::get<2>(a)+std::get<2>(b),std::get<3>(a)+std::get<3>(b),
                std::get<4>(a)+std::get<4>(b)};
  };
  const auto switch_at=[](std::size_t a,std::size_t b){return a!=3 && b!=3 && a!=b;};
  struct Frontier {
    std::vector<std::optional<Cost>> dist;
    std::vector<std::pair<std::size_t,std::size_t>> trace;
    std::priority_queue<Label,std::vector<Label>,std::greater<Label>> open;
  };
  std::array<Frontier,2> search;
  for(int side=0;side<2;++side){
    auto& f=search[side];
    f.dist.resize(4*states.size());
    f.trace.resize(f.dist.size(),{absent,absent});
    const auto& task=side?r.goal:r.start;
    for(auto i:groups[side?stations-1:0])if(matches(states[i],task)){
      const bool unaligned=side && r.align_terminal_chassis &&
        std::any_of(states[i].heading.begin(),states[i].heading.begin()+r.vehicles.size(),
          [&](double h){return std::abs(angle(h-states[i].pose.yaw))>pi/180.;});
      const Cost cost{unaligned?1:0,0,0.,0.,0};
      f.dist[4*i+3]=cost;f.open.push({cost,4*i+3});
    }
  }
  std::optional<Cost> best;
  std::array<std::size_t,2> meeting{absent,absent};
  int next_side=0;
  while(!search[0].open.empty() || !search[1].open.empty()){
    if(Clock::now()>=deadline)return result;
    auto& left=search[0].open;auto& right=search[1].open;
    if(best && (left.empty() || right.empty() ||
                add(left.top().first,right.top().first,0)>=*best))break;
    const int side=left.empty()?1:(right.empty()?0:next_side);
    next_side=1-side;
    auto& f=search[side];
    const auto [cost,key]=f.open.top();f.open.pop();
    if(f.dist[key]!=cost)continue;
    const auto idx=key/4;
    if(side)result.earliest=std::min(result.earliest,states[idx].station);
    else result.furthest=std::max(result.furthest,states[idx].station);
    const auto join=[&](std::size_t k,Cost value){
      for(std::size_t m=0;m<4;++m){
        const auto other=(k/4)*4+m;
        const auto& tail=search[1-side].dist[other];
        if(!tail)continue;
        const auto sum=add(value,*tail,switch_at(k%4,m));
        if(best && *best<=sum)continue;
        best=sum;meeting[side]=k;meeting[1-side]=other;
      }
    };
    join(key,cost);
    for(const auto& e:states[idx].edges[side]){
      const auto m=static_cast<std::size_t>(e.mode),next=4*e.to+m;
      const auto proposed=add(cost,Cost{0,e.reverse_seconds/reversal_time,
                              e.mode==Mode::O?e.seconds:0.,e.seconds,1},switch_at(key%4,m));
      if(f.dist[next] && *f.dist[next]<=proposed)continue;
      f.dist[next]=proposed;f.trace[next]={key,e.index};
      f.open.push({proposed,next});join(next,proposed);
    }
  }
  if(best){
    result.meeting=states[meeting[0]/4].station;
    for(auto k=meeting[0];search[0].trace[k].first!=absent;k=search[0].trace[k].first)
      result.edges.push_back(search[0].trace[k].second);
    std::reverse(result.edges.begin(),result.edges.end());
    for(auto k=meeting[1];search[1].trace[k].first!=absent;k=search[1].trace[k].first)
      result.edges.push_back(search[1].trace[k].second);
  }
  result.complete=true;
  return result;
}

Plan join_cruises(const Request& r, const Plan& raw, Clock::time_point deadline) {
  const auto translating=[](const Phase& ph) {
    if (ph.mode!=Mode::A || ph.pieces.size()!=1) return false;
    const auto& p=ph.pieces.front();
    return std::hypot(p.x.back()-p.x.front(),p.y.back()-p.y.front())>1e-6;
  };
  Plan joined;
  for (std::size_t i=0;i<raw.phases.size();) {
    if (Clock::now()>=deadline) return raw;
    std::size_t end=i+1;
    if (translating(raw.phases[i]))
      while (end<raw.phases.size() && translating(raw.phases[end]) &&
             same_vehicle_values(raw.phases[end].gear,raw.phases[i].gear,r.vehicles.size())) ++end;
    if (end==i+1) { joined.phases.push_back(raw.phases[i++]); continue; }
    std::vector<double> arc{0.};
    std::vector<Pose2d> poses{evaluate_geometry(r,raw.phases[i],0).reference};
    for (auto j=i;j<end;++j) for (int k=1;k<=12;++k) {
      auto q=evaluate_geometry(r,raw.phases[j],k/12.).reference;
      const auto& p=poses.back();
      const auto distance=std::hypot(q.x-p.x,q.y-p.y);
      if (distance<1e-10) continue;
      q.yaw=p.yaw+angle(q.yaw-p.yaw);
      arc.push_back(arc.back()+distance); poses.push_back(q);
    }
    const int spans=std::clamp(int(std::ceil(arc.back()/1.5)),2,64);
    const double step=arc.back()/spans;
    std::vector<Point> xy, orientation;
    for (int j=0;j<=spans;++j) {
      const double s=std::min(arc.back(),j*step);
      const auto hi=std::clamp<std::size_t>(std::lower_bound(arc.begin(),arc.end(),s)-arc.begin(),1,arc.size()-1);
      const auto& p=poses[hi-1]; const auto& q=poses[hi];
      const double f=(s-arc[hi-1])/(arc[hi]-arc[hi-1]);
      xy.push_back({p.x+f*(q.x-p.x),p.y+f*(q.y-p.y)});
      orientation.push_back({p.yaw+f*(q.yaw-p.yaw),0.});
    }
    const auto derivative=[&](const Piece& p,int a,int b) {
      const double dx=p.x[b]-p.x[a],dy=p.y[b]-p.y[a];
      const double scale=step/std::hypot(dx,dy);
      return Pose2d{scale*dx,scale*dy,scale*(p.yaw[b]-p.yaw[a])};
    };
    const auto first=derivative(raw.phases[i].pieces.front(),0,1);
    const auto last=derivative(raw.phases[end-1].pieces.back(),4,5);
    const auto pos=hybrid_channel::fit_derivatives(xy,{first.x,first.y},{last.x,last.y});
    const auto yaw=hybrid_channel::fit_derivatives(orientation,{first.yaw,0.},{last.yaw,0.});
    if (pos[0].empty() || yaw[0].empty()) return raw;
    Phase drive;
    drive.gear=raw.phases[i].gear;
    for (int j=0;j<spans;++j) drive.pieces.push_back({pos[0][j],pos[1][j],yaw[0][j]});
    const auto& l=r.limits;
    const double speed=l.cargo_center_speed>0.?std::min(l.speed,l.cargo_center_speed):l.speed;
    search_detail::time_linear_phase(drive,arc.back(),speed,l.acceleration,l.jerk,l.min_motion_duration);
    joined.phases.push_back(std::move(drive));
    i=end;
  }
  return joined;
}
}
