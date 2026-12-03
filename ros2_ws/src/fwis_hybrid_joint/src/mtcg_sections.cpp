#include "mtcg_sections.hpp"
#include "search_internal.hpp"
#include "channel_spline.hpp"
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
    if (p.pose.x==pose.x && p.pose.y==pose.y && std::abs(angle(p.pose.yaw-pose.yaw))<1e-9)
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
}

Assessment analyze(const Request& r, const std::vector<Station>& stations, bool prefilter,
                   Clock::time_point deadline, const Cancel& cancel) {
  if (!r.grid || !r.cargo || r.vehicles.size()<2 || r.vehicles.size()>3 ||
      stations.size()<2 || stations.size()>2048 || !(r.limits.radius>0))
    throw std::invalid_argument("MTCG requires a rigid pair or triple and 2 to 2048 stations");
  for (const auto& s:stations)
    if (!std::isfinite(s.x) || !std::isfinite(s.y) || !std::isfinite(s.tangent) ||
        !std::isfinite(s.shift) || s.shift<0 || !std::isfinite(s.cargo_yaw) ||
        !std::isfinite(s.yaw_per_metre)) throw std::invalid_argument("invalid MTCG station");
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

Connection connect(const Request& r, const Assessment& graph, std::size_t stations,
                   Clock::time_point deadline) {
  struct Edge { std::size_t to, index; Mode mode; double oblique; };
  struct Vertex { std::size_t station; Pose2d pose; Headings heading; std::vector<Edge> edges; };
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
  for (auto i:graph.spatially_certified) {
    if (Clock::now()>=deadline) return result;
    const auto& e=graph.trials[i];
    const auto a=evaluate_geometry(r,e.motion,0.), b=evaluate_geometry(r,e.motion,1.);
    const auto left=intern(e.from,a), right=intern(e.to,b);
    const double o=e.motion.mode==Mode::O?std::hypot(b.reference.x-a.reference.x,b.reference.y-a.reference.y):0.;
    states[left].edges.push_back({right,i,e.motion.mode,o});
  }
  const auto matches=[&](const Vertex& v,const Boundary& task) {
    if (!near_xy(v.pose,task.reference) ||
        (task.constrain_reference_yaw && std::abs(angle(v.pose.yaw-task.reference.yaw))>=1e-8)) return false;
    for (std::size_t i=0;i<r.vehicles.size();++i)
      if (task.constrain_heading[i] && std::abs(angle(v.heading[i]-task.heading[i]))>=1e-8) return false;
    return true;
  };
  // Stationary wheel setup is permitted in this connectivity probe. Keep
  // the last mode for switch costs; true wheel travel is priced in retiming.
  using Cost=std::tuple<int,double,std::size_t>;
  using Label=std::pair<Cost,std::size_t>;
  const auto absent=std::numeric_limits<std::size_t>::max();
  std::vector<std::optional<Cost>> best(states.size()*4);
  std::vector<std::pair<std::size_t,std::size_t>> parent(best.size(),{absent,absent});
  std::priority_queue<Label,std::vector<Label>,std::greater<Label>> open;
  for (auto i:groups.front()) if (matches(states[i],r.start)) {
    best[4*i+3]=Cost{};
    open.push({Cost{},4*i+3});
  }
  auto terminal=absent;
  while (!open.empty()) {
    if (Clock::now()>=deadline) return result;
    const auto [cost,key]=open.top(); open.pop();
    if (best[key]!=cost) continue;
    const auto& v=states[key/4];
    result.furthest=std::max(result.furthest,v.station);
    if (v.station+1==stations && matches(v,r.goal)) {
      if (terminal==absent) terminal=key;
      const bool aligned=std::all_of(v.heading.begin(),v.heading.begin()+r.vehicles.size(),
        [&](double h){return std::abs(angle(h-v.pose.yaw))<=pi/180.;});
      if (!r.align_terminal_chassis || aligned) { terminal=key; break; }
    }
    const auto [changes,oblique,steps]=cost;
    for (const auto& e:v.edges) {
      const auto m=static_cast<std::size_t>(e.mode), next=e.to*4+m;
      const Cost proposed{changes+(key%4!=3 && key%4!=m),oblique+e.oblique,steps+1};
      if (best[next] && *best[next]<=proposed) continue;
      best[next]=proposed; parent[next]={key,e.index}; open.push({proposed,next});
    }
  }
  if (terminal!=absent) {
    for (auto p=terminal;parent[p].first!=absent;p=parent[p].first)
      result.edges.push_back(parent[p].second);
    std::reverse(result.edges.begin(),result.edges.end());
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
             raw.phases[end].gear==raw.phases[i].gear) ++end;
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
