#include "search_internal.hpp"
#include "action_search.hpp"

#include "channel_repair.hpp"

namespace fwis_hybrid_joint::search_detail {
namespace {
// Bound derivatives of each supported clock for a linear displacement and
// choose the quickest rest-to-rest motion within those bounds.
void match_headings(const Request& r,Plan& plan,Sample& rest,const Headings& target,
                    bool at_ackermann_start=false){
  // The first measured pose already has a certified one-degree heading window.
  // Internal joins always use the exact continuity threshold.
  const double tolerance=at_ackermann_start && plan.phases.empty()?pi/180.:1e-8;
  for(std::size_t v=0;v<r.vehicles.size();++v){
    if(std::abs(delta(rest.bodies[v].pose.yaw,target[v]))>tolerance){
      append_motion(r,plan,stationary_spin(r,rest,target));
      rest=evaluate_phase(r,plan.phases.back(),plan.phases.back().duration);
      return;
    }
  }
}

// A clamped approximating B-spline rounds a visibility polyline without
// interpolating past its corners. Greville stations reproduce a straight
// channel exactly. The resulting quintic spans share a single station clock.
Phase translation_spline(const Route& route,double yaw,int spans){
  std::vector<double> knots(6,0.);
  for(int j=1;j<spans;++j)knots.push_back(j);
  knots.insert(knots.end(),6,spans);
  std::vector<double> xs,ys;
  for(int i=0;i<spans+5;++i){
    double station=0.;
    for(int k=1;k<=5;++k)station+=knots[i+k];
    const auto q=interpolate(route,station/(5.*spans));
    xs.push_back(q.x);ys.push_back(q.y);
  }
  const auto x=hybrid_channel::bezier_spans(std::move(xs),spans);
  const auto y=hybrid_channel::bezier_spans(std::move(ys),spans);
  Phase motion;motion.duration=1.;
  for(int i=0;i<spans;++i){
    Piece piece;piece.x=x[i];piece.y=y[i];piece.yaw.fill(yaw);
    motion.pieces.push_back(piece);
  }
  return motion;
}

Audit timed_audit(const Request& r,const Plan& plan,const Run& run,double& seconds){
  const auto start=Clock::now();
  auto audit=run.check(r,plan);
  seconds+=std::chrono::duration<double>(Clock::now()-start).count();
  return audit;
}

Plan prepare_fitted_chain(const Request& r,const Plan& source,const Run& run){
  if(source.phases.empty())return source;
  struct Label {Phase motion;Sample end;int parent;double cost;};
  std::vector<std::vector<Label>> layers;
  Sample initial;initial.reference=r.start.reference;
  const auto count_bodies=r.vehicles.size();
  const int mask_all=(1<<count_bodies)-1;
  for(std::size_t v=0;v<count_bodies;++v)initial.bodies[v].pose.yaw=r.start.heading[v];
  auto turns_clear=[&](const Plan& link,std::size_t first){
    if(!run.geometry)return true;
    for(std::size_t k=first;k<link.phases.size();++k){
      const auto& ph=link.phases[k];
      if(ph.kind==Kind::Motion && ph.mode==Mode::S &&
         !run.geometry->sweep(ph,run.end,run.cancel).executable)return false;
    }
    return true;
  };
  for(const auto& original:source.phases){
    if(run.stop())return source;
    if(original.kind!=Kind::Motion || original.mode==Mode::S)continue;
    const auto& q=original.pieces.front();
    const bool pivot=original.mode==Mode::A && std::abs(q.yaw.front()-original.pieces.back().yaw.back())>1e-8;
    std::vector<Label> layer;
    for(int mask=0;mask<=(r.allow_reverse?mask_all:0);++mask){
      if(!pivot && mask!=0 && mask!=mask_all)continue;
      Phase motion=original;
      for(std::size_t v=0;v<count_bodies;++v)if(mask&(1<<v)){
        motion.gear[v]*=-1;
        if(motion.mode==Mode::O)motion.heading0[v]=motion.heading1[v]=original.heading0[v]+pi;
      }
      if(run.geometry && !run.geometry->sweep(motion,run.end,run.cancel).executable)continue;
      const auto first=evaluate_phase(r,motion,0.);
      Headings headings{};
      for(std::size_t v=0;v<count_bodies;++v)headings[v]=first.bodies[v].pose.yaw;
      Label label{motion,evaluate_phase(r,motion,motion.duration),-1,std::numeric_limits<double>::infinity()};
      const auto count=layers.empty()?1:static_cast<int>(layers.back().size());
      for(int j=0;j<count;++j){
        Plan link;
        auto rest=initial;
        double cost=0.;
        if(!layers.empty()){
          const auto& prev=layers.back()[j];link.phases.push_back(prev.motion);
          rest=prev.end;cost=prev.cost-prev.motion.duration;
        }
        const auto join_begin=link.phases.size();
        match_headings(r,link,rest,headings,motion.mode==Mode::A);
        append_motion(r,link,motion);
        cost+=duration(link);
        if(cost<label.cost && turns_clear(link,join_begin)){label.cost=cost;label.parent=j;}
      }
      if(std::isfinite(label.cost))layer.push_back(std::move(label));
    }
    if(layer.empty())return {};
    layers.push_back(std::move(layer));
  }
  if(layers.empty())return source;
  auto goal_headings=[&](const Sample& rest,bool align){
    Headings target{};
    for(std::size_t v=0;v<count_bodies;++v)target[v]=r.goal.constrain_heading[v]?r.goal.heading[v]:
      align?r.goal.reference.yaw:rest.bodies[v].pose.yaw;
    return target;
  };
  int best=-1;
  Headings best_target{};
  bool aligned_best=false;
  double lowest=std::numeric_limits<double>::infinity();
  for(std::size_t i=0;i<layers.back().size();++i){
    const auto& label=layers.back()[i];
    auto rest=label.end;Plan tail{{label.motion}};
    auto target=goal_headings(rest,r.align_terminal_chassis);
    match_headings(r,tail,rest,target);
    bool aligned=turns_clear(tail,1);
    if(!aligned){
      if(!r.align_terminal_chassis)continue;
      rest=label.end;tail.phases.resize(1);
      target=goal_headings(rest,false);
      match_headings(r,tail,rest,target);
      if(!turns_clear(tail,1))continue;
    }
    const double cost=label.cost+duration(tail)-label.motion.duration;
    if(best<0 || (aligned && !aligned_best) || (aligned==aligned_best && cost<lowest)){
      lowest=cost;best=int(i);best_target=target;aligned_best=aligned;
    }
  }
  if(best<0)return {};
  std::vector<int> motion_indices(layers.size());
  for(std::size_t i=layers.size();i-->0;){
    motion_indices[i]=best;best=layers[i][best].parent;
  }
  Plan plan;auto rest=initial;
  for(std::size_t i=0;i<layers.size();++i){
    const auto& label=layers[i][motion_indices[i]];
    const auto first=evaluate_phase(r,label.motion,0.);
    Headings headings{};
    for(std::size_t v=0;v<count_bodies;++v)headings[v]=first.bodies[v].pose.yaw;
    match_headings(r,plan,rest,headings,label.motion.mode==Mode::A);append_motion(r,plan,label.motion);
    rest=label.end;
  }
  match_headings(r,plan,rest,best_target);
  return plan;
}

// Replace a sequence of translations and fixed-reference yaw corrections with
// one Ackermann phase. Position and cargo yaw share the same station, while
// the tangent of each actual mount determines that vehicle's own body yaw.
struct CruiseGuide {
  Route xy;
  double length{}, initial_yaw{};
  struct Turn { double station, angle; };
  std::vector<Turn> turns;
  void append(Point next,double yaw_change){
    const double step=distance(xy.back(),next);
    if(std::abs(yaw_change)>1e-8)turns.push_back({length+.5*step,yaw_change});
    if(step>1e-7){xy.push_back(next);length+=step;}
  }

  CruiseGuide(const std::vector<Phase>& motions,std::size_t first,std::size_t end){
    const auto& start=motions[first].pieces.front();
    xy.push_back({start.x.front(),start.y.front()});initial_yaw=start.yaw.front();
    for(std::size_t j=first;j<end;++j)for(const auto& piece:motions[j].pieces)
      append({piece.x.back(),piece.y.back()},piece.yaw.back()-piece.yaw.front());
  }

  explicit CruiseGuide(const std::vector<Pose2d>& path){
    xy.push_back({path.front().x,path.front().y});initial_yaw=path.front().yaw;
    for(std::size_t i=1;i<path.size();++i)
      append({path[i].x,path[i].y},path[i].yaw-path[i-1].yaw);
  }

  Phase curve(double spacing,double turn_range,std::optional<double> entry,
              std::optional<double> exit=std::nullopt,double station_power=1.)const{
    const int spans=std::clamp(int(std::ceil(length/spacing)),1,24);
    std::vector<double> knots(6,0.);
    for(int i=1;i<spans;++i)knots.push_back(i);
    knots.insert(knots.end(),6,spans);
    std::vector<double> x,y,yaw;
    for(int i=0;i<spans+5;++i){
      double u=0.;
      for(int k=1;k<=5;++k)u+=knots[i+k];
      u/=5.*spans;
      if(station_power!=1.)u=std::pow(u,station_power);
      const auto p=interpolate(xy,u);
      x.push_back(p.x);y.push_back(p.y);
      double psi=initial_yaw;
      for(const auto& rotation:turns){
        // A broad turn window distributes cargo yaw over the neighboring
        // cruise legs. A narrow window preserves a constrained doorway.
        const auto lo=std::max(0.,rotation.station-turn_range);
        const auto hi=std::min(length,rotation.station+turn_range);
        psi+=rotation.angle*std::clamp((length*u-lo)/(hi-lo),0.,1.);
      }
      yaw.push_back(psi);
    }
    auto set_tangent=[&](int anchor,int step,double heading){
      const int next=anchor+step;
      const double dx=x[next]-x[anchor],dy=y[next]-y[anchor];
      if(dx*std::cos(heading)+dy*std::sin(heading)<0.)heading+=pi;
      // The tangent axis admits either gear. Two collinear control edges
      // start or finish with zero curvature at a stationary join.
      for(int j=1;j<=2;++j){
        const int k=anchor+j*step;
        const double d=std::hypot(x[k]-x[anchor],y[k]-y[anchor]);
        x[k]=x[anchor]+d*std::cos(heading);y[k]=y[anchor]+d*std::sin(heading);
      }
    };
    if(entry)set_tangent(0,1,*entry);
    if(exit)set_tangent(static_cast<int>(x.size())-1,-1,*exit);
    // A zero endpoint yaw derivative gives the three mounts parallel
    // tangents at a join to a translation with parallel chassis.
    yaw[1]=yaw.front();yaw[yaw.size()-2]=yaw.back();
    const auto xs=hybrid_channel::bezier_spans(std::move(x),spans);
    const auto ys=hybrid_channel::bezier_spans(std::move(y),spans);
    const auto ps=hybrid_channel::bezier_spans(std::move(yaw),spans);
    Phase phase;phase.duration=1.;
    for(int j=0;j<spans;++j)phase.pieces.push_back({xs[j],ys[j],ps[j]});
    return phase;
  }
};

// A sampled rejection / duration estimate only. The entire assembled plan
// must still pass the ordinary continuous certificate, including new joins.
bool cruise_timing(const Request& r,const FormationCollision& map,
    Phase& phase,double length){
  const auto& l=r.limits;
  double vmax=std::min(l.speed,l.wheel_speed);
  if(l.cargo_center_speed>0.)vmax=std::min(vmax,l.cargo_center_speed);
  time_linear_phase(phase,length,vmax,l.acceleration,l.jerk,l.min_motion_duration);
  double stretch=1.;
  const auto samples=std::max(20,int(phase.pieces.size())*10);
  try{
    for(int j=0;j<=samples;++j){
      auto s=evaluate_phase(r,phase,phase.duration*j/samples);
      Headings headings{};
      for(std::size_t i=0;i<r.vehicles.size();++i){
        const auto& b=s.bodies[i];
        if(std::abs(b.curvature)>1./l.radius)return false;
        stretch=std::max({stretch,std::abs(b.vx)/vmax,std::abs(b.wz)/l.yaw_rate});
        headings[i]=b.pose.yaw;
      }
      if(map.check(s.reference,headings.data(),r.vehicles.size()).reason!=fwis_planning_core::CollisionReason::clear)
        return false;
    }
  }catch(const std::domain_error&){return false;}
  phase.duration*=1.04*stretch;
  return true;
}

// Use the same joint footprint/curvature least-squares repair as the direct
// Ackermann solver, warm-started in the homotopy found by the posture lattice.
bool shape_cruise(const Request& r,const std::vector<channel_repair::Box>& boxes,
    Phase& curve,const Run& run){
  const int spans=curve.pieces.size();
  if(spans>HJ_MAX_SPANS || spans<2)return false;
  HJProblem problem{};
  auto& ph=problem.phase[0];ph.spans=spans;ph.gear[0]=1;
  auto local=r;
  const auto& start=curve.pieces.front();
  const auto& end=curve.pieces.back();
  ph.h0[0]=std::atan2(start.y[1]-start.y[0],start.x[1]-start.x[0]);
  local.start.reference={start.x.front(),start.y.front(),start.yaw.front()};
  local.goal.reference={end.x.back(),end.y.back(),end.yaw.back()};
  for(int j=0;j<spans;++j){
    const auto& q=curve.pieces[j];
    for(int k=0;k<6;++k){
      ph.coefficient[j][0][k]=q.x[k];ph.coefficient[j][1][k]=q.y[k];
      ph.coefficient[j][2][k]=q.yaw[k];
    }
  }
  if(!channel_repair::repair(local,problem,boxes,spans,0.,1.,[&](){return run.stop();},true))
    return false;
  for(int j=0;j<spans;++j){
    auto& q=curve.pieces[j];
    std::copy_n(ph.coefficient[j][0],6,q.x.begin());
    std::copy_n(ph.coefficient[j][1],6,q.y.begin());
    std::copy_n(ph.coefficient[j][2],6,q.yaw.begin());
  }
  return true;
}

// A shorter phase may carry a more costly final spin. Compare command runs
// and predicted duration all the way through the requested terminal alignment.
struct CruiseQuality {int switches{}, stops{};double seconds{};bool aligned{};};
CruiseQuality cruise_quality(const Plan& plan){
  std::optional<Mode> last;
  CruiseQuality quality;
  quality.seconds=duration(plan);
  for(const auto& phase:plan.phases){
    if(phase.kind!=Kind::Motion)continue;
    quality.switches+=last && *last!=phase.mode;
    quality.stops+=last.has_value();last=phase.mode;
  }
  return quality;
}

CruiseQuality terminal_quality(const Request& r,const Plan& plan,const Run& run,double& proof_s){
  if(!r.align_terminal_chassis)return cruise_quality(plan);
  const auto start=Clock::now();
  Result terminal;terminal.plan=plan;
  align_terminal(r,run,terminal);
  proof_s+=std::chrono::duration<double>(Clock::now()-start).count();
  auto quality=cruise_quality(*terminal.plan);
  quality.aligned=terminal.terminal_alignment=="aligned" || terminal.terminal_alignment=="already_aligned";
  return quality;
}

void refine_cruise(const Request& r,const std::vector<channel_repair::Box>& boxes,const Run& run,Plan& incumbent,double& proof_s){
  const FormationCollision map(r,r.cargo_polygon);
  auto motions_of=[](const Plan& plan){
    std::vector<Phase> motions;
    for(const auto& phase:plan.phases)
      if(phase.kind==Kind::Motion && phase.mode!=Mode::S)motions.push_back(phase);
    return motions;
  };
  auto motions=motions_of(incumbent);
  auto best=terminal_quality(r,incumbent,run,proof_s);
  for(std::size_t width=motions.size();width>=1 && !run.stop();--width){
    for(std::size_t first=0;first+width<=motions.size() && !run.stop();++first){
      const auto end=first+width;
      if(width==1 && motions[first].mode!=Mode::O)continue;
      CruiseGuide guide(motions,first,end);
      if(guide.length<r.limits.radius)continue;
      bool accepted=false;
      for(double spacing:{3.0,5.0,2.0,1.25}){
        if(accepted || run.stop())break;
        for(double radius:{6.0,3.0,1.5}){
          if(run.stop())break;
          std::optional<double> entry;
          const Point direction{guide.xy[1].x-guide.xy[0].x,guide.xy[1].y-guide.xy[0].y};
          const double tangent=std::atan2(direction.y,direction.x);
          if(!first || width==1){
            const double heading=first?motions[first].heading0[0]:r.start.heading[0];
            // Preserve the entry tangent when it is already close. Otherwise
            // a tangent forced onto the source O heading bends even a straight
            // cruise; evaluate the physical transition from the actual pose.
            if(std::abs(std::cos(tangent-heading))>=std::cos(pi/8.))entry=heading;
          }
          auto curve=guide.curve(spacing,radius,entry);
          if(!cruise_timing(r,map,curve,guide.length)){
            const Run repair_run{std::min(run.end,Clock::now()+std::chrono::milliseconds(180)),run.cancel};
            if(spacing!=3. || radius!=6. || !shape_cruise(r,boxes,curve,repair_run) ||
               !cruise_timing(r,map,curve,guide.length)){
              if(guide.turns.empty())break;
              continue;
            }
          }
          for(int k=0;k<4 && !run.stop();++k){
            Plan proposed;
            proposed.phases.assign(motions.begin(),motions.begin()+first);
            proposed.phases.push_back(curve);
            proposed.phases.insert(proposed.phases.end(),motions.begin()+end,motions.end());
            // Recompute all mode preparations and spin headings after the splice.
            proposed=prepare_fitted_chain(r,proposed,run);
            if(run.stop())break;
            const auto quality=cruise_quality(proposed);
            if(quality.seconds>=best.seconds || quality.switches>best.switches || quality.stops>best.stops)break;
            const auto proof=timed_audit(r,proposed,run,proof_s);
            if(proof.executable){
              const auto complete=terminal_quality(r,proposed,run,proof_s);
              if(run.stop() || (best.aligned && !complete.aligned) || complete.seconds>=best.seconds ||
                 complete.switches>best.switches || complete.stops>best.stops)break;
              incumbent=std::move(proposed);best=complete;
              motions=motions_of(incumbent);
              accepted=true;break;
            }
            const auto& why=proof.reason;
            if(why.find("SPEED")==std::string::npos && why.find("ACCELERATION")==std::string::npos &&
               why.find("JERK")==std::string::npos && why.find("RATE")==std::string::npos)break;
            curve.duration*=1.20;
          }
          if(accepted || guide.turns.empty())break;
        }
      }
      if(accepted){width=motions.size()+1;break;}
    }
  }
}

// Check the complete start, cruise and docking operation. The optional
// shape-fitting clearance is only a seed; certification always uses r.
bool certify_cruise(const Request& r,const Run& run,const CruiseQuality& previous,
                    Phase curve,Plan& incumbent,double& proof_s){
  for(int attempt=0;attempt<7 && !run.stop();++attempt){
    auto proposed=prepare_fitted_chain(r,Plan{{curve}},run);
    if(duration(proposed)>=previous.seconds)return false;
    const auto proof=timed_audit(r,proposed,run,proof_s);
    if(proof.executable){
      const auto next=terminal_quality(r,proposed,run,proof_s);
      if(run.stop() || (previous.aligned && !next.aligned) || next.seconds>=previous.seconds ||
         next.switches>previous.switches || next.stops>previous.stops)return false;
      incumbent=std::move(proposed);
      return true;
    }
    const auto& why=proof.reason;
    if(why.find("SPEED")==std::string::npos && why.find("ACCELERATION")==std::string::npos &&
       why.find("JERK")==std::string::npos && why.find("RATE")==std::string::npos)break;
    curve.duration*=1.14;
  }
  return false;
}

// A collocation fit can skim a doorpost between samples. Give its geometry
// a fraction of a cell of extra clearance, then certify on the original map.
auto fitting_obstacles(const std::vector<channel_repair::Box>& boxes,double resolution){
  auto padded=boxes;
  for(auto& box:padded){box[2]+=.30*resolution;box[3]+=.30*resolution;}
  return padded;
}

// The first certified action chain can include two spins around a fixed-F pivot.
// Fit the cargo turn while translating. Both the certified curve and the
// original action endpoints are useful seeds, since the first fit may already
// have rounded away a turn needed to negotiate a narrow passage.
bool moving_turn(const Request& r,const std::vector<channel_repair::Box>& boxes,
                 const std::vector<Pose2d>& path,const Run& run,Plan& incumbent,double& proof_s){
  std::vector<Phase> motions;
  for(const auto& phase:incumbent.phases)
    if(phase.kind==Kind::Motion && phase.mode!=Mode::S)motions.push_back(phase);
  if(motions.size()<2 || run.stop())return false;
  const CruiseGuide fitted(motions,0,motions.size()),lattice(path);
  if(lattice.turns.empty() || lattice.length<r.limits.radius || fitted.length<r.limits.radius)return false;
  const auto previous=terminal_quality(r,incumbent,run,proof_s);
  const FormationCollision map(r,r.cargo_polygon);
  const auto padded=fitting_obstacles(boxes,r.grid->resolution());
  struct Trial {
    const CruiseGuide& guide;
    int spans;
    double window;
    std::optional<double> entry,exit;
    const std::vector<channel_repair::Box>& obstacles;
  };
  std::vector<Trial> trials;
  const double heading=r.start.heading[0];
  const double departure=std::atan2(fitted.xy[1].y-fitted.xy[0].y,fitted.xy[1].x-fitted.xy[0].x);
  const double tangent=std::atan2(lattice.xy[1].y-lattice.xy[0].y,lattice.xy[1].x-lattice.xy[0].x);
  if(std::abs(std::cos(departure-heading))<.70)for(double window:{.30,.45,.525,.67})
    trials.push_back({fitted,HJ_MAX_SPANS,window,departure,r.goal.reference.yaw,boxes});
  for(double window:{.30,.67,.45})
    trials.push_back({fitted,HJ_MAX_SPANS,window,heading,std::nullopt,boxes});
  for(double window:{.30,.45,.67}){
    trials.push_back({lattice,HJ_MAX_SPANS,window,tangent,r.goal.reference.yaw,padded});
    trials.push_back({lattice,HJ_MAX_SPANS,window,std::nullopt,std::nullopt,padded});
    trials.push_back({lattice,HJ_MAX_SPANS,window,tangent,std::nullopt,padded});
  }
  for(double window:{.20,.85,1.})
    trials.push_back({fitted,HJ_MAX_SPANS,window,heading,std::nullopt,boxes});
  for(double window:{.30,.67,.45,.20,.85,1.})
    trials.push_back({fitted,HJ_MAX_SPANS-2,window,heading,std::nullopt,boxes});

  struct Proposal { Plan plan; double proof_s{}; };
  auto attempt=[&](const Trial& trial,const Run& slice){
    Proposal candidate;
    if(slice.stop())return candidate;
    auto curve=trial.guide.curve(trial.guide.length/(trial.spans-.25),trial.guide.length*trial.window,
                                 trial.entry,trial.exit);
    if(shape_cruise(r,trial.obstacles,curve,slice) && cruise_timing(r,map,curve,trial.guide.length))
      certify_cruise(r,slice,previous,std::move(curve),candidate.plan,candidate.proof_s);
    return candidate;
  };
  for(const auto& trial:trials){
    if(run.stop())break;
    auto candidate=attempt(trial,run);
    proof_s+=candidate.proof_s;
    if(candidate.plan.phases.empty())continue;
    incumbent=std::move(candidate.plan);
    return true;
  }
  return false;
}

} // namespace

namespace {
void merge_oblique_runs(const Request& r,const Run& run,Plan& plan) {
  std::vector<Phase> motion;
  for(const auto& phase:plan.phases)
    if(phase.kind==Kind::Motion)motion.push_back(phase);
  for(std::size_t first=0;first<motion.size()&&!run.stop();){
    const auto& entry=motion[first];
    if(entry.mode!=Mode::O){++first;continue;}
    std::size_t last=first+1;
    while(last<motion.size()&&motion[last].mode==Mode::O&&
          motion[last].gear==entry.gear&&motion[last].heading0==entry.heading0)++last;
    if(last-first<2){first=last;continue;}
    const auto& a=entry.pieces.front();
    Route path{{a.x.front(),a.y.front()}};
    double length=0.;
    for(std::size_t i=first;i<last;++i)for(const auto& piece:motion[i].pieces){
      const Point q{piece.x.back(),piece.y.back()};
      length+=distance(path.back(),q);
      path.push_back(q);
    }
    const auto& l=r.limits;
    const double speed=std::min({l.speed,l.wheel_speed,l.high_steer_speed>0.?l.high_steer_speed:l.speed,
                                l.cargo_center_speed>0.?l.cargo_center_speed:l.speed});
    bool accepted=false;
    for(double spacing:{.85,.55,.32}){
      auto phase=translation_spline(path,a.yaw.front(),std::clamp(int(std::ceil(length/spacing)),2,96));
      phase.mode=Mode::O;
      phase.gear=entry.gear;
      phase.heading0=phase.heading1=entry.heading0;
      time_linear_phase(phase,length,speed,l.acceleration,l.jerk,l.min_motion_duration);
      if(!run.geometry->sweep(phase,run.end,run.cancel).executable)continue;
      for(int trial=0;trial<5&&!run.stop();++trial){
        Plan replacement;
        std::size_t fitted=0;
        for(std::size_t i=0;i<motion.size();){
          if(i==first){
            append_motion(r,replacement,phase);
            fitted=replacement.phases.size()-1;
            i=last;
          }else append_motion(r,replacement,motion[i++]);
        }
        if(duration(replacement)>=duration(plan))break;
        const auto proof=run.check(r,replacement);
        if(proof.executable){
          plan=std::move(replacement);
          motion.erase(motion.begin()+first+1,motion.begin()+last);
          motion[first]=std::move(phase);
          last=first+1;
          accepted=true;
          break;
        }
        if(proof.phase!=fitted)break;
        const auto& reason=proof.reason;
        if(reason.find("SPEED")==std::string::npos&&reason.find("RATE")==std::string::npos&&
           reason.find("ACCELERATION")==std::string::npos&&reason.find("JERK")==std::string::npos)break;
        phase.duration*=1.18;
      }
      if(accepted||run.stop())break;
    }
    first=last;
  }
}
} // namespace

void refine_formation_actions(const Request& r,const std::vector<channel_repair::Box>& boxes,
                              const Run& run,const Plan& source,ActionCandidates& output) {
  Request fitting=r;
  // Intermediate fitted chunks may still have a large rest-to-rest estimate.
  // Only the selector below can accept a complete plan with the real task cap.
  fitting.task_duration_cap=std::max(r.task_duration_cap,duration(source));
  Plan blended=source;
  merge_oblique_runs(fitting,run,blended);
  output.submit(std::move(blended),run,"ACTION_LATTICE_REFINED",true);
  Plan refined=source;
  double proof=0.;
  const auto now=Clock::now();
  refine_cruise(fitting,boxes,run.until(now+(run.end-now)/2),refined,proof);
  output.submit(refined,run,"ACTION_LATTICE_REFINED",true);
  std::vector<Pose2d> geometry{r.start.reference};
  for(const auto& phase:source.phases){
    if(phase.kind!=Kind::Motion || phase.mode==Mode::S)continue;
    for(const auto& piece:phase.pieces)
      geometry.push_back({piece.x.back(),piece.y.back(),piece.yaw.back()});
  }
  if(geometry.size()>2 && !run.stop() && moving_turn(fitting,boxes,geometry,run,refined,proof))
    output.submit(std::move(refined),run,"ACTION_LATTICE_REFINED",true);
}

} // namespace fwis_hybrid_joint::search_detail
