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
Route translation_controls(const Route& route,int spans){
  std::vector<double> knots(6,0.);
  for(int j=1;j<spans;++j)knots.push_back(j);
  knots.insert(knots.end(),6,spans);
  Route control;
  for(int i=0;i<spans+5;++i){
    double station=0.;
    for(int k=1;k<=5;++k)station+=knots[i+k];
    control.push_back(interpolate(route,station/(5.*spans)));
  }
  return control;
}

Phase translation_spline(const Route& control,double yaw,int spans){
  std::vector<double> xs,ys;
  for(const auto& q:control){xs.push_back(q.x);ys.push_back(q.y);}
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

std::vector<Phase> transport_phases(const Plan& plan){
  std::vector<Phase> phases;
  for(const auto& phase:plan.phases)
    if(phase.kind==Kind::Motion && phase.mode!=Mode::S)phases.push_back(phase);
  return phases;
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
              std::optional<double> exit=std::nullopt)const{
    const int spans=std::clamp(int(std::ceil(length/spacing)),1,24);
    std::vector<double> knots(6,0.);
    for(int i=1;i<spans;++i)knots.push_back(i);
    knots.insert(knots.end(),6,spans);
    std::vector<double> x,y,yaw;
    for(int i=0;i<spans+5;++i){
      double u=0.;
      for(int k=1;k<=5;++k)u+=knots[i+k];
      u/=5.*spans;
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
    Phase& phase,double length,double* defect=nullptr){
  const auto& l=r.limits;
  double vmax=std::min(l.speed,l.wheel_speed);
  if(l.cargo_center_speed>0.)vmax=std::min(vmax,l.cargo_center_speed);
  time_linear_phase(phase,length,vmax,l.acceleration,l.jerk,l.min_motion_duration);
  double stretch=1.;
  double error=0.;
  const auto samples=std::max(20,int(phase.pieces.size())*10);
  try{
    for(int j=0;j<=samples;++j){
      auto s=evaluate_phase(r,phase,phase.duration*j/samples);
      Headings headings{};
      for(std::size_t i=0;i<r.vehicles.size();++i){
        const auto& b=s.bodies[i];
        const double excess=std::abs(b.curvature)*l.radius-1.;
        if(excess>0.){
          if(!defect)return false;
          error+=std::min(excess,2.);
        }
        stretch=std::max({stretch,std::abs(b.vx)/vmax,std::abs(b.wz)/l.yaw_rate});
        headings[i]=b.pose.yaw;
      }
      if(map.check(s.reference,headings.data(),r.vehicles.size()).reason!=fwis_planning_core::CollisionReason::clear){
        if(!defect)return false;
        error+=1.;
      }
    }
  }catch(const std::domain_error&){
    if(defect)*defect=std::numeric_limits<double>::infinity();
    return false;
  }
  if(defect)*defect=error/samples;
  if(error>0.)return false;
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
struct CruiseQuality {int switches{};double seconds{};bool aligned{};};
bool improves(const Request& r,const CruiseQuality& next,const CruiseQuality& previous){
  const double switch_time=r.limits.prepare_time;
  return next.seconds<previous.seconds &&
    next.seconds+switch_time*next.switches<previous.seconds+switch_time*previous.switches;
}
CruiseQuality cruise_quality(const Plan& plan){
  std::optional<Mode> last;
  CruiseQuality quality;
  quality.seconds=duration(plan);
  for(const auto& phase:plan.phases){
    if(phase.kind!=Kind::Motion)continue;
    quality.switches+=last && *last!=phase.mode;
    last=phase.mode;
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
  auto motions=transport_phases(incumbent);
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
          if(fit_action_clock(r,curve,run)){
            Plan proposed;
            proposed.phases.assign(motions.begin(),motions.begin()+first);
            proposed.phases.push_back(curve);
            proposed.phases.insert(proposed.phases.end(),motions.begin()+end,motions.end());
            // Recompute all mode preparations and spin headings after the splice.
            proposed=prepare_fitted_chain(r,proposed,run);
            const auto quality=cruise_quality(proposed);
            if(!proposed.phases.empty() && improves(r,quality,best) &&
               timed_audit(r,proposed,run,proof_s).executable){
              const auto complete=terminal_quality(r,proposed,run,proof_s);
              if(!run.stop() && (!best.aligned || complete.aligned) && improves(r,complete,best)){
                incumbent=std::move(proposed);best=complete;
                motions=transport_phases(incumbent);
                accepted=true;
              }
            }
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
  if(!fit_action_clock(r,curve,run))return false;
  auto proposed=prepare_fitted_chain(r,Plan{{std::move(curve)}},run);
  if(proposed.phases.empty() || duration(proposed)>=previous.seconds ||
     !timed_audit(r,proposed,run,proof_s).executable)return false;
  const auto next=terminal_quality(r,proposed,run,proof_s);
  if(run.stop() || (previous.aligned && !next.aligned) || !improves(r,next,previous))return false;
  incumbent=std::move(proposed);
  return true;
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
  const auto motions=transport_phases(incumbent);
  if(motions.size()<2 || run.stop())return false;
  const CruiseGuide fitted(motions,0,motions.size()),lattice(path);
  if(lattice.turns.empty() || lattice.length<r.limits.radius || fitted.length<r.limits.radius)return false;
  // Each global repair has at most HJ_MAX_SPANS. A long path with several
  // curves already has separate local fits with a much denser chart.
  if(lattice.length>HJ_MAX_SPANS*6.*r.limits.radius)return false;
  auto shortest=lattice;
  const double net=delta(r.start.reference.yaw,r.goal.reference.yaw);
  double rotation=0.;
  for(const auto& turn:lattice.turns)rotation+=std::abs(turn.angle);
  const bool counter_turns=rotation>std::abs(net)+.10;
  if(counter_turns){
    shortest.turns.clear();
    if(std::abs(net)>1.e-8)shortest.turns.push_back({.5*shortest.length,net});
  }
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
  if(counter_turns)for(double window:{.55,.35})
    trials.push_back({shortest,HJ_MAX_SPANS,window,heading,std::nullopt,padded});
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

  struct Fit {const Trial* trial; Phase curve; double defect;};
  std::vector<Fit> fits;
  for(const auto& trial:trials){
    if(run.stop())return false;
    auto curve=trial.guide.curve(trial.guide.length/(trial.spans-.25),trial.guide.length*trial.window,
                                 trial.entry,trial.exit);
    double defect=0.;
    const bool ready=cruise_timing(r,map,curve,trial.guide.length,&defect);
    if(ready && certify_cruise(r,run,previous,curve,incumbent,proof_s))return true;
    fits.push_back({&trial,std::move(curve),defect});
  }
  // Rank the existing continuous fits by their curvature and collision
  // residual before spending a nonlinear repair on them.
  const auto preferred=counter_turns?2:0;
  std::stable_sort(fits.begin()+preferred,fits.end(),[](const Fit& a,const Fit& b){return a.defect<b.defect;});
  const std::size_t repair_count=std::min<std::size_t>(fits.size(),8);
  for(std::size_t i=0;i<repair_count;++i){
    if(run.stop())break;
    auto& fit=fits[i];
    if(shape_cruise(r,fit.trial->obstacles,fit.curve,run) &&
       cruise_timing(r,map,fit.curve,fit.trial->guide.length) &&
       certify_cruise(r,run,previous,std::move(fit.curve),incumbent,proof_s))return true;
  }
  return false;
}

// Split the searched path at the biggest deviation from a section's chord.
// Each section gets its own spline resolution, and the cargo can rotate
// while translating instead of inheriting a stopped pivot from the lattice.
bool fit_cruise_sections(const Request& r,const std::vector<channel_repair::Box>& boxes,
                         const std::vector<Pose2d>& path,const Run& run,Plan& incumbent,double& proof_s,
                         const std::vector<Phase>& motion={},std::size_t first=0,std::size_t end=0,
                         std::size_t cruise_turn=0){
  if(path.size()<4 || run.stop())return false;
  const auto start=path.front(),goal=path.back();
  const auto& l=r.limits;
  const double net=delta(start.yaw,goal.yaw);
  const bool local=!motion.empty();
  if(!local && std::abs(net)<pi/4.)return false;
  const double incoming=first?evaluate_geometry(r,motion[first-1],1.).bodies[0].pose.yaw:r.start.heading[0];
  const FormationCollision map(r,r.cargo_polygon);
  auto tangent_at=[&](std::size_t i){
    return std::atan2(path[i+1].y-path[i-1].y,path[i+1].x-path[i-1].x);
  };
  const auto previous=terminal_quality(r,incumbent,run,proof_s);
  std::vector<std::size_t> cuts{0,path.size()-1};
  for(int sections=local?1:2;sections<=3&&!run.stop();++sections){
    if(sections>1){
      std::size_t middle=0,section=0;
      double bend=l.radius;
      for(std::size_t k=1;k<cuts.size();++k){
        const auto a=path[cuts[k-1]],b=path[cuts[k]];
        const Point chord{b.x-a.x,b.y-a.y};
        const double distance=std::hypot(chord.x,chord.y);
        if(distance<l.radius)continue;
        for(std::size_t i=cuts[k-1]+1;i<cuts[k];++i){
          const auto q=path[i];
          if(std::min(std::hypot(q.x-a.x,q.y-a.y),std::hypot(q.x-b.x,q.y-b.y))<3.*l.radius)continue;
          const double offset=std::abs((q.x-a.x)*chord.y-(q.y-a.y)*chord.x)/distance;
          if(offset>bend){bend=offset;middle=i;section=k;}
        }
      }
      if(sections==2 && cruise_turn){middle=cruise_turn;section=1;}
      if(!middle)break;
      cuts.insert(cuts.begin()+section,middle);
    }
    for(double fraction:{1.,.5,0.}){
      if(run.stop() || (std::abs(net)<1.e-8 && fraction!=1.))break;
      Plan proposal;
      double yaw=start.yaw;
      for(std::size_t k=1;k<cuts.size();++k){
        const bool last=k+1==cuts.size();
        const double next=last?start.yaw+net:start.yaw+net*fraction;
        auto points=std::vector<Pose2d>(path.begin()+cuts[k-1],path.begin()+cuts[k]+1);
        for(auto& q:points)q.yaw=yaw;
        CruiseGuide guide(points);
        if(std::abs(next-yaw)>1.e-8)guide.turns={{.5*guide.length,next-yaw}};
        const double spacing=std::max(std::clamp(guide.length/10.,1.7*l.radius,4.*l.radius),
                                      guide.length/(HJ_MAX_SPANS-.25));
        std::optional<Phase> best_phase;
        const auto departure=k==1?std::make_optional(incoming):
          local?std::make_optional(tangent_at(cuts[k-1])):std::nullopt;
        const auto arrival=local&&!last?std::make_optional(tangent_at(cuts[k])):std::nullopt;
        for(double scale:{1.,.72,1.35}){
          if(run.stop() || (!local && scale!=1.))break;
          auto curve=guide.curve(spacing*scale,.5*guide.length,departure,arrival);
          // A long chart across several bends often cuts a corner. Check
          // its spline first and spend repair effort on the shorter sections.
          const bool repair=scale==1. && (!local || sections>1);
          if(!cruise_timing(r,map,curve,guide.length) &&
             (!repair || !shape_cruise(r,boxes,curve,run) || !cruise_timing(r,map,curve,guide.length)))continue;
          if(!fit_action_clock(r,curve,run))continue;
          if(local)polish_action_clock(r,curve,run);
          if(!best_phase || curve.duration<best_phase->duration)best_phase=std::move(curve);
        }
        if(!best_phase)break;
        proposal.phases.push_back(std::move(*best_phase));
        yaw=next;
      }
      if(proposal.phases.size()+1!=cuts.size())continue;
      proposal.phases.insert(proposal.phases.begin(),motion.begin(),motion.begin()+first);
      proposal.phases.insert(proposal.phases.end(),motion.begin()+end,motion.end());
      proposal=prepare_fitted_chain(r,proposal,run);
      if(proposal.phases.empty() || !improves(r,cruise_quality(proposal),previous))continue;
      if(!timed_audit(r,proposal,run,proof_s).executable)continue;
      incumbent=std::move(proposal);
      return true;
    }
  }
  return false;
}

bool prefer_ackermann_cruise(const Request& r,const std::vector<channel_repair::Box>& boxes,
                            const Run& run,Plan& plan,double& proof_s){
  const auto motion=transport_phases(plan);
  for(std::size_t first=0;first<motion.size()&&!run.stop();++first){
    if(motion[first].mode!=Mode::O)continue;
    const CruiseGuide oblique(motion,first,first+1);
    // Trigger a cruise refit when the phase is long enough for a full
    // turning diameter and a run-in/run-out on both sides.
    if(oblique.length<6.*r.limits.radius)continue;
    std::size_t end=first+1;
    while(end<motion.size()){
      const CruiseGuide next(motion,end,end+1);
      if(!next.turns.empty())break;
      ++end;
    }
    for(;end>first&&!run.stop();--end){
      const CruiseGuide guide(motion,first,end);
      std::vector<Pose2d> path;
      for(const auto q:guide.xy)path.push_back({q.x,q.y,guide.initial_yaw});
      std::size_t bend=0;
      double curvature=0.;
      for(std::size_t i=1;i+1<oblique.xy.size();++i){
        const auto a=guide.xy[i-1],b=guide.xy[i],c=guide.xy[i+1];
        if(distance(b,guide.xy.front())<3.*r.limits.radius ||
           distance(b,guide.xy.back())<3.*r.limits.radius)continue;
        const double angle=delta(std::atan2(b.y-a.y,b.x-a.x),std::atan2(c.y-b.y,c.x-b.x));
        const double k=2.*std::abs(angle)/(distance(a,b)+distance(b,c));
        if(k>curvature){curvature=k;bend=i;}
      }
      if(fit_cruise_sections(r,boxes,path,run,plan,proof_s,motion,first,end,bend))return true;
    }
  }
  return false;
}

} // namespace

namespace {
// Project the control polygon onto the oblique steering cone while retaining
// the two boundary poses. Isotonic regression makes the smallest change to
// the longitudinal control coordinates with these fixed endpoints.
bool project_oblique_controls(const Request& r,Route& control,double heading) {
  const Point forward{std::cos(heading),std::sin(heading)};
  const Point left{-forward.y,forward.x};
  const auto project=[](Point a,Point b){return a.x*b.x+a.y*b.y;};
  const double steer=std::min(r.limits.steer_angle,pi/2.)-.02;
  if(steer<=0.)return false;
  const double slope=1./std::tan(steer);
  std::vector<double> required(control.size());
  for(std::size_t i=1;i<control.size();++i){
    const Point d{control[i].x-control[i-1].x,control[i].y-control[i-1].y};
    required[i]=required[i-1]+slope*std::abs(project(d,left))+1.e-6;
  }
  const double lo=project(control.front(),forward);
  const double hi=project(control.back(),forward)-required.back();
  if(hi<lo)return false;
  struct Block {double sum;std::size_t count;};
  std::vector<Block> blocks;
  for(std::size_t i=1;i+1<control.size();++i){
    blocks.push_back({project(control[i],forward)-required[i],1});
    while(blocks.size()>1){
      const auto b=blocks.back(),a=blocks[blocks.size()-2];
      if(a.sum/a.count<=b.sum/b.count)break;
      blocks.pop_back();blocks.back()={a.sum+b.sum,a.count+b.count};
    }
  }
  std::size_t i=1;
  for(const auto& b:blocks){
    const auto station=std::clamp(b.sum/b.count,lo,hi);
    for(std::size_t j=0;j<b.count;++j,++i){
      const auto correction=station+required[i]-project(control[i],forward);
      control[i].x+=forward.x*correction;
      control[i].y+=forward.y*correction;
    }
  }
  return true;
}

// A fixed-heading oblique phase needs one wheel branch over its entire
// tangent cone. Bernstein derivative control points bound that cone.
// Choose the nearest feasible chassis heading and gear together, including
// the case where the original cell edges picked different branches.
bool oblique_headings(const Request& r,Phase& phase,const Headings& incoming) {
  const auto& first=phase.pieces.front();
  const auto direction=std::atan2(first.y[1]-first.y[0],first.x[1]-first.x[0]);
  double low=0.,high=0.;
  for(const auto& piece:phase.pieces)for(std::size_t i=1;i<piece.x.size();++i){
    const auto dx=piece.x[i]-piece.x[i-1],dy=piece.y[i]-piece.y[i-1];
    if(std::hypot(dx,dy)<1.e-10)continue;
    const auto offset=delta(direction,std::atan2(dy,dx));
    low=std::min(low,offset);high=std::max(high,offset);
  }
  const double steer=std::min(r.limits.steer_angle,pi/2.)-1.e-6;
  if(high-low>=2.*steer)return false;
  const double middle=direction+.5*(low+high),radius=steer-.5*(high-low);
  for(std::size_t i=0;i<r.vehicles.size();++i){
    double minimum=std::numeric_limits<double>::infinity();
    for(int gear:{1,-1}){
      if(gear<0&&!r.allow_reverse)break;
      const auto offset=delta(middle+(gear<0?pi:0.),incoming[i]);
      const auto spin=std::clamp(offset,-radius,radius)-offset;
      // A small displacement into the cone avoids running a wheel against
      // its mechanical stop through a long nominally sideways leg.
      const double nominal=std::clamp(offset,-.98*radius,.98*radius);
      if(std::abs(spin)>=minimum)continue;
      minimum=std::abs(spin);
      phase.gear[i]=gear;
      phase.heading0[i]=phase.heading1[i]=
        spin==0.?incoming[i]:incoming[i]+nominal-offset;
    }
  }
  return true;
}

void merge_oblique_runs(const Request& r,const Run& run,Plan& plan) {
  auto motion=transport_phases(plan);
  const FormationCollision map(r,r.cargo_polygon);
  for(std::size_t first=0;first<motion.size()&&!run.stop();){
    const auto entry=motion[first];
    std::size_t last=first+1;
    const double yaw=entry.pieces.front().yaw.front();
    auto constant_yaw=[&](const Phase& phase) {
      return std::all_of(phase.pieces.begin(),phase.pieces.end(),[&](const Piece& piece){
        return std::all_of(piece.yaw.begin(),piece.yaw.end(),[&](double value){return std::abs(value-yaw)<1.e-8;});
      });
    };
    if(!constant_yaw(entry)){++first;continue;}
    while(last<motion.size()&&constant_yaw(motion[last]))++last;
    if(last-first<2){++first;continue;}
    const auto& a=entry.pieces.front();
    const auto& l=r.limits;
    const double speed=std::min({l.speed,l.wheel_speed,l.high_steer_speed>0.?l.high_steer_speed:l.speed,
                                l.cargo_center_speed>0.?l.cargo_center_speed:l.speed});
    bool accepted=false;
    for(std::size_t end=last;end>first+1&&!accepted&&!run.stop();--end){
      if(std::none_of(motion.begin()+first,motion.begin()+end,[](const Phase& phase){return phase.mode==Mode::O;}))continue;
      Route path{{a.x.front(),a.y.front()}};
      double length=0.;
      for(std::size_t i=first;i<end;++i)for(const auto& piece:motion[i].pieces){
        const Point q{piece.x.back(),piece.y.back()};
        const double step=distance(path.back(),q);
        if(step<1.e-8)continue;
        length+=step;
        path.push_back(q);
      }
      if(length<1.e-7)continue;
      for(double spacing:{2.4,1.25,.65}){
        if(run.stop())break;
        const int spans=std::clamp(int(std::ceil(length/spacing)),2,72);
        const auto control=translation_controls(path,spans);
        for(Mode mode:{Mode::A,Mode::O}){
          auto variant=control;
          if(mode==Mode::O)project_oblique_controls(r,variant,central_tangent(path));
          auto phase=translation_spline(variant,a.yaw.front(),spans);
          phase.mode=mode;
          if(mode==Mode::O){
            const auto entry_pose=evaluate_geometry(r,entry,0.);
            Headings heads{};
            for(std::size_t i=0;i<r.vehicles.size();++i)heads[i]=entry_pose.bodies[i].pose.yaw;
            if(!oblique_headings(r,phase,heads))continue;
            time_linear_phase(phase,length,speed,l.acceleration,l.jerk,l.min_motion_duration);
          }else if(!cruise_timing(r,map,phase,length))continue;
          if(!fit_action_clock(r,phase,run))continue;
          Plan replacement;
          replacement.phases.insert(replacement.phases.end(),motion.begin(),motion.begin()+first);
          replacement.phases.push_back(std::move(phase));
          replacement.phases.insert(replacement.phases.end(),motion.begin()+end,motion.end());
          replacement=prepare_fitted_chain(r,replacement,run);
          if(replacement.phases.empty() || duration(replacement)>=duration(plan))continue;
          // Keep shortening the draft even if this local change still leaves
          // it over the task cap. Submission always checks the complete task.
          if(duration(replacement)<=r.task_duration_cap && !run.check(r,replacement).executable)continue;
          plan=std::move(replacement);
          motion=transport_phases(plan);
          accepted=true;
          break;
        }
        if(accepted)break;
      }
    }
    ++first;
  }
}

// A small spin at an O-to-A join is often caused by fitting the oblique
// wheel branch without the outgoing Ackermann heading. Fit that heading
// with the whole O phase and let the normal join logic recompute Prepare.
bool align_oblique_join(const Request& r,const Run& run,Plan& plan){
  const auto motion=transport_phases(plan);
  for(std::size_t i=1;i<motion.size()&&!run.stop();++i){
    const auto& before=motion[i-1];
    const auto& after=motion[i];
    if(before.mode!=Mode::O || before.pieces.size()<2 || after.mode!=Mode::A)continue;
    const auto outgoing=evaluate_geometry(r,after,0.);
    double turn=0.;
    for(std::size_t v=0;v<r.vehicles.size();++v)
      turn=std::max(turn,std::abs(delta(before.heading0[v],outgoing.bodies[v].pose.yaw)));
    if(turn<1.e-8 || turn>pi/12.)continue;
    const auto& front=before.pieces.front();
    Route path{{front.x.front(),front.y.front()}};
    for(const auto& p:before.pieces)path.push_back({p.x.back(),p.y.back()});
    const double drive=outgoing.bodies[0].pose.yaw+(before.gear[0]<0?pi:0.);
    const int spans=before.pieces.size();
    auto controls=translation_controls(path,spans);
    if(!project_oblique_controls(r,controls,drive))continue;
    auto phase=translation_spline(controls,front.yaw.front(),spans);
    phase.mode=Mode::O;phase.gear=before.gear;
    phase.duration=before.duration;phase.cruise_ramp_fraction=before.cruise_ramp_fraction;
    for(std::size_t v=0;v<r.vehicles.size();++v)
      phase.heading0[v]=phase.heading1[v]=outgoing.bodies[v].pose.yaw;
    if(!fit_action_clock(r,phase,run))continue;
    Plan replacement{motion};
    replacement.phases[i-1]=std::move(phase);
    replacement=prepare_fitted_chain(r,replacement,run);
    if(replacement.phases.empty() || duration(replacement)>=duration(plan) ||
       !run.check(r,replacement).executable)continue;
    plan=std::move(replacement);
    return true;
  }
  return false;
}
} // namespace

double refine_polygon_cruise(const Request&,const Plan&,const Run&,ActionCandidates&);

double refine_formation_actions(const Request& r,const std::vector<channel_repair::Box>& boxes,
                                const Run& run,Plan source,ActionCandidates& output) {
  if(!r.cargo_polygon.empty())return refine_polygon_cruise(r,source,run,output);
  const bool started_certified=output.best()!=nullptr;
  Plan blended=source;
  merge_oblique_runs(r,run,blended);
  output.submit(std::move(blended),run,"ACTION_LATTICE_REFINED",true);
  Plan refined=started_certified?*output.best():source;
  Request fitting=r;
  fitting.task_duration_cap=std::max(r.task_duration_cap,duration(refined));
  const Request& intermediate=fitting.task_duration_cap>r.task_duration_cap?fitting:r;
  double proof=0.;
  const auto now=Clock::now();
  refine_cruise(intermediate,boxes,run.until(now+(run.end-now)/2),refined,proof);
  merge_oblique_runs(r,run,refined);
  output.submit(refined,run,"ACTION_LATTICE_REFINED",true);
  std::vector<Pose2d> geometry{r.start.reference};
  const auto& guide=started_certified?*output.best():source;
  for(const auto& phase:guide.phases){
    if(phase.kind!=Kind::Motion || phase.mode==Mode::S)continue;
    for(const auto& piece:phase.pieces)
      geometry.push_back({piece.x.back(),piece.y.back(),piece.yaw.back()});
  }
  if(geometry.size()>2 && !run.stop()){
    if(const auto* best=output.best())refined=*best;
    const auto is_motion=[](const Phase& phase){return phase.kind==Kind::Motion;};
    const bool has_oblique=std::any_of(refined.phases.begin(),refined.phases.end(),[](const Phase& phase){
      return phase.kind==Kind::Motion && phase.mode==Mode::O;
    });
    const auto phases=std::count_if(refined.phases.begin(),refined.phases.end(),is_motion);
    const bool single=(!has_oblique || phases<9) &&
      moving_turn(intermediate,boxes,geometry,run,refined,proof);
    if(single || (has_oblique && fit_cruise_sections(intermediate,boxes,geometry,run,refined,proof)))
      output.submit(refined,run,"ACTION_LATTICE_REFINED",true);
    if(const auto* best=output.best())refined=*best;
    if(align_oblique_join(r,run,refined))
      output.submit(refined,run,"ACTION_LATTICE_REFINED",true);
    if(const auto* best=output.best())refined=*best;
    while(prefer_ackermann_cruise(r,boxes,run,refined,proof)){
      if(!output.submit(refined,run,"ACTION_LATTICE_ACKERMANN_CRUISE",true))break;
      refined=*output.best();
    }
  }
  return proof;
}

} // namespace fwis_hybrid_joint::search_detail
