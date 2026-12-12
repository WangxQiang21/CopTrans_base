#pragma once
#include "single_lattice.hpp"

namespace fwis_hybrid_joint::lattice {
// One-way, acyclic short-cut graph along the obstacle guide. Unlike the
// reversible arc tree, orientation and wheel branch are never reversed.
struct LinkGraph {
  const World& map;
  const Request& r;
  const Limits& l;
  struct State {
    int previous;
    Phase edge;
    double cost;
    int signature;
  };
  struct Site {
    Pose2d pose;
    std::vector<int> labels;
  };
  std::vector<std::vector<Site>> stations;
  std::vector<State> chain;
  LinkGraph(const World& m,const Request& input):map(m),r(input),l(input.limits){}

  // Dijkstra parents rank cross-sections, never prescribe a driven path.
  void build(const Field& field,const Path& path) {
    const auto a=r.start.reference,b=r.goal.reference;
    std::vector<Pose2d> spine{a};
    if(!path.empty()){
      for(auto arc:path){
        int n=std::max(1,int(std::ceil(std::abs(arc.travel)/.36)));
        arc.travel/=n;
        for(int j=0;j<n;++j)spine.push_back(advance(spine.back(),arc));
      }
      spine.pop_back();
    }else for(int k=field.index(a);k>=0;k=field.parent[k]){
      map.poll();
      Pose2d p{field.o.x+(k%field.w+.5)*field.step,field.o.y+(k/field.w+.5)*field.step,0.};
      if(dist(p,spine.back())>.26 && dist(p,b)>.16)spine.push_back(p);
    }
    spine.push_back(b);
    std::vector<double> yaw{a.yaw};
    for(double h:{b.yaw,0.,pi/2.,pi,-pi/2.}){
      if(std::none_of(yaw.begin(),yaw.end(),[&](double v){return std::abs(delta(v,h))<1e-8;}))
        yaw.push_back(h);
    }
    for(size_t i=0;i<spine.size();++i){
      map.poll();
      auto& layer=stations.emplace_back();
      auto p=spine[i];
      auto u=spine[i?i-1:i],v=spine[std::min(i+1,spine.size()-1)];
      const double angle=std::atan2(v.y-u.y,v.x-u.x);
      auto orientations=yaw;
      if(!path.empty()){
        for(double h:{p.yaw,p.yaw+pi}){
          if(std::none_of(orientations.begin(),orientations.end(),[&](double v){return std::abs(delta(v,h))<1e-7;}))
            orientations.push_back(h);
        }
      }
      std::vector<Pose2d> locations{p};
      if(i && i+1<spine.size()){
        const double left=std::atan2(p.y-u.y,p.x-u.x), right=std::atan2(v.y-p.y,v.x-p.x);
        const bool corner=std::abs(delta(left,right))>.20;
        if(path.empty() && corner){
          for(double h:{angle,angle+pi,left,right}){
            if(std::none_of(orientations.begin(),orientations.end(),[&](double v){return std::abs(delta(v,h))<1e-7;}))
              orientations.push_back(h);
          }
          for(int k=0;k<8;++k)for(double d:{.11,.22})
            locations.push_back({p.x+d*std::cos(k*pi/4.),p.y+d*std::sin(k*pi/4.),0.});
        }else if(path.empty()){
          for(double d:{-.14,.14})
            locations.push_back({p.x-d*std::sin(angle),p.y+d*std::cos(angle),0.});
        }
      }
      for(auto pos:locations){
        for(auto h:orientations){
          Pose2d q{pos.x,pos.y,h};
          if(map.clear(q))layer.push_back({q,{}});
        }
      }
    }
    if(!stations.front().empty()){
      chain.push_back({-1,{},0.,-1});
      stations.front().front().labels.push_back(0);
    }
  }

  // Only a search prefilter. Every selected edge goes through the original
  // interval certifier on the full motion, including wheel transition phases.
  bool swept(Pose2d a,Pose2d b)const{
    const double dh=delta(a.yaw,b.yaw);
    const double radius=.5*(dist(a,b)+map.corner*std::abs(dh));
    Pose2d mid{.5*(a.x+b.x),.5*(a.y+b.y),a.yaw+.5*dh};
    if(map.clear(mid,radius))return true;
    return radius>.0005 && map.clear(mid) && swept(a,mid) && swept(mid,b);
  }
  // A cubic Hermite curve in the common degree-five basis. This is a
  // geometry proposal only: curvature, jerk and full sweep are rechecked.
  std::optional<Phase> rolling(Pose2d a,Pose2d b,double d,double bearing,int gear)const {
    double alpha=delta(a.yaw,bearing),beta=delta(b.yaw,bearing);
    if(std::max(std::abs(alpha),std::abs(beta))>std::min(1.25,.8*d/l.radius))return {};
    if(d<l.radius*std::abs(delta(a.yaw,b.yaw))*.6)return {};
    double t=gear*d/std::pow(std::cos(delta(a.yaw,b.yaw)/4),2);
    auto axis=[&](double x,double y,double u,double v){
      return arc_axis(x,y,t*u,t*v,6*(y-x)-t*(4*u+2*v),-6*(y-x)+t*(2*u+4*v));
    };
    Phase e;
    e.gear[0]=gear;
    e.pieces.push_back({axis(a.x,b.x,std::cos(a.yaw),std::cos(b.yaw)),
                        axis(a.y,b.y,std::sin(a.yaw),std::sin(b.yaw)),{}});
    const int n=std::max(5,int(std::ceil(d/.09)));
    double peak=0.;
    for(int i=0;i<=n;++i){
      auto body=evaluate_geometry(r,e,double(i)/n).bodies[0];
      peak=std::max(peak,std::abs(body.curvature));
      if(peak*l.radius>1. || !map.clear(body.pose))return {};
    }
    search_detail::time_linear_phase(e,d,std::min(l.speed,l.yaw_rate/std::max(peak,1.e-9)),
                                    l.acceleration,l.jerk,l.min_motion_duration);
    return e;
  }

  void extend(const Site& from,Site& dest,const Phase& edge,double wheel) {
    // Compare several incoming steering labels in each mode and gear.
    const int tag=(2*int(edge.mode)+(edge.gear[0]<0))*100+int(std::lround(wheel*12.));
    int parent=-1;
    double price=inf;
    for(int id:from.labels){
      if(chain[id].cost+edge.duration>=price)continue;
      Plan boundary;
      if(id)boundary.phases.push_back(chain[id].edge);
      search_detail::append_motion(r,boundary,edge);
      double total=chain[id].cost+edge.duration;
      if(boundary.phases.size()>(id?2u:1u))total+=boundary.phases[boundary.phases.size()-2].duration;
      if(total<price){price=total;parent=id;}
    }
    if(parent<0 || price>r.task_duration_cap)return;
    auto& ids=dest.labels;
    auto old=std::find_if(ids.begin(),ids.end(),[&](int id){return chain[id].signature==tag;});
    if(old==ids.end() && ids.size()>=4)
      old=std::max_element(ids.begin(),ids.end(),[&](int i,int j){return chain[i].cost<chain[j].cost;});
    if(old!=ids.end() && chain[*old].cost<=price+1.e-8)return;
    int id=int(chain.size());
    chain.push_back({parent,edge,price,tag});
    if(old==ids.end())ids.push_back(id);else *old=id;
  }

  std::vector<Plan> paths(const Field& field,const Path& arcs,bool pure){
    build(field,arcs);
    for(size_t i=0;i<stations.size();++i){
      map.poll();
      auto& layer=stations[i];
      if(!pure)for(const auto& from:layer){
        if(from.labels.empty())continue;
        for(auto& to:layer){
          if(&from==&to || dist(from.pose,to.pose)>1.e-8 || !swept(from.pose,to.pose))continue;
          Sample rest;rest.reference=rest.bodies[0].pose=from.pose;
          auto spin=search_detail::stationary_spin(r,rest,uniform_vehicle_slots(to.pose.yaw));
          extend(from,to,spin,0.);
        }
      }
      // Expand long links first. The price is for a complete motion between
      // true stops; intermediate spatial samples carry no stop charge.
      for(size_t j=stations.size();j-- > i+1;){
        map.poll();
        for(const auto& from:layer){
          if(from.labels.empty())continue;
          const auto a=from.pose;
          const auto seed=*std::min_element(from.labels.begin(),from.labels.end(),[&](int x,int y){return chain[x].cost<chain[y].cost;});
          const double base=chain[seed].cost;
          for(auto& to:stations[j]){
            const auto b=to.pose;
            const auto d=dist(a,b);
            if(d<1.e-5)continue;
            if(to.labels.size()>=4 && std::all_of(to.labels.begin(),to.labels.end(),[&](int k){
                return chain[k].cost<=base+std::max(d/l.speed,std::sqrt(4.*d/l.acceleration));}))continue;
            const auto h=std::atan2(b.y-a.y,b.x-a.x);
            const int g=std::cos(h-a.yaw)<0.?-1:1;
            if(g<0 && !r.allow_reverse)continue;
            const auto bearing=g<0?h+pi:h;
            if(!pure && std::abs(delta(a.yaw,b.yaw))<1.e-8){
              const double turn=delta(a.yaw,bearing);
              if(std::abs(turn)>1.e-7 && std::abs(turn)<=l.steer_angle && swept(a,b)){
                auto e=search_detail::straight_motion(r,a,b,g);
                e.mode=Mode::O;
                e.heading0[0]=e.heading1[0]=a.yaw;
                const double vmax=l.high_steer_speed>0. && std::abs(turn)>=l.high_steer_angle?
                                  std::min(l.speed,l.high_steer_speed):l.speed;
                search_detail::time_linear_phase(e,d,vmax,l.acceleration,l.jerk,l.min_motion_duration);
                extend(from,to,e,turn);
              }
            }
            if(std::abs(delta(a.yaw,b.yaw))*l.radius>1.5*d)continue;
            if(auto e=rolling(a,b,d,bearing,g)){
              const double k=evaluate_geometry(r,*e,1.).bodies[0].curvature;
              extend(from,to,*e,std::atan(.5*l.wheelbase*k));
            }
          }
        }
      }
    }
    std::vector<int> ends;
    for(auto& dest:stations.back()){
      if(std::abs(delta(dest.pose.yaw,r.goal.reference.yaw))<1.e-8)
        ends.insert(ends.end(),dest.labels.begin(),dest.labels.end());
    }
    std::sort(ends.begin(),ends.end(),[&](int i,int j){return chain[i].cost<chain[j].cost;});
    std::vector<Plan> result;
    for(int id:ends){
      auto& phases=result.emplace_back().phases;
      for(int k=id;k>0;k=chain[k].previous)phases.push_back(chain[k].edge);
      std::reverse(phases.begin(),phases.end());
    }
    return result;
  }
};
} // namespace fwis_hybrid_joint::lattice
