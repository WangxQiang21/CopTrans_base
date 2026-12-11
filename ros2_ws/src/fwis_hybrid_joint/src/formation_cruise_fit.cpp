#include "action_search.hpp"
#include "mtcg_sections.hpp"
#include "channel_repair.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <limits>

namespace fwis_hybrid_joint::search_detail {
namespace {

using Jet = Eigen::Vector3d;
using Controls = Eigen::Matrix<double,Eigen::Dynamic,3,Eigen::RowMajor>;
using Vector = Eigen::VectorXd;

// The objective uses the signed raster distance and its gradient only to
// move control points. The exact swept polygon remains the acceptance test.
class DistanceField {
public:
  DistanceField(const GridSnapshot& map,const Run& run)
      : width_(map.width()),height_(map.height()),origin_(map.origin()),resolution_(map.resolution()) {
    if(width_<2 || height_<2)return;
    // Bound memory for the guidance objective. Occupied source cells block the
    // whole coarse cell. Swept certification still uses the original map.
    std::optional<GridSnapshot> reduced;
    if(std::uint64_t(width_)*height_>16000000){
      const int original_width=width_,original_height=height_;
      int stride=1;
      do{
        stride*=2;
        width_=(original_width+stride-1)/stride;
        height_=(original_height+stride-1)/stride;
      }while(std::uint64_t(width_)*height_>16000000);
      if(width_<2 || height_<2)return;
      resolution_*=stride;
      std::vector<std::uint8_t> occupied(std::size_t(width_)*height_);
      for(int row=0;row<height_ && !run.stop();++row){
        for(int col=0;col<width_;++col){
          bool hit=false;
          for(int y=0;y<stride && !hit;++y){
            for(int x=0;x<stride && !hit;++x){
              const int r=row*stride+y,c=col*stride+x;
              hit=r>=original_height || c>=original_width || map.occupied(c,r);
            }
          }
          occupied[std::size_t(row)*width_+col]=hit?100:0;
        }
      }
      if(run.stop())return;
      reduced.emplace(width_,height_,resolution_,origin_,std::move(occupied));
    }
    const auto& field_map=reduced?*reduced:map;
    auto occupied=distance_transform(field_map,true,run);
    if(run.stop())return;
    auto free=distance_transform(field_map,false,run);
    if(run.stop())return;
    values_.resize(occupied.size());
    for(std::size_t i=0;i<values_.size();++i)
      values_[i]=float(resolution_*(std::sqrt(occupied[i])-std::sqrt(free[i])));
  }

  bool ready() const {return !values_.empty();}

  Jet sample(double x,double y) const {
    const double column=(x-origin_.x)/resolution_-.5;
    const double row=(y-origin_.y)/resolution_-.5;
    const double cx=std::clamp(column,0.,double(width_-1));
    const double cy=std::clamp(row,0.,double(height_-1));
    const int ix=std::min(int(cx),width_-2),iy=std::min(int(cy),height_-2);
    const double u=cx-ix,v=cy-iy;
    const auto i=iy*width_+ix;
    const double a=values_[i],b=values_[i+1],c=values_[i+width_],d=values_[i+width_+1];
    const double outside_x=column-cx,outside_y=row-cy,outside=std::hypot(outside_x,outside_y);
    const double gradient_x=((1.-v)*(b-a)+v*(d-c))/resolution_;
    const double gradient_y=((1.-u)*(c-a)+u*(d-b))/resolution_;
    const double gap=(1.-v)*((1.-u)*a+u*b)+v*((1.-u)*c+u*d);
    if(outside>0.)return {std::min(0.,gap)-resolution_*outside,-outside_x/outside,-outside_y/outside};
    return {gap,gradient_x,gradient_y};
  }

private:
  int width_,height_;
  Point origin_;
  double resolution_;
  std::vector<float> values_;

  std::vector<float> distance_transform(const GridSnapshot& map,bool wanted,const Run& run) const {
    const auto extent=std::max(width_,height_);
    const double far=2.*extent*extent;
    std::vector<double> line(extent),bounds(extent+1);
    std::vector<int> sites(extent);
    std::vector<float> result(std::size_t(width_)*height_);
    auto transform=[&](int count,auto read,auto write) {
      for(int i=0;i<count;++i)line[i]=read(i);
      int last=0;
      sites[0]=0;
      bounds[0]=-std::numeric_limits<double>::infinity();
      bounds[1]=std::numeric_limits<double>::infinity();
      for(int i=1;i<count;++i){
        auto intersection=[&](int j){return .5*((line[i]-line[j])/(i-j)+i+j);};
        while(last && intersection(sites[last])<=bounds[last])--last;
        const double left=intersection(sites[last]);
        sites[++last]=i;
        bounds[last]=left;
        bounds[last+1]=std::numeric_limits<double>::infinity();
      }
      last=0;
      for(int i=0;i<count;++i){
        while(bounds[last+1]<i)++last;
        const double delta=double(i-sites[last]);
        write(i,float(line[sites[last]]+delta*delta));
      }
    };
    for(int row=0;row<height_&&!run.stop();++row)
      transform(width_,[&](int x){return map.occupied(x,row)==wanted?0.:far;},
                [&](int x,float d){result[std::size_t(row)*width_+x]=d;});
    for(int col=0;col<width_&&!run.stop();++col)
      transform(height_,[&](int y){return result[std::size_t(y)*width_+col];},
                [&](int y,float d){result[std::size_t(y)*width_+col]=d;});
    return result;
  }
};

struct StationPath {
  std::vector<double> station;
  std::vector<Jet> poses;

  explicit StationPath(const Plan& plan) {
    auto value=[](const Quintic& polynomial,double u){
      return channel_repair::bernstein(polynomial.data(),5,u);
    };
    for(const auto& phase:plan.phases){
      if(phase.kind!=Kind::Motion || phase.mode==Mode::S)continue;
      for(const auto& p:phase.pieces){
        double bound=0.;
        for(int i=1;i<=5;++i)bound+=std::hypot(p.x[i]-p.x[i-1],p.y[i]-p.y[i-1]);
        const int samples=std::max(2,int(std::ceil(bound/.12)));
        for(int i=0;i<=samples;++i){
          const double u=double(i)/samples;
          Jet q(value(p.x,u),value(p.y,u),value(p.yaw,u));
          if(poses.empty()){
            station.push_back(0.);
          }else{
            const auto& a=poses.back();
            const double ds=(a-q).head<2>().norm();
            if(ds<1.e-8)continue;
            q.z()=a.z()+delta(a.z(),q.z());
            station.push_back(station.back()+ds);
          }
          poses.push_back(q);
        }
      }
    }
  }

  Jet at(double distance) const {
    const auto last=std::upper_bound(station.begin(),station.end(),distance);
    if(last==station.begin())return poses.front();
    if(last==station.end())return poses.back();
    const auto j=last-station.begin();
    const double t=(distance-station[j-1])/(station[j]-station[j-1]);
    return (1.-t)*poses[j-1]+t*poses[j];
  }
};

struct Stencil {
  std::size_t first;
  std::array<Quintic,4> weights;
};

// The derivatives are evaluated with the same clamped quintic basis used
// for the exact Bernstein spans exported to the motion certificate.
Stencil spline_basis(const std::vector<double>& knots,double station,int span_count) {
  const int k=std::min(span_count+4,int(std::upper_bound(knots.begin(),knots.end(),station)-knots.begin()-1));
  Stencil basis{std::size_t(k-5),{}};
  basis.weights[0][5]=1.;
  for(int degree=1;degree<=5;++degree){
    const auto prior=basis.weights;
    basis.weights={};
    for(int j=5-degree;j<=5;++j){
      const int i=int(basis.first)+j;
      auto add=[&](int column,double numerator,double denominator,double sign){
        if(denominator<=0.)return;
        for(int order=0;order<=3;++order){
          basis.weights[order][j]+=numerator*prior[order][column]/denominator;
          if(order)basis.weights[order][j]+=order*sign*prior[order-1][column]/denominator;
        }
      };
      add(j,station-knots[i],knots[i+degree]-knots[i],1.);
      if(j<5)add(j+1,knots[i+degree+1]-station,knots[i+degree+1]-knots[i+1],-1.);
    }
  }
  return basis;
}

std::vector<Point> outline_samples(const CargoPolygon& polygon,double spacing) {
  std::vector<Point> points;
  for(std::size_t i=0;i<polygon.size();++i){
    const auto a=polygon[i],b=polygon[(i+1)%polygon.size()];
    const auto count=std::max(1,int(std::ceil(distance(a,b)/spacing)));
    for(int j=0;j<count;++j){
      const double u=double(j)/count;
      points.push_back({a.x+u*(b.x-a.x),a.y+u*(b.y-a.y)});
    }
  }
  return points;
}

class CruiseFit {
public:
  CruiseFit(const Request& r,const DistanceField& field,const StationPath& path,double spacing,bool dense,
            std::optional<std::array<double,2>> tangents=std::nullopt)
      : r_(r),field_(field),length_(path.station.back()),
        count_(std::clamp(int(std::ceil(length_/spacing)),6,300)),step_(length_/count_),
        preferred_(count_+5,3),cargo_(outline_samples(r.cargo_polygon,dense?.075:.32)),
        replay_(outline_samples(r.replay_cargo_polygon,dense?.085:.42)),
        cargo_gap_(dense?.079:.075),replay_gap_(dense?.095:.085),cargo_weight_(dense?7.:5.),
        replay_weight_(dense?7.:4.) {
    if(tangents){
      coupled_=true;
      cargo_weight_=40.; replay_weight_=22.;
      cargo_gap_=r.cargo_polygon.empty()?.16:.10;
      replay_gap_=.105;
    }
    if(coupled_ && cargo_.empty() && r.cargo){
      const auto& b=*r.cargo;
      CargoPolygon corners;
      for(auto [sx,sy]:{std::pair{-1,-1},{1,-1},{1,1},{-1,1}})
        corners.push_back({b[0]+sx*b[2]/2,b[1]+sy*b[3]/2});
      cargo_=outline_samples(corners,.16);
    }
    std::vector<double> knots(6,0.);
    for(int j=1;j<count_;++j)knots.push_back(step_*j);
    knots.insert(knots.end(),6,length_);
    for(int i=0;i<preferred_.rows();++i){
      const double u=greville(knots,i);
      preferred_.row(i)=path.at(u);
      preferred_(i,2)*=yaw_scale;
    }
    for(int i=0;i<3;++i){
      const int last=count_+4-i;
      const double start=greville(knots,i),end=greville(knots,last)-length_;
      const auto& a=r.start.reference;
      const auto& b=r.goal.reference;
      preferred_.row(i)=Jet(a.x+start*std::cos(tangents?(*tangents)[0]:r.start.heading[0]),a.y+start*std::sin(tangents?(*tangents)[0]:r.start.heading[0]),
                             yaw_scale*(tangents?path.poses.front().z()+delta(path.poses.front().z(),a.yaw):a.yaw));
      preferred_.row(last)=Jet(b.x+end*std::cos(tangents?(*tangents)[1]:r.goal.heading[0]),b.y+end*std::sin(tangents?(*tangents)[1]:r.goal.heading[0]),
                                yaw_scale*(path.poses.back().z()+delta(path.poses.back().z(),b.yaw)));
    }
    const int samples=int(std::ceil(length_/(dense?.20:.32)));
    basis_.reserve(samples+1);
    for(int j=0;j<=samples;++j)basis_.push_back(spline_basis(knots,length_*j/samples,count_));
    // Keep the ordered visits while allowing the cruise to shorten inside
    // the corridor. Each crossing may move anywhere inside its gate.
    std::size_t next=0;
    if(coupled_)for(const auto& box:r.ordered_reference_gates){
      std::size_t best=next;
      double closest=std::numeric_limits<double>::infinity();
      for(std::size_t j=next;j<path.poses.size();++j){
        const auto& p=path.poses[j];
        const double dx=p.x()-.5*(box[0]+box[1]),dy=p.y()-.5*(box[2]+box[3]);
        if(dx*dx+dy*dy<closest){closest=dx*dx+dy*dy;best=j;}
      }
      gates_.push_back({spline_basis(knots,path.station[best],count_),box});
      next=best;
    }
  }

  void focus(const std::vector<std::pair<std::size_t,bool>>& blocked) {
    if(pressure_.empty()){
      pressure_.assign(count_,1.);
      curvature_pressure_.assign(count_,1.);
    }
    for(auto [k,curvature]:blocked){
      auto& weight=curvature?curvature_pressure_:pressure_;
      for(int delta=-2;delta<=2;++delta){
        const int j=int(k)+delta;
        if(j>=0 && j<count_)weight[j]=std::min(512.,weight[j]*(delta==0?8.:2.));
      }
    }
  }

  Vector start() const {
    return Eigen::Map<const Vector>(preferred_.data()+9,3*(preferred_.rows()-6));
  }

  double objective(const Vector& x,Vector& gradient) const {
    const auto c=controls(x);
    Controls g=.05*(c-preferred_);
    double total=.025*(c-preferred_).squaredNorm();
    for(const auto& stencil:basis_){
      std::array<Jet,4> jet{Jet::Zero(),Jet::Zero(),Jet::Zero(),Jet::Zero()};
      for(std::size_t j=0;j<6;++j){
        const Jet point=c.row(stencil.first+j);
        for(int k=0;k<4;++k)jet[k]+=point*stencil.weights[k][j];
      }
      std::array<Jet,4> derivative{Jet::Zero(),Jet::Zero(),Jet::Zero(),Jet::Zero()};
      const auto span=std::min<std::size_t>(stencil.first,count_-1);
      const double pressure=pressure_.empty()?1.:pressure_[span];
      total+=sample_cost(jet[0],jet[1],derivative[0],derivative[1],pressure);
      const Jet acceleration_weight(5.,5.,3.),jerk_weight(2.,2.,2.);
      derivative[2]=2.*acceleration_weight.cwiseProduct(jet[2]);
      derivative[3]=2.*jerk_weight.cwiseProduct(jet[3]);
      total+=.5*(derivative[2].dot(jet[2])+derivative[3].dot(jet[3]));
      if(coupled_)total+=mount_curvature(jet,derivative,curvature_pressure_.empty()?1.:curvature_pressure_[span]);
      for(std::size_t j=0;j<6;++j)
        for(int k=0;k<4;++k)g.row(stencil.first+j)+=stencil.weights[k][j]*derivative[k].transpose();
    }
    for(const auto& [stencil,box]:gates_){
      for(int axis=0;axis<2;++axis){
        double position=0.;
        for(int j=0;j<6;++j)position+=stencil.weights[0][j]*c(stencil.first+j,axis);
        const double inset=std::min(.12,.2*(box[2*axis+1]-box[2*axis]));
        const double error=position-std::clamp(position,box[2*axis]+inset,box[2*axis+1]-inset);
        total+=500.*error*error;
        for(int j=0;j<6;++j)g(stencil.first+j,axis)+=1000.*error*stencil.weights[0][j];
      }
    }
    gradient=Eigen::Map<const Vector>(g.data()+9,x.size());
    return total;
  }

  Phase phase(const Vector& x) const {
    const auto c=controls(x);
    std::array<std::vector<Quintic>,3> axes;
    for(int k=0;k<3;++k){
      std::vector<double> values(c.rows());
      for(int j=0;j<c.rows();++j)values[j]=c(j,k)/(k==2?yaw_scale:1.);
      axes[k]=hybrid_channel::bezier_spans(std::move(values),count_);
    }
    Phase motion;
    for(int j=0;j<count_;++j)motion.pieces.push_back({axes[0][j],axes[1][j],axes[2][j]});
    const double speed=std::min(r_.limits.speed,
                               r_.limits.cargo_center_speed>0.?r_.limits.cargo_center_speed:r_.limits.speed);
    motion.duration=1.05*length_/speed;
    motion.cruise_ramp_fraction=cruise_ramps[1];
    return motion;
  }

private:
  static constexpr double yaw_scale=4.;
  const Request& r_;
  const DistanceField& field_;
  double length_;
  int count_;
  double step_;
  Controls preferred_;
  std::vector<Stencil> basis_;
  std::vector<std::pair<Stencil,std::array<double,4>>> gates_;
  std::vector<Point> cargo_,replay_;
  double cargo_gap_,replay_gap_,cargo_weight_,replay_weight_;
  bool coupled_=false;
  std::vector<double> pressure_,curvature_pressure_;
  double mount_curvature(const std::array<Jet,4>& jet,std::array<Jet,4>& grad,double pressure) const {
    const double theta=jet[0].z()/yaw_scale,w=jet[1].z()/yaw_scale,alpha=jet[2].z()/yaw_scale;
    const double c=std::cos(theta),s=std::sin(theta);
    double cost=0.;
    for(const auto& body:r_.vehicles){
      const Eigen::Vector2d offset(c*body[0]-s*body[1],s*body[0]+c*body[1]);
      const Eigen::Vector2d normal(-offset.y(),offset.x());
      const Eigen::Vector2d v=jet[1].head<2>()+w*normal;
      const Eigen::Vector2d a=jet[2].head<2>()+alpha*normal-w*w*offset;
      const double vv=std::max(v.squaredNorm(),1.e-6),cube=vv*std::sqrt(vv);
      const double k=(v.x()*a.y()-v.y()*a.x())/cube;
      const double excess=std::abs(k)-.77/r_.limits.radius;
      if(excess<=0.)continue;
      const double weight=35.*pressure,scale=2.*weight*excess*std::copysign(1.,k);
      cost+=weight*excess*excess;
      const Eigen::Vector2d dv=scale*(Eigen::Vector2d(a.y(),-a.x())/cube-3.*k*v/vv);
      const Eigen::Vector2d da=scale*Eigen::Vector2d(-v.y(),v.x())/cube;
      grad[0].z()+=(dv.dot(-w*offset)+da.dot(-alpha*offset-w*w*normal))/yaw_scale;
      grad[1].head<2>()+=dv;
      grad[1].z()+=(dv.dot(normal)-2.*w*da.dot(offset))/yaw_scale;
      grad[2].head<2>()+=da;
      grad[2].z()+=da.dot(normal)/yaw_scale;
    }
    return cost;
  }

  static double greville(const std::vector<double>& knots,int j) {
    return (knots[j+1]+knots[j+2]+knots[j+3]+knots[j+4]+knots[j+5])/5.;
  }
  Controls controls(const Vector& x) const {
    Controls c=preferred_;
    Eigen::Map<Vector>(c.data()+9,x.size())=x;
    return c;
  }

  double sample_cost(const Jet& q,const Jet& velocity,Jet& position_grad,Jet& velocity_grad,double pressure) const {
    const double yaw=q.z()/yaw_scale,c=std::cos(yaw),s=std::sin(yaw);
    double value=0.;
    auto repel=[&](double rx,double ry,double ox,double oy,double gap,double weight){
      weight*=pressure;
      const auto distance=field_.sample(q.x()+rx+ox,q.y()+ry+oy);
      const double e=std::max(0.,gap-distance.x());
      const double dx=-2.*weight*e*distance.y(),dy=-2.*weight*e*distance.z();
      position_grad+=Jet(dx,dy,(-dx*ry+dy*rx)/yaw_scale);
      value+=weight*e*e;
    };
    for(const auto p:cargo_)repel(c*p.x-s*p.y,s*p.x+c*p.y,0.,0.,cargo_gap_,cargo_weight_);
    const double pad=r_.replay_cargo_padding;
    for(const auto p:replay_){
      const double rx=c*p.x-s*p.y,ry=s*p.x+c*p.y;
      for(double x:{-pad,pad})for(double y:{-pad,pad})repel(rx,ry,x,y,replay_gap_,replay_weight_);
    }
    for(const auto& body:r_.vehicles){
      const double rx=c*body[0]-s*body[1],ry=s*body[0]+c*body[1];
      repel(rx,ry,0.,0.,(coupled_?.075:.025)+.5*std::hypot(body[2],body[3]),coupled_?55.:12.);
      const double omega=velocity.z()/yaw_scale;
      const double vx=velocity.x()-omega*ry,vy=velocity.y()+omega*rx;
      const double speed=std::sqrt(vx*vx+vy*vy+1.e-10);
      const double excess=std::max(0.,speed-1.08)-std::max(0.,.78-speed);
      value+=2.5*excess*excess;
      const double dx=5.*excess*vx/speed,dy=5.*excess*vy/speed;
      velocity_grad+=Jet(dx,dy,(-dx*ry+dy*rx)/yaw_scale);
      position_grad.z()-=omega*(dx*rx+dy*ry)/yaw_scale;
    }
    const double speed=std::max(1.e-8,velocity.head<2>().norm());
    if(coupled_){
      // The transport objective pays for distance even at constant curvature.
      constexpr double length_weight=2.;
      value+=length_weight*speed;
      velocity_grad.head<2>()+=length_weight*velocity.head<2>()/speed;
    }
    value+=7.*(speed-1.)*(speed-1.);
    velocity_grad.head<2>()+=14.*(speed-1.)*velocity.head<2>()/speed;
    return value;
  }
};

// A limited-memory update keeps the fit linear in the number of spline controls.
void improve_fit(const CruiseFit& fit,Vector& state,int iterations,const Run& run) {
  struct Update {Vector step,gradient;double inverse;};
  std::vector<Update> history;
  Vector gradient,next_gradient;
  double cost=fit.objective(state,gradient);
  for(int i=0;i<iterations&&!run.stop();++i){
    if(!std::isfinite(cost) || gradient.lpNorm<Eigen::Infinity>()<1.e-5)return;
    auto direction=gradient;
    std::vector<double> alpha(history.size());
    for(std::size_t j=history.size();j-->0;){
      const auto& update=history[j];
      alpha[j]=update.inverse*update.step.dot(direction);
      direction-=alpha[j]*update.gradient;
    }
    if(!history.empty()){
      const auto& last=history.back();
      direction*=last.step.dot(last.gradient)/last.gradient.squaredNorm();
    }
    for(std::size_t j=0;j<history.size();++j){
      const auto& update=history[j];
      direction+=(alpha[j]-update.inverse*update.gradient.dot(direction))*update.step;
    }
    direction=-direction;
    const double slope=gradient.dot(direction);
    if(!(slope<0.))return;
    double width=history.empty()?std::min(1.,.35/direction.norm()):1.;
    Vector next;
    bool accepted=false;
    for(int tries=0;tries<18&&!run.stop();++tries){
      next=state+width*direction;
      const double candidate=fit.objective(next,next_gradient);
      if(std::isfinite(candidate) && candidate<=cost+1.e-4*width*slope){
        cost=candidate;
        accepted=true;
        break;
      }
      width*=.5;
    }
    if(!accepted)return;
    Vector step=next-state;
    Vector change=next_gradient-gradient;
    const double product=step.dot(change);
    if(product>1.e-10*step.norm()*change.norm()){
      if(history.size()==12)history.erase(history.begin());
      history.push_back({std::move(step),std::move(change),1./product});
    }
    state.swap(next);
    gradient.swap(next_gradient);
  }
}

} // namespace

// Each degree-five control belongs to up to six neighbouring sections. Moving
// it adjusts their shared position, yaw and derivatives in one map objective.
Phase fit_mtcg_sections(const Request& r,const std::vector<mtcg::Station>& guide,const Run& run) {
  Plan polyline;
  Phase spatial;
  for(std::size_t i=1;i<guide.size();++i){
    const auto& a=guide[i-1];const auto& b=guide[i];
    Piece piece;
    for(int j=0;j<=5;++j){
      const double u=j/5.;
      piece.x[j]=a.x+u*(b.x-a.x);piece.y[j]=a.y+u*(b.y-a.y);
      piece.yaw[j]=a.cargo_yaw+u*delta(a.cargo_yaw,b.cargo_yaw);
    }
    spatial.pieces.push_back(piece);
  }
  polyline.phases.push_back(std::move(spatial));
  StationPath path(polyline);
  if(path.poses.size()<2 || path.station.back()<1.e-5)return {};
  const DistanceField field(*r.grid,run);
  if(!field.ready())return {};
  const bool long_load=!r.cargo_polygon.empty();
  CruiseFit fit(r,field,path,long_load?1.65:.85,path.station.back()<120.,
                std::array<double,2>{guide.front().tangent,guide.back().tangent});
  auto state=fit.start();
  Phase phase;
  for(int pass=0;pass<9 && !run.stop();++pass){
    improve_fit(fit,state,long_load?100:190,run);
    phase=fit.phase(state);
    std::vector<std::pair<std::size_t,bool>> blocked;
    for(std::size_t j=0;j<phase.pieces.size() && !run.stop();++j){
      Phase local;
      local.pieces.push_back(phase.pieces[j]);
      const auto proof=run.geometry->sweep(local,run.end,run.cancel);
      if(!proof.executable)blocked.emplace_back(j,proof.reason=="ACKERMANN_CURVATURE");
    }
    if(blocked.empty())break;
    // Increase clearance pressure only on the broken edge and its shared
    // neighbours. Keep the current controls and the exact acceptance oracle.
    fit.focus(blocked);
  }
  return phase;
}

double refine_polygon_cruise(const Request& r,const Plan& plan,const Run& run,ActionCandidates& output) {
  if(run.stop() || !r.goal.constrain_reference_yaw)return 0.;
  for(std::size_t i=0;i<r.vehicles.size();++i)
    if(!r.start.constrain_heading[i] || !r.goal.constrain_heading[i] ||
       std::abs(delta(r.start.heading[0],r.start.heading[i]))>1.e-8 ||
       std::abs(delta(r.goal.heading[0],r.goal.heading[i]))>1.e-8)return 0.;
  StationPath path(plan);
  if(path.poses.size()<3 || path.station.back()<2.*r.limits.radius)return 0.;
  const auto& a=r.start.reference;
  const auto& b=r.goal.reference;
  if((path.poses.front().head<2>()-Eigen::Vector2d(a.x,a.y)).norm()>1.e-7 ||
     (path.poses.back().head<2>()-Eigen::Vector2d(b.x,b.y)).norm()>1.e-7)return 0.;
  const DistanceField field(*r.grid,run);
  if(!field.ready())return 0.;
  double proof_seconds=0.;
  // Refine the discretization of this same fit if its exact geometry fails.
  // Short routes already use the finer station and perimeter grids.
  const bool compact=path.station.back()<120.;
  for(bool dense:{compact,true}){
    const CruiseFit fit(r,field,path,dense?1.6:1.8,dense);
    auto state=fit.start();
    for(int iterations:{36,80}){
      improve_fit(fit,state,iterations,run);
      if(run.stop())return proof_seconds;
      auto phase=fit.phase(state);
      const auto begin=Clock::now();
      bool accepted=false;
      if(fit_action_clock(r,phase,run)){
        polish_action_clock(r,phase,run);
        Plan candidate;
        append_motion(r,candidate,std::move(phase));
        accepted=output.submit(std::move(candidate),run,"ACTION_LATTICE_CONTINUOUS_A");
      }
      proof_seconds+=std::chrono::duration<double>(Clock::now()-begin).count();
      if(accepted)return proof_seconds;
    }
    if(dense)break;
  }
  return proof_seconds;
}

} // namespace fwis_hybrid_joint::search_detail
