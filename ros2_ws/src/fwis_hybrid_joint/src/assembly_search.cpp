#include "fwis_hybrid_joint/assembly_search.hpp"
#include "fwis_hybrid_joint/assembly_geometry.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <csignal>
#include <numeric>
#include <set>
#include <stdexcept>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <tuple>
#include <type_traits>
#include <unistd.h>

namespace fwis_hybrid_joint {
namespace {

using Assignment = AssemblyAssignment;
using Key = std::pair<std::size_t, std::size_t>;
using Duration = std::chrono::duration<double>;

constexpr double inf = std::numeric_limits<double>::infinity();

double elapsed(Clock::time_point start) { return Duration(Clock::now() - start).count(); }
Clock::time_point after(double seconds)
{
  return Clock::now() + std::chrono::duration_cast<Clock::duration>(Duration(seconds));
}

Boundary boundary(Pose2d pose)
{
  return {pose, {pose.yaw, 0., 0.}, true, {true, false, false}};
}

double curve_length(const Plan& plan)
{
  constexpr std::array<double, 8> nodes{
    .019855071751231884, .10166676129318664, .2372337950418355, .4082826787521751,
    .5917173212478248, .7627662049581645, .8983332387068134, .9801449282487681};
  constexpr std::array<double, 8> weights{
    .05061426814518835, .11119051722668724, .15685332293894366, .18134189168918088,
    .18134189168918088, .15685332293894366, .11119051722668724, .05061426814518835};
  double total=0.;
  for(const auto& phase:plan.phases){
    if(phase.kind!=Kind::Motion || phase.mode==Mode::S)continue;
    for(const auto& piece:phase.pieces){
      for(std::size_t n=0;n<nodes.size();++n){
        const double t=nodes[n];
        std::array<double,5> dx,dy;
        for(std::size_t k=0;k<dx.size();++k){
          dx[k]=5.*(piece.x[k+1]-piece.x[k]);
          dy[k]=5.*(piece.y[k+1]-piece.y[k]);
        }
        for(std::size_t count=dx.size();count>1;--count)
          for(std::size_t k=0;k<count-1;++k){
            dx[k]=(1.-t)*dx[k]+t*dx[k+1];
            dy[k]=(1.-t)*dy[k]+t*dy[k+1];
          }
        total+=weights[n]*std::hypot(dx[0],dy[0]);
      }
    }
  }
  return total;
}

std::string modes(const Plan& plan)
{
  std::string result;
  for(const auto& phase:plan.phases)
    if(phase.kind==Kind::Motion)result+=phase.mode==Mode::A?'A':phase.mode==Mode::S?'S':'O';
  return result;
}

enum class Operation { Docking, Graph, Generic };
struct Job {
  Key key;
  AssemblySearchEvidence evidence;
  std::optional<AssemblySearchPath> path;
};

// Ipopt's linear solver cannot run concurrently in one process. Each worker
// inherits the immutable map and returns only its trajectory and diagnostics.
class Worker {
public:
  template<class Work>
  Worker(Job identity,Request request,Work&& work)
    : job_(std::move(identity)),request_(std::move(request)),file_(std::tmpfile(),&std::fclose)
  {
    if(!file_)throw std::runtime_error("cannot create assembly worker buffer");
    const auto parent=getpid();
    const auto child=fork();
    if(child<0)throw std::runtime_error("cannot launch assembly worker");
    if(child==0){
      if(prctl(PR_SET_PDEATHSIG,SIGKILL)!=0 || getppid()!=parent || dup2(STDERR_FILENO,STDOUT_FILENO)<0)_exit(1);
      try {
        auto solved=work();
        transfer(solved,true);
        _exit(std::fflush(file_.get())==0?0:1);
      }catch(...){_exit(1);}
    }
    pid_=child;
  }

  Worker(Worker&& other) noexcept
    : job_(std::move(other.job_)),request_(std::move(other.request_)),file_(std::move(other.file_)),
      pid_(std::exchange(other.pid_,0)),status_(other.status_) {}
  ~Worker()
  {
    if(pid_>0){
      kill(pid_,SIGKILL);
      collect(0);
    }
  }

  bool ready() { return collect(WNOHANG); }
  Job get()
  {
    collect(0);
    if(WIFEXITED(status_) && WEXITSTATUS(status_)==0){
      if(std::fseek(file_.get(),0,SEEK_SET)!=0)throw std::runtime_error("cannot read assembly worker buffer");
      transfer(job_,false);
    }else{
      job_.evidence.status="native_assembly_error";
      job_.evidence.reason=WIFSIGNALED(status_)?"native_worker_signal_"+std::to_string(WTERMSIG(status_)):
                                               "native_worker_failed";
    }
    return std::move(job_);
  }

private:
  bool collect(int options)
  {
    if(pid_==0)return true;
    pid_t child;
    do { child=waitpid(pid_,&status_,options); } while(child<0 && errno==EINTR);
    if(child==0)return false;
    pid_=0;
    if(child<0)status_=1<<8;
    return true;
  }

  void bytes(void* data,std::size_t size,bool write)
  {
    if(!size)return;
    const auto n=write?std::fwrite(data,1,size,file_.get()):std::fread(data,1,size,file_.get());
    if(n!=size)throw std::runtime_error("incomplete assembly worker result");
  }

  template<class T> void value(T& data,bool write)
  {
    static_assert(std::is_trivially_copyable_v<T>);
    bytes(&data,sizeof(data),write);
  }
  void string(std::string& data,bool write)
  {
    auto size=data.size();
    value(size,write);
    if(size>1024*1024)throw std::runtime_error("invalid assembly worker text");
    if(!write)data.resize(size);
    bytes(data.data(),size,write);
  }
  template<class T> bool present(std::optional<T>& item,bool write)
  {
    bool active=item.has_value();
    value(active,write);
    if(active && !write)item.emplace();
    return active;
  }

  void transfer(Job& job,bool write)
  {
    auto& e=job.evidence;
    for(auto field:{&e.status,&e.reason,&e.modes})string(*field,write);
    for(auto field:{&e.wall_s,&e.worker_wall_s,&e.native_retime_s})value(*field,write);
    for(auto field:{&e.docking_timeout,&e.native_graph_path,&e.retimed_motion})value(*field,write);
    if(present(e.certificate,write)){
      auto& audit=*e.certificate;
      value(audit.executable,write);
      string(audit.reason,write);
      value(audit.phase,write);value(audit.vehicle,write);
      value(audit.u0,write);value(audit.u1,write);
    }
    if(!present(job.path,write))return;
    auto& path=*job.path;
    if(!write)path={e.vehicle_id,e.slot,request_,{},request_.start.reference,request_.goal.reference,0.,"native"};
    auto size=path.plan.phases.size();
    value(size,write);
    if(size>4096)throw std::runtime_error("invalid assembly worker plan size");
    if(!write)path.plan.phases.resize(size);
    for(auto& phase:path.plan.phases){
      value(phase.kind,write);value(phase.mode,write);value(phase.gear,write);value(phase.duration,write);
      value(phase.heading0,write);value(phase.heading1,write);value(phase.cruise_ramp_fraction,write);
      auto count=phase.pieces.size();
      value(count,write);
      if(count>4096)throw std::runtime_error("invalid assembly worker piece count");
      if(!write)phase.pieces.resize(count);
      for(auto& piece:phase.pieces)value(piece,write);
    }
  }

  Job job_;
  Request request_;
  std::unique_ptr<FILE,decltype(&std::fclose)> file_;
  pid_t pid_{};
  int status_{};
};

using Pending = std::map<Key,Worker>;
using Paths = std::vector<AssemblySearchPath>;
using Score = std::tuple<double,double,int,double>;
struct Candidate {
  AssemblySchedule schedule;
  Paths paths;
  Score score;
  Assignment nearest_slots;
  std::vector<double> nearest_lengths;
};

std::vector<Key> pairs(const Assignment& assignment)
{
  std::vector<Key> result;
  result.reserve(assignment.size());
  for(std::size_t i=0;i<assignment.size();++i)result.emplace_back(i,assignment[i]);
  return result;
}

bool finite_pose(Pose2d pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

std::optional<Assignment> hungarian_assignment(const AssemblyAssignmentCosts& costs)
{
  // Index zero is the temporary root of each alternating tree.
  const auto count = costs.size();
  std::vector<double> row_label(count+1), column_label(count+1);
  std::vector<std::size_t> matched_row(count+1), predecessor(count+1);
  for(std::size_t row=1; row<=count; ++row){
    matched_row[0]=row;
    std::vector<double> slack(count+1,inf);
    std::vector<bool> visited(count+1);
    std::size_t column=0;
    do {
      visited[column]=true;
      const auto current_row=matched_row[column];
      double change=inf;
      std::size_t next_column=0;
      for(std::size_t j=1; j<=count; ++j){
        if(visited[j])continue;
        if(const auto cost=costs[current_row-1][j-1]){
          const double reduced=*cost-row_label[current_row]-column_label[j];
          if(reduced<slack[j]){
            slack[j]=reduced;
            predecessor[j]=column;
          }
        }
        if(slack[j]<change){
          change=slack[j];
          next_column=j;
        }
      }
      if(!next_column)return {};
      for(std::size_t j=0; j<=count; ++j){
        if(visited[j]){
          row_label[matched_row[j]]+=change;
          column_label[j]-=change;
        }else slack[j]-=change;
      }
      column=next_column;
    }while(matched_row[column]!=0);
    do {
      const auto previous=predecessor[column];
      matched_row[column]=matched_row[previous];
      column=previous;
    }while(column!=0);
  }
  Assignment assignment(count);
  for(std::size_t j=1; j<=count; ++j)assignment[matched_row[j]-1]=j;
  return assignment;
}

class Search {
public:
  Search(const AssemblySearchRequest& request,Clock::time_point until,const Cancel& cancel)
    : request_(request), until_(until), cancel_(cancel),
      budget_(request.solve_budget_s),
      length_(request.chassis_length_m>0.?request.chassis_length_m:request.single.vehicles.front()[2]),
      resolution_(request.single.grid->resolution()),
      lazy_(!request.fixed && request.strategy==AssemblyStrategy::Lazy),
      distances_(request.ids.size(),std::vector<double>(request.ids.size())),
      nearest_slots_(request.ids.size()),nearest_lengths_(request.ids.size())
  {
    if (request.fixed) {
      assignments_={*request.fixed};
    } else {
      Assignment assignment(request.ids.size());
      std::iota(assignment.begin(),assignment.end(),1);
      do {
        assignments_.push_back(assignment);
      } while (!stopped() && std::next_permutation(assignment.begin(),assignment.end()));
    }
    for(const auto& a:assignments_)
      for(const auto& key:pairs(a))available_.insert(key);
    result_.strategy=request.strategy==AssemblyStrategy::SpatialST?request.strategy:
                     request.fixed?AssemblyStrategy::Full:request.strategy;
    result_.resolution=resolution_;
  }

  AssemblySearchResult run();

private:
  bool stopped() const { return Clock::now()>=until_ || (cancel_ && cancel_()); }
  Clock::time_point deadline(double seconds) const { return std::min(until_,after(seconds)); }
  std::size_t index(std::uint32_t id) const;
  Request path_request(Key key) const;
  Job solve_path(Key,double,Operation=Operation::Docking,
                 const std::vector<std::size_t>& reservations={}) const;
  Job guide_path(Key,const std::vector<std::size_t>& reservations={},
    std::optional<AssemblySearchPath>* coarse=nullptr,
    std::optional<AssemblySearchPath>* dock_alignment=nullptr) const;
  Worker launch(Key key,double budget,Operation op=Operation::Docking,
                std::vector<std::size_t> reservations={}) const;
  bool record(Job job,bool use=true);
  void batch(const std::vector<Key>&,double,Operation);
  void run_lazy();
  void run_full();
  void run_hungarian();
  void run_spatial();
  void match_spatial();
  bool try_graphs(std::vector<Key>);
  bool finish_paths(bool allow_guide);
  std::vector<Key> unresolved(bool require_timeout) const;
  void evaluate(bool allow_reserved=false);
  std::optional<std::vector<AssemblyScheduleCheck>> consider(const Assignment&,const Paths&);
  Paths paths_for(const std::vector<Key>&) const;
  void try_reserved(const Assignment&);
  std::map<Key,std::vector<std::size_t>> blocked() const;
  void repair_blocked();
  void probe_detour(Key,const std::vector<Key>&,Pending&);
  bool query(const std::vector<Key>&,Pending&,const std::vector<Assignment>* order=nullptr);
  void prefetch(Pending&,const std::vector<Assignment>&);
  double sum_distance(const Assignment&) const;
  double maximum_delay() const;
  void finalize();

  const AssemblySearchRequest& request_;
  Clock::time_point until_;
  const Cancel& cancel_;
  double budget_,length_,resolution_;
  bool lazy_, obstacle_seeded_{};
  AssemblyDistanceMatrix distances_;
  std::vector<Assignment> assignments_;
  std::set<Assignment> evaluated_;
  std::set<Key> available_,attempted_,graphs_,counted_;
  std::map<Key,AssemblySearchPath> tracks_;
  std::map<Key,bool> missing_;
  std::optional<Candidate> best_;
  Assignment nearest_slots_;
  std::vector<double> nearest_lengths_;
  AssemblySearchResult result_;
};

std::size_t Search::index(std::uint32_t id) const
{
  const auto found=std::find(request_.ids.begin(),request_.ids.end(),id);
  if(found==request_.ids.end())throw std::logic_error("assembly schedule references unknown vehicle");
  return static_cast<std::size_t>(found-request_.ids.begin());
}

Request Search::path_request(Key key) const
{
  auto copy=request_.single;
  copy.start=boundary(request_.starts[key.first]);
  copy.goal=boundary(request_.docks[key.second-1]);
  copy.goal.constrain_reference_yaw=request_.single.goal.constrain_reference_yaw;
  copy.goal.constrain_heading[0]=request_.single.goal.constrain_heading[0];
  return copy;
}

Job Search::solve_path(Key key,double budget,Operation operation,
                       const std::vector<std::size_t>& reservations) const
{
  const auto begin=Clock::now();
  auto input=path_request(key);
  AssemblySearchEvidence info;
  info.vehicle_id=request_.ids[key.first];
  info.slot=key.second;
  info.budget_s=budget;
  info.operation=operation==Operation::Docking?"docking":operation==Operation::Graph?"docking_graph":"solve";
  info.reserved_docks=reservations;
  try {
    if(!reservations.empty()){
      std::vector<Pose2d> parked;
      for(auto dock:reservations)parked.push_back(request_.docks[dock-1]);
      input.grid=parking_reservation_grid(input.grid,parked,request_.pair_shape,until_,cancel_);
      if(!input.grid)throw std::runtime_error("parking reservation grid unavailable");
    }
    const auto until=deadline(budget);
    auto solution=operation==Operation::Docking?solve_docking(input,until):
      operation==Operation::Graph?solve_docking_graph(input,until):solve(input,until,cancel_);
    info.wall_s=elapsed(begin);
    info.status=solution.status;
    info.reason=solution.reason;
    info.docking_timeout=operation==Operation::Docking && solution.status=="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
    info.native_graph_path=solution.reason=="CERTIFIED_REVERSE_DOCK_GUIDE";
    if(solution.plan && duration(*solution.plan)<=input.task_duration_cap){
      info.modes=modes(*solution.plan);
      info.certificate=certify(input,*solution.plan,deadline(5.),cancel_);
      if(info.certificate->executable){
        const auto tick=Clock::now();
        if(auto revised=retime_assembly_approach(input,*solution.plan,deadline(2.),cancel_)){
          solution.plan=std::move(revised);
          info.retimed_motion=true;
        }
        info.native_retime_s=elapsed(tick);
        info.worker_wall_s=elapsed(begin);
        return {key,std::move(info),AssemblySearchPath{request_.ids[key.first],key.second,std::move(input),
          std::move(*solution.plan),request_.starts[key.first],request_.docks[key.second-1],0.,"native"}};
      }
    }
  }catch(const std::exception& error){
    info.status="native_assembly_error";
    info.reason=error.what();
  }
  info.worker_wall_s=elapsed(begin);
  return {key,std::move(info),std::nullopt};
}

Job Search::guide_path(Key key,const std::vector<std::size_t>& reservations,
    std::optional<AssemblySearchPath>* coarse,std::optional<AssemblySearchPath>* dock_alignment) const
{
  auto input=path_request(key);
  AssemblySearchEvidence info;
  info.vehicle_id=request_.ids[key.first];
  info.slot=key.second;
  info.reserved_docks=reservations;
  info.operation="clearance_guide";
  if(!reservations.empty()){
    info.status="parking_reservation";
    std::vector<Pose2d> parked;
    for(auto dock:reservations)parked.push_back(request_.docks[dock-1]);
    input.grid=parking_reservation_grid(input.grid,parked,request_.pair_shape,until_,cancel_);
    if(!input.grid)return {key,std::move(info),std::nullopt};
  }
  const auto started=Clock::now();
  const bool refine=request_.approach_guide || request_.strategy==AssemblyStrategy::SpatialST;
  auto guided=guide_assembly_approach(input,deadline(refine?std::min(budget_,5.):budget_),cancel_,
    reservations.empty()?std::nullopt:std::optional{request_.pair_shape},refine,dock_alignment!=nullptr);
  info.wall_s=info.worker_wall_s=elapsed(started);
  info.status=guided.plan?"CERTIFIED":"NO_CERTIFIED_GUIDE";
  info.guided_candidates=std::move(guided.audits);
  if(!guided.plan)return {key,std::move(info),std::nullopt};
  info.certificate=info.guided_candidates.back();
  info.modes=modes(*guided.plan);
  const auto length=curve_length(*guided.plan);
  input.grid=request_.single.grid;
  AssemblySearchPath path{request_.ids[key.first],key.second,std::move(input),
    std::move(*guided.plan),request_.starts[key.first],request_.docks[key.second-1],length,"clearance_guide"};
  const auto save_variant=[&](std::optional<AssemblySearchPath>* out,std::optional<Plan>& alternative) {
      if(!out || !alternative)return;
      const auto length=curve_length(*alternative);
      *out=AssemblySearchPath{path.vehicle_id,path.slot,path.request,
        std::move(*alternative),path.start,path.dock,length,path.source};
    };
  save_variant(coarse,guided.coarse_plan);
  if(guided.dock_alignment_plan && duration(*guided.dock_alignment_plan)<duration(path.plan))
    save_variant(dock_alignment,guided.dock_alignment_plan);
  return {key,std::move(info),std::move(path)};
}

Worker Search::launch(Key key,double budget,Operation op,std::vector<std::size_t> reserved) const
{
  AssemblySearchEvidence info;
  info.vehicle_id=request_.ids[key.first];
  info.slot=key.second;
  info.budget_s=budget;
  info.operation=op==Operation::Docking?"docking":op==Operation::Graph?"docking_graph":"solve";
  info.reserved_docks=reserved;
  return Worker({key,std::move(info),std::nullopt},path_request(key),[this,key,budget,op,reserved=std::move(reserved)]{
    return solve_path(key,budget,op,reserved);
  });
}

bool Search::record(Job job,bool use)
{
  if(!job.evidence.operation.empty() && job.evidence.reserved_docks.empty())counted_.insert(job.key);
  bool accepted=use && job.path && duration(job.path->plan)<=request_.single.task_duration_cap;
  if(accepted && request_.strategy==AssemblyStrategy::SpatialST){
    const auto previous=tracks_.find(job.key);
    if(previous!=tracks_.end() && duration(previous->second.plan)<=duration(job.path->plan)+1.e-8)
      accepted=false;
  }
  if(accepted){
    job.path->length_m=curve_length(job.path->plan);
    job.evidence.length_m=job.path->length_m;
    tracks_.insert_or_assign(job.key,std::move(*job.path));
    if(lazy_ && job.evidence.native_graph_path)graphs_.insert(job.key);
  }
  if(job.evidence.operation=="docking" && job.evidence.reserved_docks.empty() && !job.evidence.prefetched)
    missing_[job.key]=job.evidence.docking_timeout;
  result_.evidence.push_back(std::move(job.evidence));
  return accepted;
}

void Search::batch(const std::vector<Key>& keys,double budget,Operation operation)
{
  constexpr std::size_t parallelism=6;
  for(std::size_t first=0;first<keys.size() && !stopped();first+=parallelism){
    std::vector<Worker> jobs;
    auto last=std::min(first+parallelism,keys.size());
    for(std::size_t i=first;i<last;++i)jobs.push_back(launch(keys[i],budget,operation));
    for(auto& job:jobs)record(job.get());
  }
}

std::vector<Key> Search::unresolved(bool require_timeout) const
{
  std::vector<Key> keys;
  for(const auto& item:missing_)
    if(!tracks_.count(item.first) && (!require_timeout || item.second))keys.push_back(item.first);
  return keys;
}

bool Search::try_graphs(std::vector<Key> keys)
{
  keys.erase(std::remove_if(keys.begin(),keys.end(),[&](Key key){
    return lazy_ && !graphs_.insert(key).second;
  }),keys.end());
  if(keys.empty())return false;
  const auto tick=Clock::now();
  batch(keys,std::min(budget_,3.2),Operation::Graph);
  const bool found=std::any_of(keys.begin(),keys.end(),[&](Key key){return tracks_.count(key);});
  if(found && !lazy_)evaluate();
  result_.stages["docking_graph_alternatives"]+=elapsed(tick);
  return found;
}

bool Search::finish_paths(bool allow_guide)
{
  const auto missing=unresolved(!allow_guide);
  std::vector<Key> generic;
  for(auto key:missing)
    if(missing_.at(key))generic.push_back(key);
  batch(generic,budget_,Operation::Generic);
  bool found=false;
  for(auto key:missing){
    if(stopped())break;
    if(allow_guide && !tracks_.count(key))record(guide_path(key));
    found|=tracks_.count(key)>0;
  }
  return found;
}

std::optional<std::vector<AssemblyScheduleCheck>> Search::consider(const Assignment& assignment,const Paths& paths)
{
  std::vector<AssemblySchedulePath> candidates;
  double extra=0.,total=0.;
  for(std::size_t i=0;i<paths.size();++i){
    const auto& path=paths[i];
    candidates.push_back({path.vehicle_id,{path.plan,path.start,0.,path.request.limits},path.length_m,
                          path.request.task_duration_cap});
    extra=std::max(extra,tracks_.at({i,assignment[i]}).length_m-nearest_lengths_[i]);
    total+=path.length_m;
  }
  ++result_.schedule_calls;
  evaluated_.insert(assignment);
  const auto started=Clock::now();
  const bool charge_start_wait=request_.strategy==AssemblyStrategy::SpatialST;
  auto result=schedule_assembly(candidates,request_.pair_shape,
    best_?std::get<0>(best_->score):inf,until_,cancel_,charge_start_wait);
  result_.stages["schedule_solver"]+=elapsed(started);
  if(!result.schedule)return std::move(result.rejected);
  const auto rounded=[](double value){return std::round(value*1.e9)/1.e9;};
  double idle=0.;
  if(charge_start_wait)
    for(const auto& timing:result.schedule->timing)idle+=timing.delay_s;
  Score score{rounded(result.schedule->duration_s+idle),rounded(charge_start_wait?idle:result.schedule->weighted_wait_s),
              static_cast<int>(extra/resolution_+1.e-7),total};
  if(!best_ || score<best_->score)
    best_=Candidate{std::move(*result.schedule),paths,score,nearest_slots_,nearest_lengths_};
  return {};
}

Paths Search::paths_for(const std::vector<Key>& keys) const
{
  Paths paths;
  paths.reserve(keys.size());
  for(const auto& key:keys)paths.push_back(tracks_.at(key));
  return paths;
}

void Search::evaluate(bool allow_reserved)
{
  const auto tick=Clock::now();
  std::fill(nearest_lengths_.begin(),nearest_lengths_.end(),inf);
  for(const auto& entry:tracks_){
    const auto [car,dock]=entry.first;
    if(entry.second.length_m<nearest_lengths_[car]){
      nearest_lengths_[car]=entry.second.length_m;
      nearest_slots_[car]=dock;
    }
  }
  std::vector<std::pair<int,Assignment>> ready;
  for(const auto& assignment:assignments_){
    const auto group=pairs(assignment);
    if(!std::all_of(group.begin(),group.end(),[&](Key key){return tracks_.count(key);}))continue;
    double extra=0.;
    for(auto key:group)extra=std::max(extra,tracks_.at(key).length_m-nearest_lengths_[key.first]);
    ready.emplace_back(static_cast<int>(extra/resolution_+1.e-7),assignment);
  }
  std::sort(ready.begin(),ready.end());
  std::optional<int> first_certified_band;
  for(auto begin=ready.begin();begin!=ready.end() && !stopped();){
    const int band=begin->first;
    if(!lazy_ && first_certified_band && band>*first_certified_band+static_cast<int>(length_/resolution_))break;
    bool success=false;
    std::vector<Assignment> rejected;
    auto end=std::find_if(begin,ready.end(),[&](const auto& item){return item.first!=band;});
    for(auto i=begin;i!=end;++i){
      const auto& assignment=i->second;
      const auto keys=pairs(assignment);
      if(auto failed=consider(assignment,paths_for(keys))){
        rejected.push_back(assignment);
        result_.conflicts.push_back({assignment,std::move(*failed)});
      }else success=true;
    }
    if(allow_reserved && !best_)
      for(const auto& assignment:rejected)try_reserved(assignment);
    if(!first_certified_band && (success || (allow_reserved && best_)))first_certified_band=band;
    begin=end;
  }
  result_.stages["speed_coordination"]+=elapsed(tick);
}

void Search::try_reserved(const Assignment& assignment)
{
  const auto keys=pairs(assignment);
  const auto base=paths_for(keys);
  std::vector<std::optional<AssemblySearchPath>> alternatives(base.size());
  for(std::size_t i=0;i<base.size() && !stopped();++i){
    std::vector<std::size_t> reserved;
    for(std::size_t j=0;j<base.size();++j)
      if(i!=j)reserved.push_back(assignment[j]);
    auto guide=guide_path(keys[i],reserved);
    alternatives[i]=std::move(guide.path);
    record(std::move(guide),false);
    if(!alternatives[i])continue;
    for(unsigned mask=1u<<i;mask<(2u<<i);++mask){
      auto candidate=base;
      bool ready=true;
      for(std::size_t j=0;j<=i;++j){
        if(!(mask & (1u<<j)))continue;
        if(!alternatives[j]){ready=false;break;}
        candidate[j]=*alternatives[j];
      }
      if(ready)consider(assignment,candidate);
    }
  }
}

std::map<Key,std::vector<std::size_t>> Search::blocked() const
{
  std::vector<std::set<std::size_t>> reservations(request_.ids.size());
  for(const auto& conflict:best_->schedule.simultaneous_conflicts){
    const auto first=index(conflict.first), second=index(conflict.second);
    for(auto moving:{first,second}){
      const auto parked=moving==first?second:first;
      if(duration(best_->paths[parked].plan)<=conflict.proof.time_s &&
         conflict.proof.time_s<duration(best_->paths[moving].plan))
        for(std::size_t i=0;i<reservations.size();++i)
          if(i!=moving)reservations[moving].insert(best_->paths[i].slot);
    }
  }
  const auto near=best_->schedule.priority.front();
  const auto first=std::find_if(best_->schedule.timing.begin(),best_->schedule.timing.end(),
    [&](const auto& timing){return timing.vehicle_id==near;});
  if(first!=best_->schedule.timing.end() && first->delay_s>(lazy_?budget_:0.))
    for(std::size_t i=0;i<reservations.size();++i)
      if(request_.ids[i]!=near)reservations[i].insert(best_->paths[index(near)].slot);
  std::map<Key,std::vector<std::size_t>> result;
  for(std::size_t i=0;i<reservations.size();++i)
    if(!reservations[i].empty())
      result[{i,best_->paths[i].slot}]={reservations[i].begin(),reservations[i].end()};
  return result;
}

void Search::repair_blocked()
{
  const auto base=best_->paths;
  Assignment assignment;
  assignment.reserve(base.size());
  for(const auto& path:base)assignment.push_back(path.slot);
  Pending jobs;
  for(const auto& item:blocked())
    jobs.emplace(item.first,launch(item.first,.7*budget_,Operation::Docking,item.second));
  std::vector<std::optional<AssemblySearchPath>> alternatives(base.size());
  for(auto& item:jobs){
    auto solved=item.second.get();
    const auto i=item.first.first;
    if(solved.path){
      solved.path->length_m=curve_length(solved.path->plan);
      if(solved.path->length_m<=base[i].length_m+length_){
        solved.path->request.grid=request_.single.grid;
        alternatives[i]=std::move(solved.path);
      }
    }
    record(std::move(solved),false);
  }
  for(unsigned mask=1;mask<(1u<<base.size());++mask){
    auto candidate=base;
    bool ready=true;
    for(std::size_t i=0;i<base.size();++i){
      if(!(mask & (1u<<i)))continue;
      if(!alternatives[i]){ready=false;break;}
      candidate[i]=*alternatives[i];
    }
    if(ready)consider(assignment,candidate);
  }
}

double Search::sum_distance(const Assignment& assignment) const
{
  double total=0.;
  for(std::size_t i=0;i<assignment.size();++i)total+=distances_[i][assignment[i]-1];
  return total;
}

double Search::maximum_delay() const
{
  double delay=0.;
  for(const auto& timing:best_->schedule.timing)delay=std::max(delay,timing.delay_s);
  return delay;
}

void Search::prefetch(Pending& pending,const std::vector<Assignment>& order)
{
  if(tracks_.size()!=2 || !pending.empty())return;
  const auto critical=std::max_element(tracks_.begin(),tracks_.end(),[](const auto& a,const auto& b){
    if(duration(a.second.plan)!=duration(b.second.plan))return duration(a.second.plan)<duration(b.second.plan);
    return a.first>b.first;
  });
  const auto [car,dock]=critical->first;
  const auto other=critical==tracks_.begin()?std::next(critical):tracks_.begin();
  double alignment=0.;
  for(const auto& phase:critical->second.plan.phases)
    if(phase.mode==Mode::S)alignment+=phase.duration;
  if(alignment<=budget_ || duration(critical->second.plan)-duration(other->second.plan)<=budget_)return;
  for(auto a=std::next(order.begin());a!=order.end();++a){
    if(sum_distance(*a)>sum_distance(order.front())+length_)break;
    if(distances_[car][(*a)[car]-1]+resolution_>=distances_[car][dock-1])continue;
    for(auto key:pairs(*a))
      if(!attempted_.count(key))pending.emplace(key,launch(key,std::min(budget_,3.2)));
    break;
  }
}

bool Search::query(const std::vector<Key>& keys,Pending& prefetched,const std::vector<Assignment>* order)
{
  const auto tick=Clock::now();
  const bool first_wave=attempted_.empty();
  std::vector<Key> missing,retry;
  for(auto key:keys)
    if(attempted_.insert(key).second)missing.push_back(key);
  if(missing.empty())return false;
  constexpr std::size_t parallelism=6;
  auto move_job=[&](Key key){
    auto found=prefetched.find(key);
    if(found==prefetched.end())return launch(key,budget_);
    auto job=std::move(found->second);
    prefetched.erase(found);
    return job;
  };
  Pending active;
  auto remaining=missing.begin();
  while(remaining!=missing.end() || !active.empty()){
    while(active.size()<parallelism && remaining!=missing.end() && !stopped()){
      if(active.size()+prefetched.size()>=parallelism && !prefetched.count(*remaining))break;
      auto key=*remaining++;
      active.emplace(key,move_job(key));
    }
    if(active.empty())break;
    auto finished=std::find_if(active.begin(),active.end(),[](auto& item){
      return item.second.ready();
    });
    if(finished==active.end()){
      usleep(1000);
      continue;
    }
    auto solved=finished->second.get();
    active.erase(finished);
    if(solved.evidence.budget_s<budget_){
      solved.evidence.prefetched=true;
      if(!solved.path)retry.push_back(solved.key);
    }
    record(std::move(solved));
    if(first_wave && order && !active.empty() && !obstacle_seeded_)
      prefetch(prefetched,*order);
  }
  batch(retry,budget_,Operation::Docking);
  result_.stages["independent_paths"]+=elapsed(tick);
  return true;
}

void Search::probe_detour(Key critical,const std::vector<Key>& sides,Pending& prefetched)
{
  Pending graphs;
  for(auto key:sides)graphs.emplace(key,launch(key,std::min(budget_,1.5),Operation::Graph));
  const double previous=best_->schedule.duration_s;
  query({critical},prefetched);
  const auto route=tracks_.find(critical);
  const bool competitive=route!=tracks_.end() && duration(route->second.plan)<=previous+1e-9;
  for(auto& item:graphs){
    auto result=item.second.get();
    const bool useful=competitive && result.path && duration(result.path->plan)<=previous;
    record(std::move(result),useful);
  }
  if(!competitive)return;
  std::vector<Key> missing;
  for(auto key:sides)
    if(!tracks_.count(key))missing.push_back(key);
  query(missing,prefetched);
  evaluate();
  if((best_->schedule.duration_s>=previous-1e-9 || maximum_delay()>1.) && query(sides,prefetched))evaluate();
}

void Search::run_lazy()
{
  for(const auto& key:available_){
    const auto& a=request_.starts[key.first];
    const auto& b=request_.docks[key.second-1];
    distances_[key.first][key.second-1]=std::hypot(a.x-b.x,a.y-b.y);
  }
  auto order=assignments_;
  std::sort(order.begin(),order.end(),[&](const auto& a,const auto& b){
    return std::make_pair(sum_distance(a),a)<std::make_pair(sum_distance(b),b);
  });
  const auto start=Clock::now();
  const auto hint=coarse_dock_distances(*request_.single.grid,request_.starts,request_.docks,
                                        request_.single.vehicles.front()[3]/2.,until_,cancel_);
  if(hint && std::all_of(hint->begin(),hint->end(),[](const auto& row){
       return std::all_of(row.begin(),row.end(),[](double value){return std::isfinite(value);});
     })){
    const auto first=pairs(order.front());
    const auto euclidean=[&](Key key){return distances_[key.first][key.second-1];};
    const auto grid=[&](Key key){return (*hint)[key.first][key.second-1];};
    const auto euclidean_peak=*std::max_element(first.begin(),first.end(),[&](Key a,Key b){return euclidean(a)<euclidean(b);});
    const auto grid_peak=*std::max_element(first.begin(),first.end(),[&](Key a,Key b){return grid(a)<grid(b);});
    if(grid(grid_peak)>grid(euclidean_peak)+length_){
      const auto rank=[&](const Assignment& a){
        double max=0.,sum=0.;
        for(auto key:pairs(a)){max=std::max(max,grid(key));sum+=grid(key);}
        return std::make_tuple(max,sum,sum_distance(a));
      };
      const auto preferred=std::min_element(order.begin(),order.end(),[&](const auto& a,const auto& b){return rank(a)<rank(b);});
      if(preferred!=order.begin()){
        std::rotate(order.begin(),preferred,std::next(preferred));
        obstacle_seeded_=true;
      }
    }
  }
  result_.stages["obstacle_distance_hint"]=elapsed(start);
  Pending pending;
  for(const auto& assignment:order){
    if(stopped())break;
    const auto keys=pairs(assignment);
    const bool queried=query(keys,pending,&order);
    std::vector<Key> missing;
    for(auto key:unresolved(true))
      if(std::find(keys.begin(),keys.end(),key)!=keys.end())missing.push_back(key);
    const bool found=!best_ && try_graphs(std::move(missing));
    if(queried || found)evaluate();
    if(!best_)continue;
    if(maximum_delay()>1.){
      if(query({available_.begin(),available_.end()},pending))evaluate();
      break;
    }
    if(std::any_of(best_->schedule.timing.begin(),best_->schedule.timing.end(),
         [&](const auto& timing){return timing.added_motion_time_s>budget_;}))continue;
    if(obstacle_seeded_ && assignment==order.front())break;
    const auto critical_timing=std::max_element(best_->schedule.timing.begin(),best_->schedule.timing.end(),
      [&](const auto& a,const auto& b){
        const auto finish=[&](const auto& timing){
          return duration(best_->paths[index(timing.vehicle_id)].plan)+timing.delay_s+timing.added_motion_time_s;
        };
        return finish(a)<finish(b);
      });
    const auto critical=index(critical_timing->vehicle_id);
    const auto has_detour=[&](std::size_t i){
      const auto& path=best_->paths[i];
      double moving=0.;
      for(const auto& phase:path.plan.phases)
        if(phase.kind==Kind::Motion && phase.mode!=Mode::S)moving+=phase.duration;
      return (path.length_m-distances_[i][path.slot-1])*moving>budget_*path.length_m;
    };
    if(!graphs_.count({critical,best_->paths[critical].slot}) && has_detour(critical)){
      const auto rank=[&](const Assignment& a){
        double detours=0.;
        int changed_reusable=0;
        for(std::size_t i=0;i<a.size();++i){
          if(i==critical)continue;
          if(has_detour(i))detours+=distances_[i][a[i]-1];
          else changed_reusable+=a[i]!=best_->paths[i].slot;
        }
        return std::make_tuple(distances_[critical][a[critical]-1],detours,changed_reusable,sum_distance(a),a);
      };
      std::optional<Assignment> alternative;
      for(const auto& a:order)
        if(a[critical]!=best_->paths[critical].slot && (!alternative || rank(a)<rank(*alternative)))alternative=a;
      if(alternative){
        const auto incumbent=*best_;
        const auto alternatives=pairs(*alternative);
        const Key critical_key{critical,(*alternative)[critical]};
        std::vector<Key> sides;
        for(auto key:alternatives)
          if(key!=critical_key && !attempted_.count(key))sides.push_back(key);
        if(sides.size()==2)probe_detour(critical_key,sides,pending);
        else if(query(alternatives,pending))evaluate();
        if(maximum_delay()>1.)best_=incumbent;
      }
    }
    break;
  }
  const auto tick=Clock::now();
  for(auto& item:pending){
    auto result=item.second.get();
    result.evidence.prefetched=true;
    record(std::move(result),false);
  }
  result_.stages["independent_paths"]+=elapsed(tick);
}

void Search::run_full()
{
  Pending no_prefetch;
  query({available_.begin(),available_.end()},no_prefetch);
  evaluate();
}

// Each box encloses the whole padded vehicle over an interval of its
// independently certified clock. Comparing boxes without their timestamps
// finds paths which stay apart even if the vehicles travel at different rates.
struct SweepBox { double xmin, xmax, ymin, ymax; };
using Sweep = std::vector<SweepBox>;

Sweep spatial_sweep(const AssemblySearchPath& path,std::array<double,2> shape)
{
  Sweep boxes;
  const double radius=.5*std::hypot(shape[0],shape[1]);
  const auto add=[&](Pose2d p,double padding){
    const double c=std::abs(std::cos(p.yaw)), s=std::abs(std::sin(p.yaw));
    const double dx=.5*(c*shape[0]+s*shape[1])+padding;
    const double dy=.5*(s*shape[0]+c*shape[1])+padding;
    boxes.push_back({p.x-dx,p.x+dx,p.y-dy,p.y+dy});
  };
  add(path.start,0.);
  for(const auto& phase:path.plan.phases){
    const auto& limits=path.request.limits;
    double rate=0.;
    if(phase.kind==Kind::Motion){
      if(phase.mode==Mode::S)rate=radius*limits.spin_speed;
      else rate=limits.speed+(phase.mode==Mode::A?radius*limits.yaw_rate:0.);
    }
    const int steps=std::max(1,static_cast<int>(std::ceil(phase.duration*rate/(.25*shape[1]))));
    const double step=phase.duration/steps;
    for(int i=0;i<steps;++i)
      add(evaluate_phase(path.request,phase,(i+.5)*step).bodies[0].pose,.5*step*rate);
  }
  return boxes;
}

bool overlap(const Sweep& a,const Sweep& b)
{
  for(const auto& p:a)for(const auto& q:b)
    if(p.xmin<=q.xmax && q.xmin<=p.xmax && p.ymin<=q.ymax && q.ymin<=p.ymax)return true;
  return false;
}

void Search::run_spatial()
{
  const auto start=Clock::now();
  // Keep the best complete schedule while individual vehicle-to-mount
  // connections are refined. A quicker route can introduce a new crossing.
  for(const auto& key:available_){
    if(stopped())return;
    auto job=guide_path(key);
    if(job.path){
      auto& path=*job.path;
      if(auto retimed=retime_assembly_approach(path.request,path.plan,deadline(2.),cancel_))
        path.plan=std::move(*retimed);
    }
    record(std::move(job));
  }
  result_.stages["independent_paths"]+=elapsed(start);
  match_spatial();
  for(auto operation:{Operation::Graph,Operation::Docking}){
    if(stopped())return;
    std::vector<Key> useful;
    for(const auto& key:available_){
      const auto& a=request_.starts[key.first];
      const auto& b=request_.docks[key.second-1];
      const double lower=std::hypot(a.x-b.x,a.y-b.y)/request_.single.limits.speed;
      if(!best_ || lower<=std::get<0>(best_->score))useful.push_back(key);
    }
    const auto tick=Clock::now();
    batch(useful,std::min(budget_,operation==Operation::Graph?1.5:2.),operation);
    result_.stages["independent_paths"]+=elapsed(tick);
    match_spatial();
  }
  if(best_ || stopped())return;

  // Spend the remaining per-route budget only on edges that can complete a
  // matching; one hard parking bay must not block on every missing edge.
  std::vector<std::tuple<std::size_t,double,Assignment>> incomplete;
  for(const auto& assignment:assignments_){
    std::size_t missing=0;
    double critical=0.;
    for(auto key:pairs(assignment)){
      missing+=!tracks_.count(key);
      const auto& a=request_.starts[key.first];
      const auto& b=request_.docks[key.second-1];
      critical=std::max(critical,std::hypot(a.x-b.x,a.y-b.y));
    }
    if(missing)incomplete.emplace_back(missing,critical,assignment);
  }
  std::sort(incomplete.begin(),incomplete.end());
  std::set<Key> exhausted;
  for(const auto& entry:incomplete){
    const auto group=pairs(std::get<2>(entry));
    std::vector<Key> missing;
    for(auto key:group)if(!tracks_.count(key))missing.push_back(key);
    if(missing.empty() || std::any_of(missing.begin(),missing.end(),[&](Key k){return exhausted.count(k);}))continue;
    const auto tick=Clock::now();
    batch(missing,budget_,Operation::Docking);
    result_.stages["independent_paths"]+=elapsed(tick);
    for(auto key:missing)if(!tracks_.count(key))exhausted.insert(key);
    match_spatial();
    if(best_ || stopped())return;
  }
  if(!stopped())evaluate(true);
}

void Search::match_spatial()
{
  const auto start=Clock::now();
  // The assignment score uses the slowest vehicle first. A nearby vehicle
  // may take the farther mount when doing so shortens the critical approach.
  std::map<Key,Sweep> sweeps;
  std::map<std::pair<Key,Key>,bool> conflicts;
  for(const auto& [key,path]:tracks_)sweeps.emplace(key,spatial_sweep(path,request_.pair_shape));
  for(const auto& [key,path]:tracks_){
    const auto i=key.first;
    if(path.length_m<nearest_lengths_[i] || !nearest_slots_[i]){
      nearest_slots_[i]=key.second;
      nearest_lengths_[i]=path.length_m;
    }
  }
  using Choice=std::tuple<bool,double,std::size_t,double,Assignment>;
  std::vector<Choice> choices;
  for(const auto& assignment:assignments_){
    const auto keys=pairs(assignment);
    if(!std::all_of(keys.begin(),keys.end(),[&](Key k){return tracks_.count(k);}))continue;
    double critical=0., total=0.;
    std::size_t possible=0;
    for(std::size_t i=0;i<keys.size();++i){
      const auto& path=tracks_.at(keys[i]);
      critical=std::max(critical,duration(path.plan));
      total+=path.length_m;
      for(std::size_t j=0;j<i;++j){
        const auto [it,inserted]=conflicts.try_emplace({keys[j],keys[i]});
        if(inserted)it->second=overlap(sweeps.at(keys[j]),sweeps.at(keys[i]));
        possible+=it->second;
      }
    }
    choices.emplace_back(possible!=0,critical,possible,total,assignment);
  }
  std::sort(choices.begin(),choices.end());
  result_.stages["spatial_matching"]+=elapsed(start);
  for(const auto& [crosses,lower,possible,total,assignment]:choices){
    if(stopped() || (crosses && result_.spatial_conflict_pairs==0))break;
    std::optional<Candidate> crossing;
    if(best_ && !crosses && result_.spatial_conflict_pairs!=0){
      crossing=std::move(best_);
      best_.reset();
    }
    if(best_ && lower>std::get<0>(best_->score)+1e-9)continue;
    const auto previous=best_?std::optional<Score>{best_->score}:std::nullopt;
    if(auto rejected=consider(assignment,paths_for(pairs(assignment))))
      result_.conflicts.push_back({assignment,std::move(*rejected)});
    if(best_ && (!previous || best_->score<*previous))result_.spatial_conflict_pairs=possible;
    if(!best_ && crossing)best_=std::move(crossing);
  }
}

void Search::run_hungarian()
{
  Pending no_prefetch;
  query({available_.begin(),available_.end()},no_prefetch);
  const auto assign=[this]{
    const auto started=Clock::now();
    const auto count=request_.ids.size();
    AssemblyAssignmentCosts costs(count,std::vector<std::optional<double>>(count));
    for(const auto& [key,path]:tracks_)costs[key.first][key.second-1]=duration(path.plan);
    result_.static_cost_s=costs;
    result_.static_assignment=hungarian_assignment(costs);
    result_.stages["static_matching"]+=elapsed(started);
  };
  assign();
  if(!result_.static_assignment && !stopped()){
    const auto started=Clock::now();
    finish_paths(true);
    result_.stages["fallback_independent_paths"]=elapsed(started);
    assign();
  }
  if(result_.static_assignment){
    assignments_={*result_.static_assignment};
    evaluate();
  }
}

void Search::finalize()
{
  result_.dock_pair_queries=counted_.size();
  result_.distinct_assignments_evaluated=evaluated_.size();
  result_.assignment_policy=result_.strategy==AssemblyStrategy::SpatialST?
    (request_.fixed?"specified_spatial_st":"spatial_st_minimax"):request_.fixed?"specified":
    result_.strategy==AssemblyStrategy::Hungarian?"hungarian_nominal_time":
    obstacle_seeded_?"obstacle_guided_lazy":
    lazy_?"euclidean_lazy":"nearest_feasible_path_minimax";
  if(!best_){
    result_.status="failed";
    result_.reason=stopped()?"assembly_search_deadline":
      result_.strategy==AssemblyStrategy::Hungarian && !result_.static_assignment?"assembly_no_static_matching":
      result_.conflicts.empty()?"assembly_dock_assignment_unreachable":"assembly_schedule_conflict";
    return;
  }
  result_.status="passed";
  result_.reason="assembly_certified";
  result_.schedule=std::move(best_->schedule);
  result_.paths=std::move(best_->paths);
  result_.nearest_slots=best_->nearest_slots;
  result_.nearest_lengths=best_->nearest_lengths;
  for(const auto& timing:result_.schedule->timing)
    if(timing.retimed_phase)
      result_.paths[index(timing.vehicle_id)].plan.phases.at(*timing.retimed_phase).duration+=timing.added_motion_time_s;
}

AssemblySearchResult Search::run()
{
  const auto started=Clock::now();
  result_.stages["speed_coordination"]=0.;
  result_.stages["independent_paths"]=0.;
  result_.stages["schedule_solver"]=0.;
  if(result_.strategy==AssemblyStrategy::SpatialST){
    run_spatial();
    finalize();
    result_.wall_s=elapsed(started);
    return std::move(result_);
  }
  if(request_.approach_guide && request_.fixed){
    const auto tick=Clock::now();
    Paths coarse_paths, dock_paths;
    bool refined_any=false, aligned_any=false;
    for (const auto& key:available_) {
      if (stopped()) break;
      std::optional<AssemblySearchPath> coarse, dock_alignment;
      auto job=guide_path(key,{},&coarse,&dock_alignment);
      if (coarse) {
        refined_any=true;
        coarse_paths.push_back(std::move(*coarse));
      } else if (job.path) {
        coarse_paths.push_back(*job.path);
      }
      if(dock_alignment){
        aligned_any=true;
        dock_paths.push_back(std::move(*dock_alignment));
      }else if(job.path){
        dock_paths.push_back(*job.path);
      }
      record(std::move(job));
    }
    result_.stages["clearance_guide"]=elapsed(tick);
    evaluate();
    // A quicker individual curve may introduce a pairwise delay. Preserve
    // the coarse fixed-assignment option when its certified group is quicker.
    if (refined_any && coarse_paths.size()==request_.ids.size() && !stopped())
      consider(*request_.fixed,coarse_paths);
    if(aligned_any && dock_paths.size()==request_.ids.size() && !stopped())
      consider(*request_.fixed,dock_paths);
    if(best_){
      finalize();
      result_.wall_s=elapsed(started);
      return std::move(result_);
    }
  }
  if(result_.strategy==AssemblyStrategy::Hungarian){
    run_hungarian();
    finalize();
    result_.wall_s=elapsed(started);
    return std::move(result_);
  }
  if(lazy_)run_lazy();else run_full();
  std::stable_sort(result_.evidence.begin(),result_.evidence.end(),[](const auto& a,const auto& b){
    return std::tie(a.vehicle_id,a.slot)<std::tie(b.vehicle_id,b.slot);
  });
  const bool recover=!best_ && !stopped();
  if(recover){
    const auto tick=Clock::now();
    finish_paths(true);
    evaluate(true);
    result_.stages["fallback_paths_and_coordination"]=elapsed(tick);
  }
  if(best_ && !stopped()){
    auto missing=recover?std::vector<Key>{}:unresolved(true);
    const bool severe=std::any_of(best_->schedule.timing.begin(),best_->schedule.timing.end(),
      [&](const auto& t){return t.delay_s>std::max(budget_,duration(best_->paths[index(t.vehicle_id)].plan));});
    if(severe && try_graphs(missing) && lazy_)evaluate();
    const auto tick=Clock::now();
    repair_blocked();
    result_.stages["parked_dock_alternatives"]=elapsed(tick);
    if(maximum_delay()>budget_ && (lazy_ || !result_.stages.count("docking_graph_alternatives")))
      if(try_graphs(missing) && lazy_)evaluate();
    if(!missing.empty() && maximum_delay()>budget_ && !stopped()){
      const auto later=Clock::now();
      if(finish_paths(false))evaluate();
      result_.stages["long_wait_alternatives"]=elapsed(later);
    }
  }
  finalize();
  result_.wall_s=elapsed(started);
  return std::move(result_);
}
}  // namespace

AssemblySearchResult search_assembly(const AssemblySearchRequest& request,Clock::time_point deadline,
                                     const Cancel& cancel)
{
  auto ids=request.ids;
  std::sort(ids.begin(),ids.end());
  if(ids.size()<2 || ids.size()>max_assembly_vehicles || request.starts.size()!=ids.size() ||
     request.docks.size()!=ids.size() || !request.single.grid || request.single.vehicles.size()!=1 || request.single.cargo ||
     !request.single.cargo_polygon.empty() || request.ids!=ids || !ids.front() ||
     std::adjacent_find(ids.begin(),ids.end())!=ids.end() || !std::isfinite(request.solve_budget_s) ||
     request.solve_budget_s<=0. || !std::isfinite(request.single.task_duration_cap) ||
     request.single.task_duration_cap<=0. || !std::isfinite(request.single.limits.speed) ||
     request.single.limits.speed<=0. || !std::isfinite(request.chassis_length_m) || request.chassis_length_m<0. ||
     !std::all_of(request.starts.begin(),request.starts.end(),finite_pose) ||
     !std::all_of(request.docks.begin(),request.docks.end(),finite_pose) ||
     !std::all_of(request.pair_shape.begin(),request.pair_shape.end(),[](double v){return std::isfinite(v) && v>0.;}))
    throw std::invalid_argument("invalid assembly search inputs");
  if(request.fixed){
    if(request.strategy==AssemblyStrategy::Hungarian)
      throw std::invalid_argument("Hungarian assignment requires free dock selection");
    auto fixed=*request.fixed;
    std::sort(fixed.begin(),fixed.end());
    Assignment expected(ids.size());
    std::iota(expected.begin(),expected.end(),1);
    if(fixed!=expected)throw std::invalid_argument("assembly assignment must use every dock once");
  }
  return Search(request,deadline,cancel).run();
}

}  // namespace fwis_hybrid_joint
