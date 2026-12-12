#include "fwis_hybrid_joint_ros/inputs.hpp"
#include "fwis_hybrid_joint/assembly_geometry.hpp"
#include "fwis_hybrid_joint/single_planner.hpp"
#include "cargo_footprint_trace.hpp"
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <atomic>
#include <future>
#include "transport_solver_process.hpp"

namespace hybrid_ros
{
class Planner final : public Inputs
{
public:
  Planner()
  : Inputs("hybrid_joint_planner"), operator_confirmation(declare_parameter("operator_confirmation", false)),
    assembly_approach(declare_parameter("assembly_approach", false)),
    single_method(declare_parameter<std::string>("single_method", "aos"))
  {
    if (single_method != "aos" && single_method != "hybrid_astar_a") {
      throw std::invalid_argument("unknown single_method");
    }
    output = create_publisher<Envelope>(model_topic(), durable());
    if (operator_confirmation) {
      preview_output = create_publisher<Envelope>("/hybrid_joint/preview", durable());
      release_request = create_subscription<std_msgs::msg::UInt32>(
        "/hybrid_joint/release_preview", 10,
        [this](const std_msgs::msg::UInt32 & selection) {release_preview(selection.data);});
    }
    if (operator_confirmation || settings.multi) {
      operator_stop = create_subscription<std_msgs::msg::String>(
        "/hybrid_joint/cancel", 1,
        [this](const std_msgs::msg::String &) {
          if (operator_confirmation) {invalidate();}
          stop_cargo_trace();
        });
    }
    if (settings.multi) {
      state = create_publisher<std_msgs::msg::String>("/formation/optimizer_status", durable());
      progress = create_publisher<std_msgs::msg::String>(
        "/formation/uniform_progress", rclcpp::QoS(
          10).transient_local());
      job = create_publisher<std_msgs::msg::String>("/formation/job_state", durable());
      cargo_trace = create_publisher<visualization_msgs::msg::MarkerArray>(cargo_trace_topic, durable());
      reset_cargo_trace();
      interactive_endpoints = create_subscription<visualization_msgs::msg::MarkerArray>(
        "/formation/interactive_endpoints", durable(),
        [this](const visualization_msgs::msg::MarkerArray & endpoints) {
          // A retained RViz selection from before the plan is still valid.
          if (cargo_trace_stamp && !endpoints.markers.empty() &&
            ns(endpoints.markers.front().header.stamp) >= *cargo_trace_stamp)
          {
            reset_cargo_trace();
          }
        });
      rcl_jump_threshold_t rewind{};
      rewind.min_backward.nanoseconds = -1;
      // Clock callbacks can enter while the ROS clock's mutex is held.
      // The planner timer publishes the delete in its own callback.
      cargo_trace_rewind = get_clock()->create_jump_callback(
        nullptr, [this](const rcl_time_jump_t &) {cargo_trace_clock_reset.store(true);}, rewind);
    } else {
      state = create_publisher<std_msgs::msg::String>("/plan/status", durable());
      search = create_publisher<std_msgs::msg::String>("/plan/search_status", durable());
      single = create_publisher<Timed>("/plan/timed_trajectory", durable());
    }
    for (const auto id : settings.ids) {
      paths.push_back(
        create_publisher<nav_msgs::msg::Path>(
          settings.multi ? "/formation/path/vehicle_" +
          std::to_string(id) : "/plan/path", durable()));
    }
    timer = create_wall_timer(std::chrono::milliseconds(5), [this] {poll();});
  }
  ~Planner() {cancel.store(true);if (worker.valid()) {worker.wait();}}

private:
  struct Work {Context context;Specs specs;};
  struct Preview {Work request;hj::Plan plan;};
  const bool operator_confirmation;
  const bool assembly_approach;
  const std::string single_method;
  const std::string version = [] {
    const auto value = std::getenv("COPTRANS_TEST_VERSION");
    return value ? std::string(value) : std::string();
  }();
  const std::string baseline_solver = [] {
    const auto path = std::getenv("COPTRANS_BASELINE_SOLVER");
    return path ? std::string(path) : std::string();
  }();

  const char * backend() const
  {
    if (!settings.multi) {return "single_hybrid_joint_cpp";}
    if (version == "v3") {return "formation_pps_v3";}
    if (version == "v4") {return "formation_jmps_v4";}
    if (version == "v5") {return "formation_mtcg_v5";}
    return "formation_hybrid_joint_cpp";
  }
  std::optional<Preview> ready_preview;
  std::optional<Work> pending, current;
  std::atomic<bool> cancel{false};
  std::future<hj::Result> worker;
  bool obsolete{};
  rclcpp::Publisher<Envelope>::SharedPtr output, preview_output;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr release_request;
  rclcpp::Publisher<Timed>::SharedPtr single;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state, search, job, progress;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cargo_trace;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr interactive_endpoints;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr operator_stop;
  std::optional<int64_t> cargo_trace_stamp;
  bool cargo_trace_cancelled{};
  std::atomic<bool> cargo_trace_clock_reset{false};
  rclcpp::JumpHandler::SharedPtr cargo_trace_rewind;
  hj::Clock::time_point started, last_progress;
  std::vector<rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr> paths;
  rclcpp::TimerBase::SharedPtr timer;
  void single_status(const std::string & s) {state->publish(message(s));search->publish(message(s));}
  void formation_status(
    uint32_t id, const std::string & phase, const std::string & reason,
    double seconds = 0., const Json::Value & stages = Json::Value())
  {
    Json::Value j;
    j["backend"] = "hybrid_joint";
    j["plan_id"] = id;
    j["node_state"] = phase;
    j["model_schema"] = schema;
    j["solver_build"] = build_digest();
    j["legacy_fallback_used"] = false;
    j["speed_profile"] = settings.profile;
    j["reason"] = reason;
    j["wall_time_s"] = seconds;
    if (!stages.isNull()) {
      j["planning_stages"] = stages;
      j["terminal_alignment"] = stages["terminal_alignment"];
    }
    state->publish(message(json(j)));
  }
  void progress_message(
    uint32_t id, const char * stage, const std::string & reason = "",
    const hj::Result * result = nullptr)
  {
    if (!progress) {return;}
    const auto wall = hj::Clock::now();
    Json::Value j;
    j["plan_id"] = id;
    j["stage"] = stage;
    j["actual_backend"] = backend();
    j["model_schema"] = schema;
    j["solver_build"] = build_digest();
    j["legacy_fallback_used"] = false;
    j["speed_profile"] = settings.profile;
    j["reason"] = reason;
    j["wall_time_s"] = std::chrono::duration<double>(wall - started).count();
    j["budget_s"] = settings.budget;
    if (result) {
      Json::Value attempts(Json::arrayValue);
      for (const auto & attempt : result->attempts) {
        Json::Value item;
        item["proposal"] = attempt.proposal;
        item["status"] = attempt.status;
        item["wall_s"] = attempt.wall_s;
        attempts.append(std::move(item));
      }
      j["attempts"] = std::move(attempts);
    }
    progress->publish(message(json(j)));
    last_progress = wall;
  }
  void map_ready() override
  {
    if (!settings.multi) {
      single_status("map_ready " + std::to_string(grid->width()) + "x" + std::to_string(grid->height()));
      return;
    }
    Json::Value j;
    j["backend"] = "hybrid_joint";
    j["map_ready"] = true;
    j["map_frame_id"] = "map";
    job->publish(message(json(j)));
  }
  void reset_cargo_trace()
  {
    cargo_trace_stamp.reset();
    if (cargo_trace) {
      cargo_trace->publish(clear_cargo_trace());
    }
  }
  void stop_cargo_trace()
  {
    cargo_trace_cancelled = true;
    reset_cargo_trace();
  }
  void invalidate() override
  {
    cancel.store(true);
    obsolete = true;
    pending.reset();
    ready_preview.reset();
    if (operator_confirmation) {
      nav_msgs::msg::Path empty;
      empty.header.frame_id = "map";
      for (const auto & path : paths) {path->publish(empty);}
    }
    reset_cargo_trace();
  }
  void failure(uint32_t id, const std::string & reason) override
  {
    if (settings.multi) {
      formation_status(id, "FAILED", reason);
      progress_message(id, "failed", reason);
    } else {
      single_status("rejected id=" + std::to_string(id) + " reason=" + reason);
    }
  }
  void requested(Context c, Specs s) override
  {
    cargo_trace_cancelled = false;
    if (settings.multi) {formation_status(c.id, "SOLVING", "");} else {
      single_status("search_pending id=" + std::to_string(c.id));
    }
    pending = Work{std::move(c), std::move(s)};
    poll();
  }
  void release_preview(uint32_t id)
  {
    if (!ready_preview || ready_preview->request.context.id != id) {return;}
    auto selected = std::move(*ready_preview);
    ready_preview.reset();
    try {
      if (!request_ready()) {throw std::invalid_argument("native_clock_or_map_not_ready");}
      const auto publication = now().nanoseconds();
      const auto epoch = publication + std::llround(settings.lead * 1e9);
      auto envelope = encode(selected.request.context, selected.plan, epoch,
        std::chrono::duration_cast<std::chrono::nanoseconds>(hj::Clock::now().time_since_epoch()).count(),
        publication);
      display_samples(envelope, selected.request.context, selected.plan);
      envelope.trajectory.vehicles = std::move(selected.request.specs);
      output->publish(envelope);
      if (single) {publish_single_trajectory(envelope);}
    } catch (const std::exception & e) {failure(id, e.what());}
  }
  void publish_single_trajectory(const Envelope & envelope)
  {
    Timed trajectory;
    trajectory.header = envelope.header;
    trajectory.plan_id = envelope.plan_id;
    for (const auto & sample : envelope.trajectory.trajectories[0].points) {
      auto & point = trajectory.points.emplace_back();
      point.time_from_start = sample.time_from_start;
      point.center_pose = sample.center_pose;
      point.mode = sample.mode;
      point.v = sample.center_speed_mps;
    }
    single->publish(trajectory);
  }
  void publish(const hj::Result & r)
  {
    auto & c = current->context;
    if (!route_satisfied(c.gates, *r.plan, hj::Clock::now() + std::chrono::milliseconds(100))) {
      failure(c.id, "ordered_reference_gates");
      return;
    }
    const auto pack_start = hj::Clock::now();
    const auto publication_ros_ns = now().nanoseconds();
    const auto epoch = publication_ros_ns + std::llround(settings.lead * 1e9);
    auto envelope =
      encode(
      c, *r.plan, epoch,
      std::chrono::duration_cast<std::chrono::nanoseconds>(hj::Clock::now().time_since_epoch()).count(),
      publication_ros_ns);
    const auto encoded = hj::Clock::now();
    display_samples(envelope, c, *r.plan);
    envelope.trajectory.vehicles = current->specs;
    const auto publish_begin = hj::Clock::now();
    if (operator_confirmation) {
      ready_preview = Preview{*current, *r.plan};
      preview_output->publish(envelope);
    } else {
      output->publish(envelope);
    }
    const auto submitted = hj::Clock::now();
    Json::Value stages;
    stages["policy_status"] = r.status;
    stages["policy_reason"] = r.reason;
    stages["terminal_alignment"] = r.terminal_alignment;
    stages["first_certified_s"] = r.first_certified_s;
    if (r.status == "CERTIFIED_POLICY_COMPLIANT") {
      stages["first_policy_compliant_s"] = r.first_policy_compliant_s;
    }
    stages["seed_s"] = r.seed_seconds;
    stages["edit_s"] = r.edit_seconds;
    double build = 0., solve = 0., audit = 0.;
    for (const auto & attempt : r.attempts) {
      build += attempt.nlp_build_s;
      solve += attempt.nlp_solve_s;
      audit += attempt.certify_s;
    }
    stages["attempts"] = Json::UInt64(r.attempts.size());
    if (settings.multi) {
      Json::Value actions(Json::arrayValue);
      for (const auto & detail : r.trace) {
        if (detail.rfind("ACTION_", 0) == 0) actions.append(detail);
      }
      stages["action_search"] = std::move(actions);
    }
    stages["nlp_build_s"] = build;
    stages["nlp_solve_s"] = solve;
    stages["certify_s"] = audit;
    stages["encode_s"] = std::chrono::duration<double>(encoded - pack_start).count();
    stages["sample_s"] = std::chrono::duration<double>(publish_begin - encoded).count();
    stages["publish_call_s"] = std::chrono::duration<double>(submitted - publish_begin).count();
    for (size_t i = 0; i < paths.size(); ++i) {
      nav_msgs::msg::Path path;
      path.header = envelope.header;
      for (const auto & v:envelope.trajectory.trajectories[i].points) {
        auto & p = path.poses.emplace_back();
        p.header = path.header;
        p.pose.position.x = v.center_pose.x;
        p.pose.position.y = v.center_pose.y;
        p.pose.orientation.z = std::sin(.5 * v.center_pose.theta);
        p.pose.orientation.w = std::cos(.5 * v.center_pose.theta);
      }
      paths[i]->publish(path);
    }
    if (settings.multi) {
      if (!cargo_trace_cancelled && c.request.cargo) {
        try {
          cargo_trace->publish(cargo_trace_markers(envelope.trajectory.formation_poses,
            *c.request.cargo, c.request.cargo_polygon));
          cargo_trace_stamp = publication_ros_ns;
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "Could not display cargo footprint trace: %s", e.what());
        }
      }
      formation_status(c.id, "PUBLISHED", r.status, std::chrono::duration<double>(submitted - started).count(), stages);
      progress_message(c.id, r.status == "FEASIBLE_POLICY_DEGRADED" ? "policy_degraded" : "certified", r.reason);
      return;
    }
    if (!operator_confirmation) {publish_single_trajectory(envelope);}
    if (!assembly_approach) {stages["single_method"] = single_method;}
    single_status(
      "success id=" + std::to_string(
        c.id) + " source=hybrid_joint schema=" + schema + " solver_build=" + build_digest() + " legacy_fallback=false speed_profile=" +
      settings.profile + " stages=" + json(stages));
  }
  void poll()
  {
    if (cargo_trace_clock_reset.exchange(false)) {
      stop_cargo_trace();
    }
    if (worker.valid()) {
      if (worker.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        if (!obsolete && hj::Clock::now() - last_progress > std::chrono::milliseconds(250)) {
          progress_message(current->context.id, "solve");
        }
        return;
      }
      try {
        auto result = worker.get();
        if (!obsolete) {
          if (result.plan) {
            publish(result);
          } else if (settings.multi) {
            const auto reason = result.status + " " + result.reason;
            progress_message(current->context.id, "failed", reason, &result);
            const double wall_s = std::chrono::duration<double>(hj::Clock::now() - started).count();
            formation_status(current->context.id, "FAILED", reason, wall_s);
          } else {
            failure(current->context.id, result.status + " " + result.reason);
          }
        }
      } catch (const std::exception & e) {if (!obsolete) {failure(current->context.id, e.what());}}
      current.reset();
    }
    if (!pending) {return;}
    current = std::move(pending);
    pending.reset();
    obsolete = false;
    cancel.store(false);
    started = hj::Clock::now();
    progress_message(current->context.id, "solve");
    auto deadline = started +
      std::chrono::duration_cast<hj::Clock::duration>(std::chrono::duration<double>(settings.budget));
    worker = std::async(
      std::launch::async, [this, deadline] {
        const auto & context = current->context;
        hj::SolveOptions options;
        options.reference_seed = settings.reference_seed;
        options.reference_seed_yaw = settings.reference_seed_yaw;
        options.single_passage = !settings.multi && !assembly_approach;
        if (!context.gates.empty()) {
          options.accept_route = [&context](const hj::Plan & plan, hj::Clock::time_point until,
              const hj::Cancel & cancelled) {
              return route_satisfied(context.gates, plan, until, cancelled);
            };
        }
        if (!settings.multi && std::getenv("COPTRANS_PAPER_BATCH") &&
          std::getenv("COPTRANS_CONTROL_REFERENCE"))
        {
          return solve_transport_process(context, deadline, [this] {return cancel.load();}, options, {});
        }
        if (settings.multi && !version.empty()) {
          if ((version == "v3" || version == "v4") && baseline_solver.empty()) {
            throw std::runtime_error("missing pinned transport solver");
          }
          return solve_transport_process(context, deadline, [this] {return cancel.load();},
            options, baseline_solver);
        }
        if (!settings.multi && assembly_approach) {
          return hj::solve_assembly_approach(context.request, deadline, [this] {return cancel.load();}, options);
        }
        if (!settings.multi) {
          return hj::solve_single(context.request, deadline, [this] {return cancel.load();},
            single_method == "hybrid_astar_a");
        }
        return hj::solve(context.request, deadline, [this] {return cancel.load();}, options);
      });
  }
};
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hybrid_ros::Planner>());
  rclcpp::shutdown();
}
