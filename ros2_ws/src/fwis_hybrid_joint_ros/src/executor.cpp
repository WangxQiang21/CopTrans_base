#include "fwis_hybrid_joint_ros/inputs.hpp"
#include "transport_sync.hpp"
#include <fwis_v3_msgs/msg/hybrid_execution_permit.hpp>
#include <algorithm>
#include <cmath>
#include <future>
#include <atomic>
namespace hybrid_ros
{
using Permit = fwis_v3_msgs::msg::HybridExecutionPermit;
class Coordinator final : public Inputs
{
public:
  Coordinator()
  : Inputs("hybrid_joint_executor"),
    release_margin_ns(std::llround(declare_parameter("release_margin_s", .20)*1e9)),
    certificate_budget_s(declare_parameter("receiver_certificate_budget_s", .40)),
    transport_control(declare_parameter("transport_control", std::string("baseline"))),
    trackers(settings.ids.size()), early_admissions(settings.ids.size())
  {
    if(release_margin_ns <= 0 || release_margin_ns >= std::llround(settings.lead*1e9)) {
      throw std::invalid_argument("release margin must fit strictly inside the configured future start window");
    }
    if (!std::isfinite(certificate_budget_s) || certificate_budget_s <= 0.) {
      throw std::invalid_argument("receiver certificate budget must be finite and positive");
    }
    permits = create_publisher<Permit>(permit_topic, 1);
    if (transport_control != "baseline") {
      if (!settings.multi || (transport_control != "sec" && transport_control != "sccc")) {
        throw std::invalid_argument("SEC and SCCC require native formation transport");
      }
      if (settings.ids.size() > sccc::max_vehicles) {
        throw std::invalid_argument("too many vehicles for synchronized transport");
      }
      phase_pub = create_publisher<ControlPhase>("/hybrid_joint/control_phase", 1);
      sync_policy.coupling = transport_control == "sccc";
      sync_policy.kv = declare_parameter("sccc.kv", 0.);
      sync_policy.period = 1. / declare_parameter("sccc.frequency", 25.);
      sync_policy.state_timeout = declare_parameter("sccc.state_timeout", .20);
      sync_policy.max_skew = sync_policy.period;
      sync_policy.stable_time = declare_parameter("sccc.stable_time", .08);
      sync_policy.switch_timeout = declare_parameter("sccc.switch_timeout", .30);
      sync_policy.settle_time = declare_parameter("sccc.settle_time", .08);
      sync_policy.stop_speed = declare_parameter("sccc.stop_speed", .012);
      sync_policy.stop_yaw_rate = declare_parameter("sccc.stop_yaw_rate", .020);
      sync_policy.final_timeout = declare_parameter("sccc.final_stop_timeout", 1.50);
      sync_policy.position_limit = declare_parameter("sccc.position_limit", .10);
      sync_policy.heading_limit = declare_parameter("sccc.heading_limit", .10);
      sync_policy.pair_limit = declare_parameter("sccc.pair_limit", .10);
      sync_policy.validate();
    }
    result = create_publisher<std_msgs::msg::String>("/hybrid_joint/admission", durable());
    sub = create_subscription<Envelope>(model_topic(), durable(), [this](const Envelope & m) {receive(m);});
    for (size_t i = 0; i < settings.ids.size(); ++i) {
      feedback.push_back(
        create_subscription<std_msgs::msg::String>(
          "/robot" + std::to_string(settings.ids[i]) + "/controller_status", 30,
          [this, i](const std_msgs::msg::String & m) {status(i, m.data);}));
    }
    cancel_sub =
      create_subscription<std_msgs::msg::String>(
      "/hybrid_joint/cancel", 1,
      [this](const std_msgs::msg::String &) {stop("external_stop");expected.reset();});
    timer = create_wall_timer(std::chrono::milliseconds(20), [this] {tick();});
  }

private:
  const int64_t release_margin_ns;
  const double certificate_budget_s;
  const std::string transport_control;
  sccc::Policy sync_policy;
  std::optional<TransportSync> sync;
  rclcpp::Publisher<ControlPhase>::SharedPtr phase_pub;
  rclcpp::Publisher<Permit>::SharedPtr permits;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result;
  struct Proof {
    std::string hash;
    std::shared_ptr<std::atomic_bool> cancelled;
    std::future<hj::Audit> outcome;
  };
  std::vector<Proof> proofs;
  bool proven{};
  void collect_proofs() {
    for (auto it = proofs.begin(); it != proofs.end();) {
      if (it->outcome.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        ++it;
        continue;
      }
      const bool current = key && !ended && key->model_sha256 == it->hash && !it->cancelled->load();
      try {
        const auto audit = it->outcome.get();
        if (current && audit.executable) {
          proven = true;
          diagnostic("PRECHECK", "");
        } else if (current) {
          stop("receiver_certificate:" + audit.reason);
        }
      } catch (const std::exception & e) {
        if (current) stop(e.what());
      }
      it = proofs.erase(it);
    }
  }
  rclcpp::Subscription<Envelope>::SharedPtr sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cancel_sub;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> feedback;
  rclcpp::TimerBase::SharedPtr timer;
  std::optional<Context> expected;
  std::optional<Envelope> early;
  std::optional<Permit> key;
  struct TrackerState {
    bool accepted{}, complete{};
    hj::Clock::time_point fresh{};
    double source_stamp{};
  };
  std::vector<TrackerState> trackers;
  std::vector<std::string> early_admissions;
  bool enabled{}, ended{}, awaiting_clock{};
  hj::Clock::time_point began;
  int64_t last_ros{}, publication_steady_ns{}, publication_ros_ns{}, receipt_ros_ns{};
  void diagnostic(const std::string & phase, const std::string & reason)
  {
    Json::Value j;
    j["phase"] = phase;
    j["reason"] = reason;
    j["plan_id"] = key ? key->plan_id : (expected ? expected->id : 0);
    j["model_sha256"] = key ? key->model_sha256 : "";
    if (key) {
      j["start_ns"] = Json::Int64(ns(key->start));
      j["certificate_complete"] = proven;
      j["publication_ros_ns"] = Json::Int64(publication_ros_ns);
      j["receipt_ros_ns"] = Json::Int64(receipt_ros_ns);
      j["coordinator_ros_ns"] = Json::Int64(now().nanoseconds());
      j["accepted_ids"] = Json::Value(Json::arrayValue);
      j["transport_control"] = transport_control;
      j["tracker_age_s"] = Json::Value(Json::arrayValue);
      const auto stamp = now().seconds();
      for (size_t i = 0; i < trackers.size(); ++i) {
        const auto & tracker = trackers[i];
        if (tracker.accepted) j["accepted_ids"].append(settings.ids[i]);
        j["tracker_age_s"].append(tracker.source_stamp > 0 ?
          Json::Value(stamp - tracker.source_stamp) : Json::Value{});
      }
    }
    if (key && phase == "AUTHORIZED") {
      const auto current = hj::Clock::now();
      j["admission_wall_s"] = std::chrono::duration<double>(current - began).count();
      const auto released =
        std::chrono::duration_cast<std::chrono::nanoseconds>(current.time_since_epoch()).count();
      if (publication_steady_ns > 0 && released >= publication_steady_ns) {
        j["delivery_and_admission_wall_s"] = (released - publication_steady_ns) * 1e-9;
      }
    }
    result->publish(message(json(j)));
  }
  void publish(bool allow)
  {
    if (!key) {return;}
    key->stamp = now();
    key->enabled = allow;
    permits->publish(*key);
  }
  void stop(const std::string & reason)
  {
    for (auto & work : proofs) work.cancelled->store(true);
    if (key && !ended) {
      publish(false);
      ended = true;
      diagnostic("STOPPED", reason);
    }
    enabled = false;
  }
  void invalidate()override
  {
    stop("request_or_map_replaced");
    key.reset();
    expected.reset();
    std::fill(early_admissions.begin(), early_admissions.end(), std::string{});
    sync.reset();
  }
  void failure(uint32_t id, const std::string & reason) override {
    if (key) {
      stop(reason);
    } else {
      Json::Value j;
      j["phase"] = "STOPPED";
      j["plan_id"] = id;
      j["reason"] = reason;
      result->publish(message(json(j)));
    }
  }
  void requested(Context c, Specs)override
  {
    expected = std::move(c);
    diagnostic("REGISTERED", "");
    if (early) {auto e = std::move(*early);early.reset();if (e.plan_id == expected->id) {receive(e);}}
  }
  void receive(const Envelope & m)
  {
    if (!expected) {early = m;return;}
    if (key) {
      if (m.plan_id != key->plan_id || key->model_sha256 != m.model_sha256 ||
        digest(m.model_json) != m.model_sha256 || ns(key->start) != ns(m.header.stamp))
      {
        stop("model_changed");
      }
      return;
    }
    started(m);
    try {
      auto decoded = decode(m, grid, &*expected);
      auto plan = std::make_shared<const hj::Plan>(std::move(decoded.plan));
      const auto model = parse(m.model_json);
      publication_steady_ns = model["publication_steady_ns"].asInt64();
      publication_ros_ns = model["publication_ros_ns"].asInt64();
      const auto epoch = ns(m.header.stamp);
      if (epoch <= receipt_ros_ns || epoch - publication_ros_ns != std::llround(settings.lead * 1e9))
      {
        throw std::invalid_argument("invalid future epoch");
      }
      // DDS delivers /clock and the model independently. Wait in the stopped
      // state for this node's clock sample instead of rejecting a valid epoch.
      awaiting_clock = publication_ros_ns > receipt_ros_ns + 100000000;
      if (awaiting_clock) diagnostic("WAIT_CLOCK", "publication_clock_ahead");
      // Recompute the safety proof using the locally observed map, request and limits.
      const double remaining_s = (epoch - now().nanoseconds() - release_margin_ns) * 1e-9;
      const auto proof_window = std::chrono::duration<double>(
        std::clamp(remaining_s, 0., certificate_budget_s));
      const auto deadline = hj::Clock::now() +
        std::chrono::duration_cast<hj::Clock::duration>(proof_window);
      collect_proofs();
      if (proofs.size() >= 2) throw std::runtime_error("previous_certificate_cancellation_pending");
      auto cancelled = std::make_shared<std::atomic_bool>(false);
      if (phase_pub) {
        auto policy = sync_policy;
        const auto & limits = decoded.context.request.limits;
        policy.speed = limits.speed;
        policy.acceleration = limits.acceleration;
        policy.yaw_rate = std::max(limits.yaw_rate, limits.spin_speed);
        policy.yaw_acceleration = std::min(limits.yaw_acceleration, limits.spin_acceleration);
        policy.wheelbase = limits.wheelbase;
        policy.track = limits.track;
        policy.wheel_speed = limits.wheel_speed;
        sync.emplace(decoded.context, plan, epoch * 1e-9, policy);
      }
      auto proof = std::async(std::launch::async,
        [context=*expected, plan=std::move(plan), cancelled, deadline] {
          const auto cancel = [cancelled] {return cancelled->load();};
          if (!route_satisfied(context.gates, *plan, deadline, cancel)) {
            return hj::Audit{false, "ordered_reference_gates"};
          }
          return hj::certify(context.request, *plan, deadline, cancel);
        });
      proofs.push_back({m.model_sha256, std::move(cancelled), std::move(proof)});
      for (size_t i = 0; i < early_admissions.size(); ++i) {
        if (!early_admissions[i].empty()) {
          status(i, early_admissions[i]);
        }
      }
    } catch (const std::exception & e) {stop(e.what());}
  }
  void started(const Envelope & m)
  {
    key.emplace();
    key->plan_id = m.plan_id;
    key->model_sha256 = m.model_sha256;
    key->start = m.header.stamp;
    publication_ros_ns = publication_steady_ns = 0;
    receipt_ros_ns = now().nanoseconds();
    awaiting_clock = false;
    proven = false;
    enabled = false;
    ended = false;
    std::fill(trackers.begin(), trackers.end(), TrackerState{});
    began = hj::Clock::now();
    last_ros = now().nanoseconds();
  }
  void status(size_t i, const std::string & text)
  {
    try {
      if (!key) {
        if (expected) {
          auto row = parse(text);
          if (row["plan_id"].asUInt() == expected->id && row["kind"] == "admission") {
            early_admissions[i] = text;
          }
        }
        return;
      }
      if (ended) {return;}
      auto row = parse(text);
      if (row["plan_id"].asUInt() != key->plan_id || row["trajectory_stamp_ns"].asInt64() != ns(key->start)) {
        return;
      }
      if (row["model_sha256"] != key->model_sha256) {stop("tracker_model_mismatch");return;}
      auto & tracker = trackers[i];
      auto phase = row["phase"].asString();
      if (phase == "STOPPED" || phase == "REJECTED" || phase == "STALE_TRAJECTORY") {
        stop("tracker_" + phase);
        return;
      }
      if (row["kind"] == "admission") {
        if ((row["result"] != "PASS" && row["result"] != "WARN") ||
          (phase != "WAIT_START" && phase != "TRACKING")) {stop("preflight_rejected");return;}
        tracker.accepted = true;
      }
      if (row["kind"]=="execution" && phase=="WAIT_START" &&
          row["preflight_accepted"].isBool() && row["preflight_accepted"].asBool()) {
        // The enclosing ID, hash and epoch have already matched this request.
        // Only an active tracker with completed native preflight sets this bit.
        tracker.accepted = true;
      }
      if (phase == "COMPLETE") {tracker.complete = true;}
      if (sync) {sync->observe(i, row["sccc_state"]);}
      tracker.fresh = hj::Clock::now();
      tracker.source_stamp = row["stamp"].asDouble();
    } catch (const std::exception &) {stop("malformed_tracker_feedback");}
  }
  void tick()
  {
    collect_proofs();
    const auto stamp = now().nanoseconds();
    if (!key && early && stamp >= ns(early->header.stamp) - release_margin_ns) {
      const auto id = early->plan_id;
      early.reset();
      failure(id,"request_missing_at_model_epoch");
    }
    if (!key || ended) return;
    const auto wall = hj::Clock::now();
    if (stamp < last_ros) {stop("clock_rollback");return;} last_ros = stamp;
    if (enabled && !request_ready()) {stop("clock_not_advancing");return;}
    if (!enabled && stamp >= ns(key->start)-release_margin_ns) {
      stop("admission_deadline");
      return;
    }
    if (awaiting_clock) {
      if (publication_ros_ns > stamp + 100000000) {
        if (wall - began >= std::chrono::milliseconds(200)) stop("publication_clock_not_synchronized");
        return;
      }
      awaiting_clock = false;
    }
    for (const auto & tracker : trackers) {
      if (tracker.accepted && !tracker.complete &&
        (wall - tracker.fresh > std::chrono::milliseconds(200) ||
         stamp * 1e-9 - tracker.source_stamp > .2))
      {
        // While stationary before authorization, wait for a fresh sample.
        // After authorization any stale member immediately stops the whole group.
        if (enabled) stop("stale_tracker_feedback");
        return;
      }
    }
    if (!enabled) {
      if (!proven) return;
      if (!std::all_of(trackers.begin(), trackers.end(),
          [](const auto & tracker) {return tracker.accepted;})) {
        return;
      }
      enabled = true;
      diagnostic("AUTHORIZED", "");
    }
    if (std::all_of(trackers.begin(), trackers.end(),
        [](const auto & tracker) {return tracker.complete;})) {
      ended = true;
      publish(false);
      diagnostic("COMPLETE", "");
      return;
    }
    if (sync) {
      try {
        const auto frame = sync->step(stamp * 1e-9);
        if (frame && frame->state == sccc::State::Fault) {stop(std::string(frame->fault));return;}
        if (frame) {
          phase_pub->publish(sync->message(*frame, rclcpp::Time(stamp, RCL_ROS_TIME), key->start, key->model_sha256));
        } else if (stamp * 1e-9 > std::max(ns(key->start) * 1e-9, sync->last_step()) + sync_policy.state_timeout) {
          stop("sccc_snapshot_unavailable");
          return;
        }
      } catch (const std::exception & error) {stop(std::string("sccc_execution:") + error.what());return;}
    }
    publish(true);
  }
};
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hybrid_ros::Coordinator>());
  rclcpp::shutdown();
}
