#pragma once

#include <ament_index_cpp/get_package_prefix.hpp>
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <spawn.h>
#include <fcntl.h>
#include <sys/wait.h>
#include <thread>

extern char ** environ;

namespace hybrid_ros
{
inline hj::Result solve_transport_process(const Context & context, hj::Clock::time_point deadline,
  const hj::Cancel & cancel, const hj::SolveOptions & options, const std::string & baseline)
{
  namespace fs = std::filesystem;
  namespace clock = std::chrono;
  struct Files {
    fs::path directory;
    ~Files() {
      std::error_code ignored;
      fs::remove_all(directory, ignored);
    }
  };
  const auto & grid = *context.request.grid;
  const auto origin = grid.origin();
  auto request = contract(context);
  request["grid"] = Json::Value(Json::objectValue);
  auto & cells = request["grid"];
  cells["width"] = Json::UInt64(grid.width());
  cells["height"] = Json::UInt64(grid.height());
  cells["resolution"] = grid.resolution();
  cells["origin"].append(origin.x);
  cells["origin"].append(origin.y);
  cells["occupied_runs"] = Json::Value(Json::arrayValue);
  const auto total = grid.width() * grid.height();
  const auto occupied = [&](std::size_t i) {
    return i < total && grid.occupied(i % grid.width(), i / grid.width());
  };
  for (std::size_t i = 0; i < total;) {
    if (!occupied(i)) {
      ++i;
      continue;
    }
    const auto first = i++;
    while (occupied(i)) {++i;}
    auto & run = cells["occupied_runs"].append(Json::Value(Json::arrayValue));
    run.append(Json::UInt64(first));
    run.append(Json::UInt64(i - first));
  }
  for (const char * name : {"start", "goal"}) {
    auto & boundary = request[name];
    boundary["constrain_reference_yaw"] = boundary["reference_yaw_constrained"];
    boundary["constrain_heading"] = boundary["headings_constrained"];
  }
  Json::Value payload;
  payload["request"] = std::move(request);
  auto & solve_options = payload["options"];
  solve_options = Json::Value(Json::objectValue);
  if (!baseline.empty()) {
    payload["operation"] = "solve";
    if (!options.reference_seed.empty()) {
      for (const auto & point : options.reference_seed) {
        auto & row = solve_options["reference_seed"].append(Json::Value(Json::arrayValue));
        row.append(point.x);
        row.append(point.y);
      }
      for (const auto heading : options.reference_seed_yaw) {
        solve_options["reference_seed_yaw"].append(heading);
      }
    }
  }
  payload["budget_s"] = clock::duration<double>(deadline - hj::Clock::now()).count();
  if (cancel() || payload["budget_s"].asDouble() <= 0.) {
    throw std::runtime_error("transport_solver_budget_or_cancelled");
  }
  auto pattern = (fs::temp_directory_path() / "coptrans_transport_ros_XXXXXX").string();
  const auto directory = mkdtemp(pattern.data());
  if (!directory) {throw std::runtime_error("transport_solver_temporary_directory");}
  const Files files{directory};
  const auto input = (files.directory / "request.json").string();
  const auto output = (files.directory / "result.json").string();
  {
    std::ofstream stream(input);
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream << json(payload);
    stream.close();
  }
  auto entry = baseline.empty() ? (fs::path(ament_index_cpp::get_package_prefix("fwis_hybrid_joint")) /
    "lib/fwis_hybrid_joint/mtcg_plan").string() : baseline;
  char * arguments[] = {entry.data(), nullptr};

  posix_spawn_file_actions_t actions;
  posix_spawnattr_t attributes;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, input.c_str(), O_RDONLY, 0);
  posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, output.c_str(), O_WRONLY | O_CREAT, 0600);
  posix_spawnattr_init(&attributes);
  posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
  posix_spawnattr_setpgroup(&attributes, 0);
  pid_t child{};
  const int spawn_status = posix_spawn(&child, entry.c_str(), &actions, &attributes, arguments, environ);
  posix_spawnattr_destroy(&attributes);
  posix_spawn_file_actions_destroy(&actions);
  if (spawn_status) {throw std::runtime_error("transport_solver_launch_error_" + std::to_string(spawn_status));}

  int exit_status{};
  for (;;) {
    const auto state = waitpid(child, &exit_status, WNOHANG);
    if (state == child) {break;}
    if (state < 0 && errno != EINTR) {throw std::runtime_error("transport_solver_wait_error");}
    if (cancel() || hj::Clock::now() >= deadline) {
      kill(-child, SIGKILL);
      while (waitpid(child, &exit_status, 0) < 0 && errno == EINTR) {}
      throw std::runtime_error("transport_solver_budget_or_cancelled");
    }
    std::this_thread::sleep_for(clock::milliseconds(4));
  }
  if (!WIFEXITED(exit_status) || WEXITSTATUS(exit_status)) {
    throw std::runtime_error("transport_solver_subprocess_failed");
  }
  const std::ifstream result_file(output);
  const auto result = parse(std::string(std::istreambuf_iterator<char>(result_file.rdbuf()), {}));
  const auto & witness = baseline.empty() ? result["witness"] : result;
  hj::Result response;
  response.status = witness.get("status", result["status"]).asString();
  response.reason = witness.get("reason", result["reason"]).asString();
  if (witness["plan"].empty()) {
    return response;
  }

  // Reuse the production codec to validate phase syntax, then let the existing
  // executor independently certify the plan against its own live map/request.
  hj::Plan empty;
  auto envelope = encode(context, empty, 1);
  auto model = parse(envelope.model_json);
  model["numeric_contract"] = "bernstein5/unwrapped_yaw/dual_ramp/v3";
  auto & phases = model["phases"];
  for (const auto & source : witness["plan"]) {
    auto phase = source;
    const auto kind = source["kind"].asString();
    phase["kind"] = kind == "motion" ? 0 : kind == "prepare" ? 1 : 2;
    phase["mode"] = static_cast<int>(std::string("AOS").find(source["mode"].asString()));
    phase["pieces"].clear();
    for (const auto & piece : source["pieces"]) {
      Json::Value control;
      control["x"] = piece[0];
      control["y"] = piece[1];
      control["yaw"] = piece[2];
      phase["pieces"].append(control);
    }
    phases.append(std::move(phase));
  }
  envelope.model_json = json(model);
  envelope.model_sha256 = digest(envelope.model_json);
  auto plan = decode(envelope, context.request.grid, &context).plan;
  const auto proof = hj::certify(context.request, plan, deadline, cancel);
  if (!proof.executable) {
    response.status = "UNCERTIFIED_WITNESS";
    response.reason = proof.reason;
    return response;
  }
  response.plan = std::move(plan);
  response.terminal_alignment = witness.get("terminal_alignment", "not_requested").asString();
  response.first_certified_s = witness.get("first_certified_s", 0.).asDouble();
  for (const auto & item : witness["trace"]) {response.trace.push_back(item.asString());}
  if (baseline.empty()) {
    response.trace.push_back("ACTION_MTCG_V5_CERTIFIED");
    response.reason = "MTCG v5 P2";
  }
  return response;
}
}  // namespace hybrid_ros
