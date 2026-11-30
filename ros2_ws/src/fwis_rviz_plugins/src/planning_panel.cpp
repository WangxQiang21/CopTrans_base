#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <QApplication>
#include <QClipboard>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QFont>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QTimer>
#include <QToolTip>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/tool_manager.hpp>
#include <std_msgs/msg/string.hpp>

namespace fwis_rviz_plugins
{
namespace
{

QString phaseName(const QString & phase, int vehicle_count)
{
  if (phase == "waiting_start") {return QStringLiteral("选择编队起点");}
  if (phase == "waiting_positions") {return QStringLiteral("标注车位与起终点");}
  if (phase == "placing") {return QStringLiteral("同步 Gazebo 起点");}
  if (phase == "waiting_goal") {return QStringLiteral("选择编队终点");}
  if (phase == "assembly_planning") {return QStringLiteral("集结规划");}
  if (phase == "assembly_executing") {
    return vehicle_count == 3 ? QStringLiteral("三车驶向挂点") : QStringLiteral("车辆驶向挂点");
  }
  if (phase == "docking") {return QStringLiteral("核对挂点与停车反馈");}
  if (phase == "transport_planning") {return QStringLiteral("CTS 运输规划");}
  if (phase == "transport_executing") {return QStringLiteral("CTS 运输中");}
  if (phase == "terminal_alignment") {return QStringLiteral("终点车身对齐");}
  if (phase == "planning") {return QStringLiteral("规划中");}
  if (phase == "preview_ready") {return QStringLiteral("轨迹已就绪，等待确认");}
  if (phase == "goal_rejected") {return QStringLiteral("重新选择终点");}
  if (phase == "verification") {return QStringLiteral("验证轨迹模型");}
  if (phase == "arming") {
    return vehicle_count == 3 ? QStringLiteral("等待三车准入") : QStringLiteral("等待车辆准入");
  }
  if (phase == "running") {return vehicle_count == 1 ? QStringLiteral("单车执行中") : QStringLiteral("编队执行中");}
  if (phase == "finished") {return QStringLiteral("闭环完成");}
  if (phase == "failed") {return QStringLiteral("试验失败");}
  return QStringLiteral("等待仿真就绪");
}

QString stageName(const QString & stage)
{
  if (stage == "check_endpoints") {return QStringLiteral("核对起终点");}
  if (stage == "corridor_search") {return QStringLiteral("凸走廊引导搜索");}
  if (stage == "joint_search") {return QStringLiteral("A/O/S 联合搜索");}
  if (stage == "terminal_audit") {return QStringLiteral("终点候选独立认证");}
  if (stage == "common_timing") {return QStringLiteral("求解共同时间轴");}
  if (stage == "solve") {return QStringLiteral("C++ 联合优化");}
  if (stage == "certified") {return QStringLiteral("独立认证通过");}
  if (stage == "publication") {return QStringLiteral("校验轨迹信封");}
  return QStringLiteral("等待求解器");
}

}  // namespace

class PlanningPanel final : public rviz_common::Panel
{
public:
  explicit PlanningPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * layout = new QVBoxLayout(this);
    layout->setSpacing(9);
    auto * identity = new QHBoxLayout;
    experiment_label_ = new QLabel;
    experiment_label_->setTextFormat(Qt::PlainText);
    experiment_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    identity->addWidget(experiment_label_, 1);
    copy_id_ = new QPushButton(QStringLiteral("复制实验编号"));
    copy_id_->setFont(experiment_label_->font());
    copy_id_->setToolTip(QStringLiteral("将当前实验编号复制到剪贴板"));
    identity->addWidget(copy_id_);
    layout->addLayout(identity);
    connect(copy_id_, &QPushButton::clicked, this, [this]() {
      QApplication::clipboard()->setText(experiment_id_);
      QToolTip::showText(copy_id_->mapToGlobal(copy_id_->rect().bottomLeft()),
        QStringLiteral("已复制实验编号"), copy_id_);
    });
    title_ = makeLabel(layout);
    QFont title_font = title_->font();
    title_font.setBold(true);
    title_font.setPointSize(title_font.pointSize() + 3);
    title_->setFont(title_font);
    operator_controls_ = new QWidget(this);
    auto * controls = new QVBoxLayout(operator_controls_);
    controls->setContentsMargins(0, 0, 0, 0);
    controls->setSpacing(4);
    auto * vehicles = new QHBoxLayout;
    for (size_t i = 0; i < robot_starts_.size(); ++i) {
      const auto action = QStringLiteral("robot%1").arg(i + 1);
      robot_starts_[i] = addAction(vehicles, action, action, "rviz_default_plugins/SetInitialPose");
      robot_starts_[i]->setCheckable(true);
    }
    controls->addLayout(vehicles);
    auto * endpoints = new QHBoxLayout;
    cargo_start_ = addAction(endpoints, "cargo_start", QStringLiteral("货物起点"), "rviz_default_plugins/SetInitialPose");
    cargo_start_->setCheckable(true);
    goal_ = addAction(endpoints, "goal", QStringLiteral("设终点"), "rviz_default_plugins/SetGoal");
    controls->addLayout(endpoints);
    auto * motion = new QHBoxLayout;
    assemble_ = addAction(motion, "assemble", QStringLiteral("开始集结"));
    plan_ = addAction(motion, "plan", QStringLiteral("规划预览"));
    execute_ = addAction(motion, "execute", QStringLiteral("执行"));
    controls->addLayout(motion);
    auto * reset = new QHBoxLayout;
    restore_ = addAction(reset, "restore", QStringLiteral("恢复集结快照"));
    controls->addLayout(reset);
    layout->addWidget(operator_controls_);
    solving_ = makeLabel(layout);
    identity_ = makeLabel(layout);
    progress_ = makeLabel(layout);
    timing_ = makeLabel(layout);
    stage_times_ = makeLabel(layout);
    admission_ = makeLabel(layout);
    details_ = makeLabel(layout);
    layout->addStretch(1);
    setMinimumWidth(235);
    auto * timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() {render();});
    timer->start(85);
    render();
  }

  void onInitialize() override
  {
    const auto node = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    const auto qos = rclcpp::QoS(1).transient_local().reliable();
    operator_pub_ = node->create_publisher<std_msgs::msg::String>("/coptrans/operator/action", 10);
    execution_sub_ = node->create_subscription<std_msgs::msg::String>(
      "/formation/interactive_status", qos,
      [state = state_](std_msgs::msg::String::ConstSharedPtr message) {
        receive(*state, message->data, false);
      });
    solver_sub_ = node->create_subscription<std_msgs::msg::String>(
      "/formation/uniform_progress", qos,
      [state = state_](std_msgs::msg::String::ConstSharedPtr message) {
        receive(*state, message->data, true);
      });
  }

private:
  using WallClock = std::chrono::steady_clock;

  struct Telemetry
  {
    std::mutex mutex;
    QJsonObject solver_progress, execution;
    WallClock::time_point started{};
  };

  static QLabel * makeLabel(QVBoxLayout * layout)
  {
    auto * label = new QLabel;
    label->setTextFormat(Qt::PlainText);
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(label);
    return label;
  }

  QPushButton * addAction(QHBoxLayout * layout, QString action, QString caption, QString tool_class = {})
  {
    auto * button = new QPushButton(caption);
    layout->addWidget(button);
    connect(button, &QPushButton::clicked, this, [this, action, tool_class]() {
      if (!operator_pub_) {return;}
      std_msgs::msg::String command;
      command.data = action.toStdString();
      operator_pub_->publish(command);
      if (tool_class.isEmpty()) {return;}
      auto * manager = getDisplayContext()->getToolManager();
      for (int index = 0; index < manager->numTools(); ++index) {
        auto * tool = manager->getTool(index);
        if (tool->getClassId() == tool_class) {
          manager->setCurrentTool(tool);
          break;
        }
      }
    });
    return button;
  }

  void renderActions(const QJsonObject & state, int count, const QString & phase)
  {
    const bool workbench = state.value("workbench").toBool();
    operator_controls_->setVisible(workbench);
    if (!workbench) {return;}
    const auto actions = state.value("operator_actions").toArray();
    const auto active = state.value("active_pose").toString();
    const auto marked = state.value("vehicle_starts").toArray();
    const bool pose_selection = actions.contains(QStringLiteral("robot1"));
    for (size_t i = 0; i < robot_starts_.size(); ++i) {
      const auto action = QStringLiteral("robot%1").arg(i + 1);
      auto * button = robot_starts_[i];
      button->setVisible(static_cast<int>(i) < count && pose_selection);
      button->setText(marked.contains(static_cast<int>(i + 1)) ? action + QStringLiteral(" ✓") : action);
      button->setChecked(active == action);
      button->setEnabled(actions.contains(action));
    }
    cargo_start_->setVisible(count == 3 && pose_selection);
    cargo_start_->setChecked(active == "cargo_start");
    cargo_start_->setText(state.value("cargo_selected").toBool() ?
      QStringLiteral("货物起点 ✓") : QStringLiteral("货物起点"));
    cargo_start_->setEnabled(actions.contains(QStringLiteral("cargo_start")));
    goal_->setVisible(pose_selection || actions.contains(QStringLiteral("goal")));
    goal_->setText(state.value("goal_selected").toBool() ? QStringLiteral("设终点 ✓") : QStringLiteral("设终点"));
    goal_->setEnabled(actions.contains(QStringLiteral("goal")));
    assemble_->setVisible(count == 3 && pose_selection);
    assemble_->setEnabled(actions.contains(QStringLiteral("assemble")));
    plan_->setVisible(count == 1 || !pose_selection);
    plan_->setText(phase == "preview_ready" || phase == "finished" ? QStringLiteral("重新规划") : QStringLiteral("规划预览"));
    plan_->setEnabled(actions.contains(QStringLiteral("plan")));
    execute_->setVisible(!pose_selection);
    execute_->setEnabled(actions.contains(QStringLiteral("execute")));
    restore_->setVisible(state.value("coupled").toBool());
    restore_->setEnabled(actions.contains(QStringLiteral("restore")));
  }

  static void receive(Telemetry & state, const std::string & message, bool solver)
  {
    const auto document = QJsonDocument::fromJson(QByteArray::fromStdString(message));
    if (!document.isObject()) {return;}
    const auto payload = document.object();
    std::lock_guard<std::mutex> lock(state.mutex);
    if (solver) {
      state.solver_progress = payload;
    } else {
      if (payload.value("solver_outcome").toString() == "running" &&
        state.execution.value("solver_outcome").toString() != "running")
      {
        state.started = WallClock::now();
      }
      state.execution = payload;
    }
  }

  void render()
  {
    QJsonObject state, progress;
    WallClock::time_point started;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state = state_->execution;
      progress = state_->solver_progress;
      started = state_->started;
    }
    const auto phase = state.value("phase").toString();
    const auto outcome = state.value("solver_outcome").toString();
    experiment_id_ = state.value("experiment_id").toString();
    experiment_label_->setText(experiment_id_.isEmpty() ? QStringLiteral("实验编号 —") :
      QStringLiteral("实验编号\n%1").arg(experiment_id_));
    copy_id_->setEnabled(!experiment_id_.isEmpty());
    if (progress.value("plan_id") != state.value("plan_id")) {progress = {};}
    const int count = state.value("vehicle_count").toInt(3);
    renderActions(state, count, phase);
    title_->setText(phaseName(phase, count));
    title_->setStyleSheet(phase == "failed" ? "color: #c94f41;" :
      (phase == "finished" ? "color: #25825c;" : ""));

    QString solver = QStringLiteral("待开始");
    if (outcome == "success") {solver = QStringLiteral("已认证");}
    if (outcome == "degraded") {solver = QStringLiteral("已认证 · 模式偏好降级");}
    if (outcome == "failed") {solver = QStringLiteral("失败");}
    if (outcome == "running") {
      solver = phase == "assembly_planning" ? QStringLiteral("分配挂点与协调避碰") :
        stageName(progress.value("stage").toString());
    }
    solving_->setText(QStringLiteral("求解  %1").arg(solver));

    const bool workbench = state.value("workbench").toBool();
    const auto backend = progress.value("actual_backend").toString(state.value("configured_planner").toString());
    identity_->setVisible(!backend.isEmpty());
    if (workbench) {
      const auto build = state.value("solver_build").toString().left(10);
      const auto tracker = state.value("configured_tracker").toString();
      const auto profile = state.value("configured_speed_profile").toString();
      identity_->setText(QStringLiteral("%1\n跟踪器 %2 · %3%4").arg(backend, tracker, profile,
        build.isEmpty() ? QString{} : QStringLiteral(" · 构建 %1").arg(build)));
    } else if (!backend.isEmpty()) {
      auto label = QStringLiteral("%1 · %2\n%3 · 构建 %4")
        .arg(backend, progress.value("speed_profile").toString(),
             progress.value("model_schema").toString(), progress.value("solver_build").toString().left(10));
      const auto fallback = progress.value("legacy_fallback_used");
      if (fallback.isBool()) {
        label += fallback.toBool() ? QStringLiteral("\n已回退至旧算法") : QStringLiteral("\n未回退");
      }
      identity_->setText(label);
    }
    const auto expanded = progress.value("expansions");
    progress_->setVisible(expanded.isDouble());
    if (expanded.isDouble()) {
      progress_->setText(QStringLiteral("已扩展 %1 / %2 · 候选 %3\n终点审计 %4 次")
        .arg(expanded.toInt()).arg(progress.value("expansion_budget").toInt())
        .arg(progress.value("candidates").toInt())
        .arg(progress.value("terminal_audits").toInt()));
    }
    double elapsed = state.value("solver_elapsed_s").toDouble(-1.0);
    if (outcome == "running" && started != WallClock::time_point{}) {
      elapsed = std::chrono::duration<double>(WallClock::now() - started).count();
    }
    timing_->setText(elapsed >= 0.0 ? QStringLiteral("求解耗时  %1 s").arg(elapsed, 0, 'f', 3) :
      QStringLiteral("求解耗时  —"));
    const auto assembly_elapsed = state.value("assembly_elapsed_s");
    const auto transport_elapsed = state.value("transport_elapsed_s");
    QStringList durations;
    if (assembly_elapsed.isDouble()) {
      durations << QStringLiteral("集结 %1 s").arg(assembly_elapsed.toDouble(), 0, 'f', 2);
    }
    if (transport_elapsed.isDouble()) {
      durations << QStringLiteral("运输 %1 s").arg(transport_elapsed.toDouble(), 0, 'f', 2);
    }
    stage_times_->setVisible(!durations.isEmpty());
    stage_times_->setText(durations.join(QStringLiteral(" · ")));

    const auto docked = state.value("docked");
    admission_->setText(docked.isDouble() && (phase.startsWith("assembly_") || phase == "docking") ?
      QStringLiteral("到位 %1/%2").arg(docked.toInt()).arg(count) :
      QStringLiteral("准入 %1/%2 · 完成 %3/%2")
      .arg(state.value("admitted").toInt()).arg(count).arg(state.value("complete").toInt()));
    const auto reason = state.value("reason").toString();
    const auto detail = state.value("detail").toString(QStringLiteral(
      "使用 2D Pose Estimate 选起点，使用 2D Goal Pose 选终点"));
    details_->setText(reason.isEmpty() ? detail : reason + QStringLiteral("\n") + detail);
  }

  QLabel * experiment_label_;
  QPushButton * copy_id_;
  QString experiment_id_;
  QLabel * title_;
  QLabel * solving_;
  QLabel * identity_;
  QLabel * progress_;
  QLabel * timing_;
  QLabel * stage_times_;
  QLabel * admission_;
  QLabel * details_;
  QWidget * operator_controls_;
  std::array<QPushButton *, 3> robot_starts_{};
  QPushButton * cargo_start_, * goal_, * assemble_, * plan_, * execute_, * restore_;
  std::shared_ptr<Telemetry> state_ = std::make_shared<Telemetry>();
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr operator_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr solver_sub_, execution_sub_;
};

}  // namespace fwis_rviz_plugins

PLUGINLIB_EXPORT_CLASS(fwis_rviz_plugins::PlanningPanel, rviz_common::Panel)
