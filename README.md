# CopTrans 仿真测试

在仓库根目录运行 `bash test`，选择算法版本、车辆数和地图，再在 RViz 标点。版本菜单接受 `v5` 或 `3`，直接回车也使用 v5。每次启动一组 Gazebo + RViz。

```bash
cd /home/wq/Whut/CopTrans_base
bash test
bash test --list-maps
```

## 地图和车辆数

| 车辆模式 | 地图代码 | 场景 |
| --- | --- | --- |
| 单车 1 | `single_map04` | 迷宫，截图 2 |
| 单车 2 | `single_map05` | 成排车位，截图 4 |
| 单车 3 | `single_map07` | 障碍阵列，截图 1 上 |
| 单车 4 | `single_map08` | 复杂停车，截图 3 |
| 单车 5 | `single_map09` | 狭窄迷宫，截图 1 中 |
| 单车 6 | `single_map15` | 两段错位通道，截图 1 下 |
| 双车 1 | `f_v5_1_trunk_transport` | 叶片干线，原筛选 07 |
| 双车 2 | `v4_d_rocket_hard` | 航向挑战，原筛选 10 |
| 三车／四车 1 | `factory_indoor_01/paper_cts` | 三车工厂调度加密，原筛选 02 |
| 三车／四车 2 | `v4_a_jacket_hard` | 三车导管架加障，原筛选 08 |
| 三车／四车 3 | `v4_c_launcher_hard` | 四车收窄，原筛选 11 |

单车固定路线采用 12 月 11 日在 RViz 手选的六组起终点。04、05、07、09、15 的运行比例依次为 0.5、0.7、0.8、1.0、0.8。08 从历史的 1.2 稍放大到 1.3。地图和标点绕同一中心缩放，车身尺寸和标点航向保持原值。每张图的配置保存了原始标点、采集编号及当时使用的比例。[单车地图配置](ros2_ws/src/ranger_mini_gz/scenarios/single_history)

```bash
bash test single single_map04
bash test single single_map08 --method aos --experiment full_route
bash test single single_map08 --method hybrid_astar_a --experiment full_route
bash test double f_v5_1_trunk_transport --manual
bash test double v4_d_rocket_hard
bash test multi factory_indoor_01/paper_cts
bash test multi v4_a_jacket_hard --manual
bash test --version v5 multi v4_c_launcher_hard --manual
```

单车默认使用 **AOS Planner**（`--method aos`），在认证通过的阿克曼转向、斜行和原地转向组合中按计划行驶时间选优。**Hybrid A\***（`--method hybrid_astar_a`）只用前后阿克曼转向，允许停稳后换向。两种方法共用车辆参数、连续认证和 B0 控制器。v3、v4、v5 选择协同运输规划版本，独立单车规划在单车地图菜单后单独选择。

单车命令省略 `--experiment full_route` 时可在 RViz 重新标点，加上该选项时使用该地图保存的起终点。加 `--dry-run` 可核对 `planner_overrides.single_method`、起终位姿和预算。

`bash test single`、`bash test double` 和 `bash test multi` 直接打开对应地图菜单。双车和冻结场景直接写地图名时运行预设路线，加 `--manual` 后手动选点。固定地图可加 `--v41-stage assembly` 只执行集结，或加 `--v41-stage transport` 从预挂接点开始运输。

## 在 RViz 标注并执行

在「规划与执行」面板选择要标注的对象。在地图上按住左键拖出箭头，按下的位置是坐标，拖动方向是航向。

1. **单车**选择 `robot1` 标起点，再选「设终点」。点「规划预览」，确认轨迹后点「执行」。
2. **协同运输**逐辆标车辆起点，再标货物中心的起点和终点。点「开始集结」。所有车辆挂接后会显示运输预览，点「执行」开始运输。
3. **连续规划**在运输预览或到站后更换终点，系统从当前实测位姿预览下一段。使用原终点时点「重新规划」。
4. **恢复集结位姿**点「恢复集结快照」，在 Gazebo 恢复首次挂接完成的实测位姿，再用当前终点预览。

五张地图默认自动分配挂点。集结先为各车计算独立路径，优先选择空间不相交、末车到达较早的组合。路径相交时，再调整行驶时序并连续检查车间净距。集结与运输的碰撞认证沿用同一份场景几何。保留的冻结几何和叶片干线定义见 [V4.1 几何](ros2_ws/src/ranger_mini_gz/scenarios/v41/v4_scenes.json) 和 [F-V5.1 几何](ros2_ws/src/ranger_mini_gz/scenarios/v41/F_V5_1_geometry.json)。

## 固定用例

v3、v4、v5 共用 15 个固定用例，每张协同地图 3 例。07、08、10、11 各含一组左下角车库起步和其他分散集结任务。每个用例固定地图、货物起终点和航向。批量命令依次启动，每轮只开一组仿真。

| 地图 | 用例 |
| --- | --- |
| 工厂调度加密 | `INDOOR_S1_E`、`INDOOR_E_S2`、`INDOOR_S3_E` |
| 叶片干线 | `V51_F_01`、`V51_F_FIELD`、`V51_F_RETURN` |
| 导管架加障 | `V41_A_01`、`V41_A_02`、`V41_A_FIELD` |
| 航向挑战 | `V41_D_01`、`V41_D_02`、`V41_D_03` |
| 四车收窄 | `V41_C_01`、`V41_C_FIELD_1`、`V41_C_FIELD_2` |

```bash
bash test --list-cases
bash test --case INDOOR_S3_E
bash test --all
bash test --all --task double
bash test --all --task multi
bash test --all-v41
```

`--all-v41` 运行 A、D、C 和 F 的固定用例。`--list-v41-cases` 列出对应编号。固定用例支持 `--dock-assignment 1,3,2`，按车辆顺序指定挂点。

## 论文章节验收

| 章节 | 命令 | 测试条件 |
| --- | --- | --- |
| 3.3 单车通行 | `bash test --paper single` | 6 个工况，Hybrid A* 和 AOS Planner 各重复 3 次 |
| 3.3 单车执行 | `bash test --paper single-exe` | 每方法每工况执行首条通过认证的轨迹，使用同一 B0 |
| 3.4 多车集结 | `bash test --paper assembly` | 9 个工况，Full、Lazy、SpatialST 各重复 3 次 |
| 3.6 运输规划 | `bash test --paper planning` | 15 个工况，PPS、JMPS、MTCG 各重复 3 次 |
| 第 4 章 专项控制 | `bash test --paper control-b`、`control-g`、`control-d` | 基础跟踪、同步换模、构型与底盘响应差异，使用 Gazebo 车体模型 |
| 第 4 章 工程闭环 | `bash test --paper control` | 同一工况用 B0、SEC、SCCC 执行同一条认证参考 |

论文批次按冻结配置串行运行。离线对照关闭仿真，闭环使用 Gazebo 服务进程及仿真时钟。日常联调仍通过本页开头的 Gazebo 和 RViz 入口。

```bash
bash test --paper list
bash test --paper preflight --output reports/runs/thesis_my_trial
bash test --paper offline --output reports/runs/thesis_my_trial
bash test --paper preflight --preflight-mode closed-loop --output reports/runs/thesis_my_trial
bash test --paper closed-loop --output reports/runs/thesis_my_trial
bash test --history
```

同一冻结协议可使用相同 `--output` 续跑。设施故障最多追加两次尝试，算法超时、无解与保护停止原样归档。每个槽位和尝试的状态见 `progress.json`。用 `--case` 或 `--method` 可在同一批次补测指定槽位。闭环对照按 MTCG、JMPS、PPS 的顺序为每个工况选参考，同方法按重复编号取首条认证轨迹。v3、v4 的四车对照使用独立的四挂点兼容构建。汇总和论文图表通过 `python3 scripts/paper_report.py 批次路径 --latex 论文仓库路径` 生成。

闭环入口改动后，可在新控制批次通过 `--offline-reference` 使用已完成的离线批次。程序核对同一地图、任务和冻结参考。合并结果时向出图脚本传入 `--control-batch`。论文闭环轨迹记录的单次归档容量为 32 MB。

### 仅运行单车实验

在新目录中先做单车预检，再做 8 s 离线规划和 Gazebo 闭环，最后单独测试两种方法的 30 s 求解预算。预检及主批次均不启动集结、运输和协同控制实验。每种方法的离线重复按工况交替执行。每次调用从冷启动进程独立求解。车辆计划时长上限为 300 s。

```bash
study="reports/runs/single_$(date +%Y%m%d_%H%M%S)"
bash test --paper preflight --preflight-mode single --output "$study"
bash test --paper single --output "$study"
bash test --paper single-exe --output "$study"
bash test --paper single --single-budget-s 30 --output "$study/sensitivity"
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
python3 scripts/single_upgrade_metrics.py "$study"
bash test --history
```

8 s 主批次包含 36 次离线规划和 12 个闭环槽位。指定相同的 `--output` 可续跑。对每个工况、每种方法，闭环按重复编号采用首条独立认证通过的 8 s 参考。没有合格参考的槽位标为未执行。每次只启动一套 Gazebo，不重新规划。30 s 补充批次只有 36 次离线规划。

历史工作台在「论文用例」分开显示两个预算。规划耗时采用原生求解器计时，独立复核与外部进程时间另存。计划行驶时间包括调轮和停稳，实际行驶时间依据仿真时钟统计。统计脚本把逐次指标、失败清单和实测停车、换向记录写入 `$study/summary`。先前的单向搜索及不限时双向搜索归档仍可按历史批次读取。

## 规划版本与控制对比

v3、v4、v5 使用同一套 Gazebo、RViz、集结和 C++ 跟踪入口，运输求解器分别使用 PPS、JMPS、MTCG。v3、v4 的集成 Release 使用独立的固定求解器，运输控制使用 SCCC。

v5 默认 `baseline`（B0），可用 `--transport-control sec`（B1）或 `--transport-control sccc`。SEC 核对车辆停稳、模式及构型，再同步放行，并按误差调节公共相位。SCCC 在 SEC 上增加有界相对误差反馈，保持各运动模式的执行约束。`--sccc-kv` 调整速度误差反馈，范围为 0 至 0.2。单车和集结使用 B0。

```bash
bash test --version v5 --case INDOOR_S3_E --transport-control sccc
bash test --version v5 --build-only
```

## 日志和复跑

终端的 `Run directory` 指向 `result.yaml` 和回放数据。`workbench_setup.yaml` 保存手动选点，`assembly_snapshot.yaml` 保存挂接时测得的位姿，`workbench_rounds` 记载多段运输结果。

```bash
id='<当前地图上的实验编号>'
bash test multi --retest "$id"
bash test multi --replay "$id"
bash test --history
```

单车实验把命令中的 `multi` 改成 `single`。历史工作台可以查看已归档的实验和地图回放。固定用例的规划耗时、计划执行时间与实际执行时间分开记录。[本地测试历史说明](scripts/test_history/README.md)

## 首次配置环境

需要 ROS 2 Humble、Colcon、Gazebo Harmonic、ROS–Gazebo 桥和 RViz。首次运行会构建 Release。已有独立 CasADi C++ SDK 时设置 `COPTRANS_CASADI_ROOT`。当源码和安装指纹匹配时，联调直接复用现有 Release。
