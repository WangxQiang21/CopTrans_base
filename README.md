# CopTrans 仿真测试

在仓库根目录运行 `bash test`，按编号选择算法版本。`v5_MTCG` 提供 v3、v4 和 v5，直接回车使用 v5。`v3-PPS` 与 `v4-JMPS` 提供 v3 和 v4，直接回车使用当前分支的算法。然后按编号选择**单车、双车叶片或三车 CTS**和地图。仿真会同时打开 Gazebo 和 RViz。也可以用下表的命令直接进入指定场景。

```bash
cd /home/wq/Whut/CopTrans_base
```

| 想做什么 | 命令 | 启动后 |
| --- | --- | --- |
| 手动测试单车 | `bash test single port_01` | 在 RViz 标注车的起点和终点，预览后执行 |
| 测试双车叶片 | `bash test double blade_mountain_hard` | 自动规划并执行预设路线 |
| 手动测试三车 | `bash test multi factory_indoor_01/paper_cts` | 逐辆标注车位，再标注货物的起点和终点 |
| 浏览本地测试历史 | `bash test --history` | 查看历史、回放车辆并比较论文用例 |
| 查看地图 | `bash test --list-maps` | 列出场景名及三车集结布局 |
| 跑一条论文路线 | `bash test INDOOR_S2_E` | 三车自动集结、运输 |
| 跑全部论文用例 | `bash test --all` | 12 个三车 CTS 和 3 个双车叶片用例依次联调 |
| 用 v4 跑指定用例 | `bash test --version v4 YARD_E_S1` | 跳过版本菜单，使用独立的 v4 Release |
| 用 v3 跑全套 | `bash test --version v3 --all` | 用 PPS 跑共同的 12 个三车与 3 个双车用例 |
| 只准备编译 | `bash test --version v5 --build-only` | 核对或构建所选版本的 Release，可将 v5 换成 v3 或 v4 |

省略 `--version` 的直接用例命令使用当前分支的默认算法。v3、v4、v5 使用相同的地图、用例、Gazebo/RViz 启动、集结和跟踪控制。三个版本的运输求解器分别使用 PPS、JMPS、MTCG。v3 和 v4 会单独构建固定版本的求解器，单车和集结使用当前工作区的公共实现。首次运行会构建所需的 Release，之后源码和安装指纹匹配时直接复用。


单车、双车和三车共用当前工作区的 `hybrid_joint` C++ 规划核心，以及 `fwis_control::Feedback` 的 A/O/S 非线性跟踪算法和增益配置。单车和三车使用 `standard` 速度档。双车按叶片场景的车货几何与速度约束生成轨迹，O 模式把两车的跟踪指令投影到同一平移速度，Gazebo 适配器负责同步下发和确认切换。脚本核对源码与 Release 构建产物，有变更时自动构建。双车归档中的 `shared_core_used` 记录最终轨迹是否由共享规划核心认证和定时，`tracking.control` 记录执行控制器。

三车运输默认在车货状态空间扩展 A/O/S 动作，状态保留三个挂点对应的车身朝向和轮端衔接条件。地图代价用于排序，每条实际动作入队前检查车货连续扫掠。到达目标后合并可连续的动作并定时，整轨通过原约束认证后才提交。日志 `timing_trace.jsonl` 的 `first_certified_s` 是首条认证轨迹的规划墙钟，`policy_reason` 的 `ACTION_LATTICE` 与 `ACTION_LATTICE_REFINED` 分别表示直接定时和连续精修的动作链。`action_search` 记录动作搜索展开和扫掠次数。搜索和整轨排序都计入模式切换代价，实际 Prepare 仍按轮端准备条件定时。[切换优化与闭环对照](reports/experiments/2026-12-02/action-search-rewrite/comparison.md) · [重构前的联调基线](reports/experiments/2026-12-02/action-search-comparison/comparison.md)

历史工作台默认读取 `reports/runs`。启动后打开 [本地历史页面](http://127.0.0.1:8765/)。自定义目录、填写优化项目和回放采样的用法见 [本地测试历史说明](scripts/test_history/README.md)。

### 运输控制对比

`--transport-control` 选择运输控制器。三个配置共用规划入口和底层 A/O/S 非线性跟踪。单车和集结使用原控制器。

| 配置 | 三车 CTS | 双车刚性叶片 |
| --- | --- | --- |
| `baseline`（默认，B0） | 各车按任务时钟取参考并跟踪 | 双车跟踪和刚性共同速度投影 |
| `sec`（B1，SEC） | 核对实际停稳、模式确认和构型后全组放行，按误差调节公共相位 | 同步放行和公共相位，保留刚性投影 |
| `sccc`（最终算法，SCCC） | 在 SEC 上叠加有界相对误差反馈。A 的补偿保持曲率，O 的补偿只含平移，S 保持支承点静止 | 使用 SEC，归档字段 `effective_transport_control` 为 `sec` |

```bash
bash test --case INDOOR_S2_E --transport-control baseline
bash test --case INDOOR_S2_E --transport-control sec
bash test --case INDOOR_S2_E --transport-control sccc
bash test double blade_right_angle_hard --transport-control sec
```

双车对比时，对同一个已认证的规划目录分别运行 `bash test --blade-run <规划目录> --transport-control baseline` 和 `bash test --blade-run <规划目录> --transport-control sec`。两次执行都读取该目录的 `plan.npz`。三车 SCCC 默认使用位置耦合。`--sccc-kv` 可增加速度误差反馈，范围为 0 至 0.2。

Gazebo 回报车体速度、已应用模式和本次请求是否仍在切换中。实车部署需要接入四轮转角、转速及切换状态，并在台架验证停稳和轮组就绪。

## 1. 跑 15 个论文用例

每个编号固定了**地图、货物起终位置及朝向**。三车正反向用例交换完整位姿。双车从已挂载状态按场景预设路线运行。选择编号后会自动启动 Gazebo 和 RViz。

| 地图 | 到共同终点 E | 从 E 返回 |
| --- | --- | --- |
| 室内仓库 `factory_indoor_01 / paper_cts` | `INDOOR_S1_E`、`INDOOR_S2_E`、`INDOOR_S3_E` | `INDOOR_E_S1`、`INDOOR_E_S2`、`INDOOR_E_S3` |
| 室外装卸场 `paper_yard / paper_cts` | `YARD_S1_E`、`YARD_S2_E`、`YARD_S3_E` | `YARD_E_S1`、`YARD_E_S2`、`YARD_E_S3` |

| 双车叶片地图 | 用例编号 |
| --- | --- |
| 山区收窄版 | `blade_mountain_hard` |
| 直角街巷收窄版 | `blade_right_angle_hard` |
| 环岛收窄版 | `blade_roundabout_hard` |

```bash
bash test --list-cases
bash test INDOOR_S2_E
bash test blade_mountain_hard
bash test INDOOR_S2_E blade_mountain_hard
bash test --all
bash test --all --task double
bash test --all --task multi
bash test --case YARD_S1_E --dock-assignment 1,3,2
```

`--case` 可重复，效果等同于列出多个编号。三车默认使用楔形编队，也可写 `--formation wedge`。`--dock-assignment 1,3,2` 依次指定 robot1、robot2、robot3 的挂点。论文起终点坐标见用例配置，其中航向用**度**。[论文用例配置](ros2_ws/src/fwis_bringup/config/cts_paper_routes.yaml)

默认使用 `lazy` 集结策略，先求一组挂点的三条路径，有冲突或明显绕行时才补搜。`bash test --all --task multi --assembly-strategy full` 可使用先求九组车辆—挂点组合的对照策略。两种策略都启动 Gazebo 和 RViz，并使用调速、停车占位和车间连续扫掠认证。

一次调用 C++ 集结模块即可完成挂点组合搜索、单车路径候选生成、占位绕行、车间调速和连续碰撞认证。Python 提供场景输入和 ROS 交互。`result.yaml` 的 `assembly_elapsed_s` 是集结规划墙钟时间，`assembly_native_search_s` 是 C++ 内的搜索时间，`assembly_duration_s` 是已选轨迹的计划时长。实际挂接耗时以 Gazebo 中共同执行时刻到三车都停靠的记录为准。

## 2. 自己指定地图和起终点

### 选地图

```bash
bash test single                          # 选择单车地图
bash test multi                           # 选择三车地图
bash test multi factory_indoor_01/paper_cts # 室内障碍加密
bash test multi paper_yard/paper_cts       # 室外论文装卸场
```

直接写普通地图名也可以进入三车。用 `地图名/布局名` 同时指定地图和障碍布局。室内加密版 `factory_indoor_01/paper_cts` 在室内集结布局上加了六处障碍物。

| 地图 | 可用布局 | 直接输入地图名时的交互布局 |
| --- | --- | --- |
| `factory_indoor_01` | `default`、`west_single_lane`、`wide`、`critical`、`too_narrow`、`cts_assembly`、`paper_cts` | `cts_assembly` |
| `paper_yard` | `default`、`paper_cts` | `paper_cts` |
| `port_01`、`factory_outdoor_01` | `default` | `default` |

### 在 RViz 标注并执行

在「规划与执行」面板点击对应按钮，在地图上按住左键拖出箭头。按下的位置是坐标，拖动方向是航向。标记旁的编号对应车辆，面板会勾选已标注的项目。

1. **单车**点「robot1」标注车的起点，再点「设终点」。点「规划预览」，车辆会在 Gazebo 摆到所选起点。查看 RViz 的认证轨迹，再点「执行」。
2. **三车**依次点「robot1」「robot2」「robot3」标注每辆车的起点，再点「货物起点」和「设终点」标注货物中心的两个位姿。可以在集结前修改任意一处。点「开始集结」，Gazebo 会按选定位置摆车，系统自动分配挂点，并从这些车位规划和执行集结。三车挂接完成后会显示运输预览，点击「执行」才开始运输。
3. **连续规划**可在预览或到站后再点「设终点」并拖出新位姿，系统会从当前实测位姿生成新预览。点「重新规划」可用原终点再求解。预览期间车辆保持停稳，点「执行」开始这一段运输。
4. **复现同一个集结起点**可点三车面板里的「恢复集结快照」。Gazebo 将已挂接的车货耦合体恢复到首次挂接完成时的实测位姿，再使用当前终点预览。恢复和连续运输都在同一次联调内完成。

三车集结时，C++ 单车规划器并行生成到挂点的候选路径，再在同一时间轴上协调速度。已有路径能组成候选时，可提前搜索绕开已停车车身的路线。若起步等待过长，优先用切线图搜索缺失的阿克曼路线，必要时再做完整求解。车身扫掠时间冲突时，调度会比较减速通过与起步等待的方案，优先缩短三车全部到位的时间。到位停车的车也参与避碰检查。运行结果会记录规划各阶段耗时，以及每辆车的放行、首次运动、首次平移和到位时间。

### 用坐标配置固定路线，或修改地图

`bash test` 从已注册的场景 YAML 加载地图和预设路线。

- 要**精确指定起终点**，编辑相应场景 YAML 的 `experiments.formation.start` 与 `experiments.formation.goal`，格式为 `[x, y, yaw]`，单位是米、米、**弧度**。这是三车编队参考位姿。单车使用 `experiments.single.start` 和 `experiments.single.goal`。随后用 `--experiment full_route` 自动跑预设路线。也可先在 RViz 选好位置，再用下面的 `--retest` 重跑。
- 要**修改地图**，在场景 YAML 调整 `size`、`obstacles` 或布局配置。Gazebo 世界和占据地图使用同一份场景描述。新增普通场景时，复制相近的 YAML，让 `name` 与文件名对应。`assembly_starts` 按任务配置的车辆顺序填写集结车位。[场景目录](ros2_ws/src/ranger_mini_gz/scenarios)

```bash
bash test multi port_01 --experiment full_route
```

`--experiment short_turn` 和 `--experiment short_straight` 分别选择预设短弯和直行目标。

### 选择编队和货物任务

[运输任务配置](ros2_ws/src/ranger_mini_gz/config/transport_tasks.yaml) 中的 `map` 和可选 `variant` 指定默认地图和布局。`formation` 可引用已有编队文件，也可直接写 `vehicle_ids` 以及 `offsets`。矩形编队可用 `rectangle_spacing_m` 指定纵向和横向中心距。`cargo` 可引用货物文件，也可直接填写 `id`、`size`、`center_offset`、`mount_height`、`mount_diameter` 和 `outline_xy_m`。尺寸、轮廓和挂点均以米为单位，轮廓与挂点使用同一编队参考系。省略 `outline_xy_m` 时使用由尺寸定义的矩形。

```bash
bash test --task multi --transport-task cts_wedge --experiment full_route
bash test double --transport-task blade_pair
bash test double blade_roundabout_hard --transport-task blade_pair
```

三车可用 `--scenario` 和 `--scene-variant` 覆盖任务默认地图。归档保存解析后的任务快照。车辆清单按配置中的顺序编码，运输起点使用实际挂接映射和各车起始航向。当前运输求解器支持两到三车，RViz 集结流程支持三车。

## 3. 双车叶片

运行 `bash test double` 选择收窄版地图，也可以用下方命令指定普通版或收窄版。终端显示规划和场景准备进度，完成后自动打开 Gazebo 和 RViz。两辆车从已挂载状态执行闭环。

### 普通地图

```bash
bash test double blade_mountain_01     # 山区
bash test double blade_right_angle_01  # 直角街巷
bash test double blade_roundabout_01   # 环岛
```

### 收窄地图

```bash
bash test double blade_mountain_hard     # 山区
bash test double blade_right_angle_hard  # 直角街巷
bash test double blade_roundabout_hard   # 环岛
```

山区收窄版全线通行净宽为 2.90 m。东侧回头弯的入口 33° 半径为 19.5 m，余段半径约为 23.3 m。道路引导提供全程 Ackermann 和局部斜移的几何初值。共享核心可直接搜索，也可为受道路约束的引导曲线重新定时并认证。初值扫掠使用带净距的叶片多边形，提交前还会复核实际道路边界。

环岛收窄版的直线入口净宽为 5.60 m，环带净宽为 5.45 m。四个入口以相切圆弧接入环带，Gazebo 路面和规划栅格共享这条边界。

**双车起终点**写在相应 `blade_*.yaml` 顶层的 `start` 和 `goal`，表示两挂点中点的位姿 `[x, y, yaw]`，单位为米、米、弧度。改完后再次用地图名运行。RViz 显示规划轨迹、车辆模式和跟踪状态。[双车场景](ros2_ws/src/ranger_mini_gz/scenarios) · [叶片与挂点参数](ros2_ws/src/ranger_mini_gz/config/blade_payload.yaml)

## 4. 日志和复跑

单车和三车从终端输出的 `Run directory` 查看 `result.yaml`。交互会话的 `workbench_setup.yaml` 保存手动选点，三车的 `assembly_snapshot.yaml` 保存实测集结姿态，`result.yaml` 的 `workbench_rounds` 保存各段执行结果。双车从 `Gazebo results` 查看 `result.json`，同目录的 `tracking.npz` 保存实测轨迹。三车可以按 RViz「规划与执行」面板的实验编号重新运行。

```bash
id='<已有实验编号>'
bash test multi --retest "$id"  # 原地图与起终点，使用当前默认算法
bash test multi --replay "$id"  # 使用原实验归档的配置，打开两个窗口
```

## 5. 首次配置环境

需要 ROS 2 Humble、Colcon、Gazebo Harmonic、ROS–Gazebo 桥和 RViz。首次运行会构建 Release。缺少 CasADi C++ SDK 时可执行 `python3 -m pip install --user --no-deps casadi==3.7.2`。已有独立 SDK 时设置 `COPTRANS_CASADI_ROOT`。

双车场景生成使用 Shapely 2.1.2，双车规划和包络图使用 SciPy、Matplotlib，地图对照使用 Pillow。
