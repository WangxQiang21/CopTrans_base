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
bash test --version v5 single single_map08 --experiment full_route
bash test double f_v5_1_trunk_transport --manual
bash test double v4_d_rocket_hard
bash test multi factory_indoor_01/paper_cts
bash test multi v4_a_jacket_hard --manual
bash test --version v5 multi v4_c_launcher_hard --manual
```

单车命令加 `--experiment full_route` 会直接执行该地图保存的起终点。v5 优先用前进 A 穿行，局部横移和原地调头分别用 O、S。历史页面按平移里程计算前进 A 占比，并用里程计单列实际向车尾行驶的距离。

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
| 3.3 单车通行 | `bash test --paper single` | 6 个工况，前后阿克曼 Hybrid A* 和 AOS 各重复 3 次 |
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

### 单车求解时限复核

主实验仍用 8 s。补充实验使用单独目录，两种方法都在六图上以 30 s 时限各跑三次。第二步只将前后阿克曼 Hybrid A* 的位置、航向和动作步长减半，在归档目录单独编译驱动，复用原配时库及认证程序。最后一步核对六图的请求、可执行文件和每轮返回值，生成汇总、局部对位图及论文数据。三步均为离线实验。

```bash
study=reports/runs/thesis_single_30s
bash test --paper single --single-budget-s 30 --output "$study"
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python3 scripts/paper_single_resolution.py "$study"
python3 scripts/paper_single_evidence.py "$study" --baseline reports/runs/thesis_20261212_v21
```

在本地历史的「论文用例」中选择补充批次。表内单列每次求解耗时的中位数和扩展数，包含失败。待扩展节点耗尽与求解超时分开统计。对应的正文数据可用生成脚本的 `--latex` 参数导出到论文仓库的 `experiment_data/<批次>`。

对同一批冻结请求，还可取消纯阿克曼规划器的求解时限及外层超时，复核原单向搜索与双向加权 Hybrid A*。两种搜索均允许前进和倒车，保留 300 s 的轨迹时长上限和原认证器。每组共 18 次离线求解。双向搜索取得首条认证解后再做同向段优化，不保证时间最优。下列命令在仓库根目录运行，`study` 指向上一步的 30 s 归档。

```bash
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
study=reports/runs/thesis_20261212_single_30s
out=reports/runs/thesis_single_unbounded_recheck
python3 scripts/paper_single_unbounded.py "$study" "$out/original" --original
python3 scripts/paper_single_unbounded.py "$study" "$out/enhanced"
```

已归档的对照可从 `bash test --history` 的「论文用例」选择 `thesis_20261212_single_exhaustive` 查看。该批次沿用主实验的 AOS 参考与闭环记录，另列双向纯 A 的闭环结果。离线求解用独立驱动，日常 `bash test` 的算法和时限不变。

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
