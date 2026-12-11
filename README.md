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
| 3.3.2 单车通行 | `bash test --paper single` | 6 张单车图各做一次 Gazebo + RViz 闭环 |
| 3.4.3 多车集结 | `bash test --paper assembly` | 工厂 5 组，另外 4 图各 1 组。原调度和空间优先时序调度分别做连续认证 |
| 3.6 运输规划 | `bash test --paper planning` | 15 组，PPS、JMPS、MTCG 各一次，同地图、同初末位姿、同速度和预算 |
| 第 4 章 协同控制 | `bash test --paper control --output 路径` | 指向已完成规划对照的批次。B0、SEC、SCCC 分别在 Gazebo + RViz 中跟踪同一组已认证轨迹 |

整套实验、断点续跑和重试均使用同一入口。每个 GUI 用例结束后再启动下一个。

```bash
bash test --paper list
bash test --paper all --output reports/runs/thesis_my_trial
bash test --paper all --output reports/runs/thesis_my_trial --retry-failed
bash test --history
```

历史工作台的「论文用例」可按章节查看结果及回放。规划耗时按求解墙钟，实际执行时间按仿真时钟。每个控制用例核对实际轨迹的几何、模式和相位时长摘要。规划未通过时，该用例的实测指标显示为「未测」。v3、v4 的二、三车对照沿用原固定二进制，四车对照复用对应提交的 PPS/JMPS，只扩展第四个挂点的存储、约束和认证。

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
