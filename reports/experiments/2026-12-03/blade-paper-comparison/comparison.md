# 双车收窄版论文用例对照

论文测试集为 12 个三车 CTS 运输用例与 3 个双车叶片运输用例。本轮复测双车的山区、直角街巷和环岛收窄版。

## 版本与条件

- `hybrid-joint-v3`，提交 `3bb5823c8cc761d0796143d4108d9ddbc9000fb8`。运行库 SHA-256 为 `bd00a4f71b003ddbf29fcdd3c99b20c34154486fe493a36b5148efffe613bc74`，Release 构建库 SHA-256 为 `6d0448db694224db9a66367623b579a1f467a515a08bdb082e34151e00535f88`。
- `hybrid-joint-v4-action-search`，工作区 `889959d67c5421545fc670dbba2c501bbe7eead1`。运行库 SHA-256 为 `1ea92e85dab84256acaca0ca71770bce77f8c7d44e73d6e63797ba2d071487fe`，Release 构建库 SHA-256 为 `517545ec4ca17f1f02c79370fa9bb8f2f099e1139e58436c9d9489f94c300007`。

三例的 PGM、地图 YAML、起终位姿、道路、有序门、引导线、叶片轮廓、挂点、限速和求解请求哈希逐例一致。每版每例离线计算一轮，交错串行运行。C++ 求解预算为 8 秒，几何重定时预算为 30 秒，采样导出预算为 18 秒。OpenBLAS 和 OpenMP 均限制到 1 个线程。

## 离线规划

规划墙钟读取默认双车入口的 `wall_s`，包括场景引导生成、求解、重定时、采样和道路认证。计划运输取已发布轨迹的时间律。

| 用例 | 规划墙钟（s，joint-v3 → 当前版） | 计划运输（s，joint-v3 → 当前版） | 模式 | joint-v3 独立复证 |
| --- | --- | --- | --- | --- |
| 山区 | 161.729 → 160.739 (-0.990) | 492.399 → 492.399 (+0.000) | AOA/AOA | 通过 / 通过 |
| 直角街巷 | 9.943 → 9.843 (-0.100) | 111.298 → 111.298 (+0.000) | A/A | 通过 / 通过 |
| 环岛 | 17.192 → 17.215 (+0.023) | 109.329 → 109.329 (+0.000) | A/A | 通过 / 通过 |

三例规划墙钟累计 188.864 → 187.797 秒（-0.56%）。山区和直角街巷这次较快，环岛多 0.023 秒。此次各例只有一组墙钟测量。

三条计划运输时长在 0.01 秒显示精度下持平。两版的默认双车入口都先提交带场景参考线的 C++ 求解请求。六次初次求解均耗尽 8 秒预算，之后采用道路几何种子，由共享 C++ 核心认证并重定时。

## Gazebo + RViz 闭环

使用默认 1× 仿真倍率，每例沿对应版本发布的轨迹执行。仿真实际运输取 `tracking.transport_duration_s`。通过要求到达终点并通过实测轨迹扫掠认证。两版使用相同的车体控制配置和地图。

| 用例 | joint-v3 结果 | 当前版结果 | 实测运输（仿真 s） | 差值（s） |
| --- | --- | --- | --- | --- |
| 山区 | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/joint-v3/blade_mountain_hard/gazebo_kg63amz6/result.json) | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/latest/blade_mountain_hard/gazebo_jrs1mjuy/result.json) | 492.96 → 492.96 | +0.00 |
| 直角街巷 | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/joint-v3/blade_right_angle_hard/gazebo_72jrqw_v/result.json) | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/latest/blade_right_angle_hard/gazebo_h4dcysqq/result.json) | 111.86 → 111.86 | +0.00 |
| 环岛 | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/joint-v3/blade_roundabout_hard/gazebo_mybpm7qj/result.json) | [通过](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair/latest/blade_roundabout_hard/gazebo_8b36jd2t/result.json) | 109.88 → 109.88 | +0.00 |

2× 启动诊断在直角街巷和环岛出现反馈间隔超限或看门狗中断。对应日志保存在原始归档，表内采用 1× 配对记录。

## 归档与回放

[论文用例和双车对照](http://127.0.0.1:8765/#paper?batch=8fcdb3f85ba64093b0a9&blade=20261203_115405_blade_paper_pair)。
[配对原始归档](/home/wq/Whut/CopTrans_base/reports/runs/20261203_115405_blade_paper_pair)包含两版规划模型、地图快照、C++ 请求校核、独立认证和闭环轨迹。
