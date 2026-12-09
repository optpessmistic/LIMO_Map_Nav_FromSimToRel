# LIMO 未知迷宫多目标搜索

课程项目使用 LIMO 在现场搭建的未知环境中自主探索和建图，搜索数量与位置均未知的物品，在地图上标注已确认目标，完成后停车保存。仿真任务可通过 `return_home:=true` 启用返航，默认关闭。

本仓库用于源代码、配置、实验方案、每周分工及验证记录的版本管理。复用 SLAM Toolbox、Nav2 和已有 LIMO 模型，将新增工作集中在自主任务调度、视觉确认、目标标注和验收。

**仿真**使用 WSL Ubuntu 24.04、ROS 2 Jazzy、SLAM Toolbox、Nav2 和 Gazebo Harmonic。

**实车环境已确认**为 Ubuntu 18.04.6 aarch64、ROS 1 Melodic、Python 2.7.17。独立的 catkin 包提供 GMapping 建图、move_base 前沿探索、可替换的 RGB-D 红色替身检测及地图标注。首次接车使用静止建图模式，确认在线传感器和 TF 后再启用自主模式。实车迷宫运行与标注精度待验。[实机检查与 ROS 1 接入步骤](docs/hardware-inventory.md)

**2026-11-10：新增更复杂的迷宫场景。** 保持 0.8 米通道，加入回路、岔路和死胡同，提供独立任务/留存预算与[五终端试跑步骤](docs/complex-maze-trial.md)。场景及配置验证与完整自主仿真验收分开记录，机器人不预读场景地图或目标真值。

**2026-11-03：根据新的任务范围，默认改为建图、标注后停车，返航可选。** 本次代码修正没有启动新仿真，也没有重写历史结果。本机的完整启动、查看与停止步骤见[建图标注试跑](docs/manual-mapping-trial.md)。新结果分别报告 `mapping_annotation_complete` 和 `task_success`；历史 `mission_success` 保留严格视觉覆盖、正式目标定义和返航的口径。

此前 run34 已按要求结束并暂停：初始环视及 4 次探索导航通过，标注 1 个红色替身；第四次到点后的观察因朝向超差超时，未完成建图或返航，严格留存审计失败。已关闭当轮所属进程。该次交接与剩余问题保留在[暂停交接](docs/paused-handoff-20261103.md)，其失败结论不因本次修改而改变。

run33 配置使用新 SLAM 安装，在初始环视就绪检查超时，未发出 Spin 目标，独立位姿未检测到运动；尚未进入自主任务。已补上生命周期服务查询的有界重试及逐节点诊断，保持总预检查和运动安全阈值。原日志不足以确认此次具体根因，见[就绪检查诊断](docs/initial-survey-readiness.md)；新地图时钟补丁仍待完整运行验证。

run32 实跑在第二个探索目标因地图接收超过 5 秒墙钟未更新而停止，尚未进入观察点调整；未完成建图或返航。录包显示地图消息中断 2.565 ROS 秒，同期扫描和 TF 持续更新。地图发布线程仍使用系统钟调度，现增加单行稳态调度补丁，保留过期阈值；锁等待、计算和传输尚未排除，不能认定唯一根因。见[原失败档案](experiments/run32/README.md)及[地图时钟诊断](docs/map-publish-clock.md)。

新增可选的[观察点局部调整](docs/bounded-observation.md)，默认关闭：在原站 0.15 m 范围内重新选安全终点，保留原动作、朝向、安全余量和截止。run31 固定地图复算为原 7 个跳过视图找到假想目标，没有新增实际成功；99 项纯测试、3 项既有 ROS 测试通过，新 ROS 用例首次失败、单例复测通过，任务包构建和安装源码核对通过。失败记录、复测条件及边界见[验证档案](experiments/observation-relocation/README.md)。新调整路径尚待 Gazebo 实跑。

新增 [留存深度诊断](docs/depth-visibility.md)：对 run31 的 33 组 RGB-D 和完整 4452 格矩形，在名义地面以上 0.02/0.10/0.18 m 三层完成 440748 次帧—点判定。2584 个自由格中分别有 798/757/743 格没有名义无遮挡支持，图上可见上方走廊的观察缺口。图、支持帧索引及来源指纹保存在 [离线结果](experiments/run31-visibility/README.md)。44 项测试通过；离散视线诊断不等于识别覆盖，原任务失败结论保留。

最新 run31 保持稳态时钟调度 SLAM 的 TF 发布，6 次探索、5 次观察导航和返航共 12 次导航全部成功，未记录 TF 过期拒绝或外推错误。达到当前地图完成判据，标注两个红色替身；独立原生仿真位姿的返航误差约 1.33 cm，33/33 组接受的 RGB-D 通过严格留存审计。观察仍只完成 5/12，另 7 个视图被安全重验跳过，`mission_success=false`。原关闭检查因进程读取不确定而退出 1；后续只读复查确认记录的进程组已空，保留原失败。见 [run31 结果](experiments/run31/run31-outcome-review.md) 和 [TF 时钟与容差实验](docs/tf-timing-experiment.md)。用户目前没有小车访问条件，实车验收暂缓。

独立诊断复现 WSL 系统钟回跳使 SYSTEM Rate 暂停约 1.9–2.4 秒，而 STEADY WallRate 最大间隔约 21.7 ms。SLAM 发布循环的单行补丁已构建，run30 核实实际加载新库；运行期间仍观测到系统钟回跳。本轮结果支持该修复，但不能保证消除所有 TF 延迟，详见 [WSL 时钟与 TF](docs/wsl-clock-tf.md)。

针对 run30 剩余问题，已改为同站连续多朝向观察，并保留退休窗口在原截止前收到的存储回执；旧帧不计入新窗口或恢复观察成功。受影响纯回归、真实 ROS Action/DDS、文件审计与任务包构建通过。run31 执行顺序符合新调度，但跳过项使其不能证明整条路线更快完成；本轮也未出现退休窗口，相关回执分支由独立 DDS 用例验证。详见 [后续验证记录](docs/validation.md)；完整视觉覆盖仍需独立的目标可见性与覆盖证据，不能由有限队列完成替代。

后续 [输入管道对照与改进](docs/writer-pipe-timing.md) 已完成，管道扩容保留原期限并通过测试、构建及 CI。run27 的启动失败完整保留；run28 新增启动计时后在 17.21 秒内就绪，三组接受的 RGB-D 均写入且没有 writer 故障。任务失败使 consumer 失效，整体留存审计仍失败，不能把文件已写入等同于整轮通过。见 [run27](experiments/run27/README.md) 与 [run28 档案](experiments/run28/README.md)。

此前 run22 已通过五次停车观察，15 组实际接受的原始 RGB-D 在关闭后全部通过文件审计，并通过返航位姿检查、标注两个红色替身；地图覆盖和整轮收尾仍未通过，详见 [run22 记录](docs/run22-retention-verification.md)。留存回执超时的历史失败和单次性能对照保留在 [run21 记录](docs/run21-retention-deadline.md)。

打开实时窗口见 [Gazebo / RViz](docs/visualization.md)，其中包含本机从零启动的三终端命令。已结束的实验不会因打开查看客户端自动重启。

后续 [固定帧标定](docs/red-surrogate-calibration.md) 已完成新的 12 场景、72 组 RGB-D 采集及离线哈希审计；90 项采集/审计测试通过。大红色平板仍产生候选，相邻双目标的实际观测回放还暴露了地图融合合并问题，不能据此宣称识别或完整视觉搜索通过。原先在第二场景停止的失败批次保持不变；[新实验记录](experiments/red-calibration-deferred-20261031/README.md)保留完整输入和限制。

当前已完成 WSL 环境与 ROS 集成。run14 首次在 Gazebo 物理仿真中完成四次自主探索、两个红色替身的地图标注和返航；独立实际返航误差约 6.4 cm，两目标平面标注误差约 4.6/1.8 cm。视觉搜索覆盖和正式物品类别尚未验证，因此完整 `mission_success` 仍为 false，实车实验尚未通过。通过本轮的 RPP 与小迷宫 SLAM 配置作为可选实验配置保存，详见 [run14 记录](docs/autonomous-run14.md)和[复现步骤](docs/rpp-smoke-reproduction.md)。

![run14 原始地图、实际轨迹与替身标注](docs/assets/run14-overview.png)

## 项目入口

| 内容 | 入口 |
|---|---|
| PPT 要求及范围 | [课程要求](docs/course-requirements.md) |
| 现有实现、仓库版本与兼容性 | [上游审计](docs/upstream-audit.md) |
| 确认实车系统、ROS 和传感器 | [只读环境采集](docs/hardware-inventory.md) |
| 探索、识别、返航设计 | [探索与感知方案](docs/exploration-perception.md) |
| 实验矩阵与完成标准 | [实验验收](docs/experiment-plan.md) |
| ROS2 / Gazebo 接入 | [Jazzy 仿真](docs/jazzy-simulation.md) |
| 打开三维场景、地图和相机窗口 | [Gazebo / RViz 可视化](docs/visualization.md) |
| 本机试跑建图、目标标注与停车 | [当前试跑步骤与结果说明](docs/manual-mapping-trial.md) |
| 首次启动等待与传感器就绪 | [冷启动诊断](docs/simulation-startup-diagnosis.md) |
| 防止重复生成模型与同戳状态冲突 | [单次生成和原生模型检查](docs/single-spawn-diagnosis.md) |
| ROS2 任务管理 | [任务节点](docs/ros2-mission.md) |
| TF 等短暂故障后的有限重试等待 | [导航恢复](docs/navigation-recovery.md) |
| RGB-D 仿真视觉替身 | [感知基线](docs/perception-baseline.md) |
| 距离、角度、遮挡及相邻目标测试 | [红色替身标定场景](docs/red-surrogate-calibration.md) |
| 有效空检测、拒收与采样帧证据 | [图像处理证据](docs/frame-processing-evidence.md) |
| 到达后停稳并等待新处理帧 | [可选自主观察等待](docs/settled-inspection.md) |
| 固定实际接受的 RGB-D 原帧并离线核对 | [源端原图留存](docs/frame-retention.md) |
| 有限站位/朝向与到家后前沿复查 | [有界主动观察](docs/bounded-observation.md) |
| 从原始深度帧检查不同高度的视线缺口 | [离线深度诊断](docs/depth-visibility.md) |
| 实际验证状态 | [验证报告](docs/validation.md) |
| 首次真实平移、扩图与目标标注 | [run10 自主实验](docs/first-autonomous-run.md) |
| 两目标评分、到达裕量与返航停滞 | [run11 自主实验](docs/autonomous-run11.md) |
| 末端旋转超时与 SLAM 定位跳变 | [run12 自主实验](docs/autonomous-run12.md) |
| 预测路径、近目标停滞与净空保护 | [run13 自主实验](docs/autonomous-run13.md) |
| 首次探索、替身标注和返航 | [run14 自主实验](docs/autonomous-run14.md) |
| 新图像观察验证与到位超差诊断 | [run15 实验及保留的失败证据](docs/autonomous-run15.md) |
| 更严格到位阈值、返航与缺图审计 | [run20 实验记录](docs/autonomous-run20.md) |
| 可选 RPP 小迷宫配置与运行顺序 | [复现步骤](docs/rpp-smoke-reproduction.md) |
| 车体真实运动与接触近似 | [物理验证](docs/physics-validation.md) |
| 激光输入与时间对照 | [只读扫描诊断](docs/scan-alignment.md) |
| 当前 SLAM 错位调查 | [旋转建图对照](docs/slam-rotation-investigation.md) |
| 固定输入的真实 SLAM 对照 | [隔离回放](docs/slam-replay.md) |
| 连续 TF、全局路径和速度链证据 | [仿真任务观察器](docs/mission-observer.md) |
| 录包 wall deadline、终态及容量关闭 | [限时录包](docs/bounded-recording.md) |
| 地图最大边界缺墙修补 | [边界补丁及独立构建](docs/slam-grid-boundary.md) |
| 从捕获栅格生成可回读的 PGM/YAML | [独立地图导出](docs/occupancy-map-export.md) |
| 完整搜索尚缺什么 | [验收差距](docs/acceptance-gaps.md) |
| 分工与周报 | [周报模板](progress/weekly-template.md) |

## 立即运行二维逻辑仿真

Python 3.10 及以上，无第三方依赖，从仓库根目录执行：

```bash
python -m unittest discover -s tests -p test_sim.py -v
python -m sim.suite
python -m sim.run --seed 7 --target-count 3 --policy explore_then_return --output outputs/simulation/seed7
```

打开 `outputs/simulation/suite/index.html` 查看汇总，进入单例的 HTML 回放。每次运行生成 `run.json`、目标标注图和 `maze.txt`。`--target-count` 只配置仿真世界，不传入机器人策略；隐藏真值仅供离线评分。

二维仿真假定精确位姿、静态格网和理想局部观测，不是 SLAM 或物理仿真。机器人只按已观测自由空间规划，分别维护几何覆盖和理想语义搜索覆盖。默认完整模式发现目标后继续探索，结束后返航；`find_then_return` 仅是对照，不能满足课程要求。不可达区域、缺席目标和预算返航有独立结果。

## Jazzy 和 Harmonic 环境

安装脚本仅支持 Ubuntu 24.04，使用官方 ROS apt 源及校验过的源配置包：

```bash
sudo bash tools/setup_jazzy.sh
bash scripts/fetch_sim_vendor.sh
/usr/bin/python3 tools/configure_nav2.py
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src vendor/hunter_gazebo/src/limo_base
source scripts/env.sh
```

如果终端处于 Conda 环境，先退出 Conda 再构建，使用系统 `/usr/bin/python3`。`scripts/env.sh` 为仿真使用本机发现范围和独立 ROS domain 73，不修改 shell 启动文件。实车连接需在确认网络、发行版及驱动后单独配置。

第一终端启动模型与迷宫：

```bash
source scripts/env.sh
ros2 launch limo_sim_bringup sim.launch.py world:="$PWD/worlds/smoke_maze.world"
```

第二终端启动实时建图和导航；本机 C/F 两个工作区的完整加载顺序以[当前试跑步骤](docs/manual-mapping-trial.md)为准：

当前系统 SLAM 2.8.5 的最大边界漏墙及发布调度已有独立 overlay 修正。本机现用 `outputs/slam-steady-map-ws`，包含边界、TF 稳态调度和地图稳态调度补丁，见[地图发布时钟](docs/map-publish-clock.md)。其他电脑先完成对应构建；不要把原版运行记为补丁验证。

```bash
source scripts/env.sh
source outputs/slam-steady-map-ws/install/local_setup.bash
ros2 launch limo_maze_bringup mapping_navigation.launch.py
```

`smoke_maze` 的通道为 0.8 m，用于首轮集成；`example_maze` 保留 0.6 m 窄通道压力场景。两者都不提供地图或目标清单给机器人。默认 240° 扫描保留本模型的有效前向视场；360° 实验出现车身自回波，不能用它消除后方盲区。

传感器及 Nav2 就绪后，还须检查起始 footprint 是否处于已观测自由区，再按任务节点文档显式启用 `autonomous:=true`。初版红色 RGB-D 检测只验证模拟视觉管线；正式物品类别未确定，不能将红盒检测通过记为课程目标识别完成。

启动后可在第三终端运行只读接口检查；它们不会发送运动指令：

```bash
source scripts/env.sh
/usr/bin/python3 scripts/check_sim_runtime.py
/usr/bin/python3 scripts/check_navigation_runtime.py
```

建图启动文件为每次新会话生成 `/mission/map_epoch`。不要在任务运行中直接调用 SLAM reset/reload；先停止旧任务，再用新会话重启。地图和目标 JSON 必须来自同一会话。若有独立 reset/reload 协调器，它也必须更新此代次，初始发布器并不能自动检测外部静默重置。

## ROS 2 仿真系统结构

```mermaid
flowchart LR
    sensors[激光 里程计 RGB 深度] --> slam[SLAM Toolbox]
    slam --> map[在线地图与定位]
    map --> mission[任务管理与探索候选]
    sensors --> perception[目标检测与三维观测]
    perception --> mission
    mission --> nav[Nav2]
    nav --> cmd[单一速度输出]
    cmd --> base[LIMO 底盘或仿真模型]
    mission --> records[目标地图标注 任务日志 验收结果]
```

任务管理器独占导航目标句柄，负责候选选择、失败重试、取消确认、观察、停车以及可选返航和到达验证。SLAM 和 Nav2 使用现有实现。任务包自带一个小型前沿候选选择器；调研过的 `explore_lite` 可作为后续对照，不能与当前任务节点同时发送导航目标。

未知目标数意味着不能以“找够预设数量”结束。当前任务在地图探索完成、已发现目标标注保存并停车后报告本次结果；激光覆盖不等于摄像头看过，地图标注完成不证明全部物品已发现。完整视觉覆盖和正式目标定义仍单独记录。

## 地图与结果

地图保存为原始占据地图，目标以独立 JSON 和 RViz Marker 图层标注，不画进障碍栅格。目标观测携带图像采样时间与相机坐标系，经该时间的 TF 转入地图；重复观测经确认与空间去重后形成目标记录。

任务写入终态 JSON 时，会将同一会话的原始 SLAM 地图和已确认目标保存到旁边的新目录 `mission_<timestamp>_<id>_map/`。其中 `map.pgm` / `map.yaml` 可由 ROS 地图工具加载，`map.json` 保留原始占据值、旋转原点、时间戳和会话代次，`targets.json` 保存目标编号和坐标，`annotated.svg` 可直接在浏览器打开，`manifest.json` 记录文件 SHA256。目标图层不会写入占据栅格；已有目录不覆盖。

失败任务可以导出明确标为未完成的部分地图；坐标无效、会话不一致、目标超出地图或写入失败时，不生成可用标注包，并在任务 JSON 中保留错误。看见文件或两个红点不等于任务通过，具体字段见[结果说明](docs/manual-mapping-trial.md#查看保存结果)。

离线目标评分使用 `tools/evaluate_targets.py`。它要求显式提供独立标定的 `map → world` 平移、旋转和类别映射，先最大化一对一匹配数量，再最小化总定位误差；输出 TP/FP/FN、precision/recall 和距离误差。零目标时未定义的比率保留为 `null`，目标清单匹配不等于整个任务成功。参见该工具的 `--help`；真值文件只允许评分器读取。

仿真世界及 `.metadata.json` 是物理引擎/离线评估器输入，不能作为探索或识别输入。SDF 可通过 `tools/build_gazebo_world.py` 从 `# . S T` ASCII 生成，支持多个 `T`。环境中的红盒只是待替换的视觉替身。

当前建图标注任务使用 `mapping_annotation_complete` 和 `task_success`；开启返航时，`task_success` 还要求返航验证通过。`mission_success` 保留历史更严格的全搜索、正式识别和返航标准，不能作为当前任务成功的唯一判据。无 frontier、导航 Action 成功或零检测都不能单独证明全部目标已发现；历史实验的原判定继续保留。

## 版本与复现

`main` 保留已提交基线，开发工作使用 `codex/` 分支和 PR。每次正式运行记录代码 commit、上游固定版本、配置、迷宫 seed、目标真值（仅评估器）与运行产物。大型 rosbag、安装包、第三方模型和生成报告不提交 Git，CI 会保存二维回放产物。

现有源码和模型的来源及许可证见 `vendor.repos`、`patches/` 和仿真接入文档。用户提供的手册和课程 PPT 不随公开仓库上传。实车实验尚需硬件访问与单独运行证据，软件测试或仿真通过不代表实车完成。
