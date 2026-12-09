# LIMO 实车部署 · ROS 1 Melodic

## 实车上已确认的环境

| 项目 | 车上采集结果 |
|---|---|
| 系统与架构 | Ubuntu 18.04.6 LTS，aarch64 |
| ROS 与 Python | `/opt/ros/melodic`，ROS 1。系统 Python 2.7.17，Python 3.6.9 也已安装 |
| ROS 软件包 | GMapping 1.4.1、OpenSLAM GMapping 0.2.1、move_base 1.16.7、robot_pose_ekf 1.14.5 |
| 设备与话题 | USB 清单里有 `2bc5:060e`、`2bc5:050e` 和串口桥。此次采集跳过了 ROS graph，具体相机型号、配准深度、雷达话题、TF 发布者和底盘机械模式仍待现场核对 |

实机包使用 catkin、`rospy` 和 Python 2.7。WSL 仿真继续使用 ROS 2 Jazzy、SLAM Toolbox 和 Nav2。

## 第一步，在车上读取现有驱动

按车子原有方式启动底盘、雷达和相机，保留该终端。在加载相同 ROS 环境的新终端，从本仓库根目录运行以下命令。检查工具只读取已经运行的节点、话题和软件包。

```bash
sh tools/collect_limo_ros1_inventory.sh --ros-graph
```

如需确认默认话题确实有消息，运行 `sh tools/collect_limo_ros1_inventory.sh --topic-samples`。脚本先检查 master，再分别等待最多 8 秒接收 `/scan`、`/odom` 和 `/tf` 的两条消息。任何一项未收齐都会返回非零；如果驱动使用其他话题名，按上一步列出的名称检查。收到两条 TF 消息仍需核对具体坐标系和时间戳。

记录一个有发布者的 `sensor_msgs/LaserScan`、一个 `nav_msgs/Odometry`、底盘实际订阅的 `geometry_msgs/Twist`。再看彩色图、与彩色图对齐的深度图和对应的 `sensor_msgs/CameraInfo`。USB ID 不能确定图像话题或深度是否已经配准。检查 `rosrun tf tf_echo odom base_link`，确认只有一个节点提供这段变换。项目使用 `map → odom → base_link`，传感器的真实 frame 应通过 TF 连接到车身。

## 第二步，构建并试跑静止建图

车上如已有正在使用的松灵 catkin 环境，先按平时方式加载它。在新 shell 中可先执行 `source /opt/ros/melodic/setup.bash`，再加载已有车载工作空间。第一次从项目仓库根目录运行：

```bash
repo_dir="$PWD"
mkdir -p ~/limo_maze_ros1_ws/src
ln -s "$repo_dir/ros1/limo_maze_ros1" ~/limo_maze_ros1_ws/src/limo_maze_ros1
cd ~/limo_maze_ros1_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python2.7
source devel/setup.bash
roslaunch limo_maze_ros1 melodic_maze.launch
```

以前已经建立符号链接的工作空间可直接重新构建。默认只启动 GMapping 和目标标注服务。打开 RViz，Fixed Frame 选 `map`，添加 Map（`/map`）、LaserScan（实测话题）和 MarkerArray（`/limo_maze/target_markers`）。按车上已有的遥控流程低速移动，可在新终端手动保存当前地图和标注：

```bash
source ~/limo_maze_ros1_ws/devel/setup.bash
rosservice call /limo_maze/save_annotated_map "{}"
```

如果车上没有发布 `odom → base_link`，且里程计和 IMU 均有数据，可给项目 launch 加 `start_odom_ekf:=true` 让 EKF 提供它。已有其他节点提供此 TF 时使用默认值。GMapping 单独发布 `map → odom`，项目入口应在出厂独立建图或 AMCL 节点退出后启动。若实际话题不同，用 `scan_topic:=...`、`odom_topic:=...`、`imu_topic:=...`、`cmd_vel_topic:=...` 覆盖。

## 第三步，验证相机再启用自主探索

正式物品还未确定，先用红色替身。检测器接受同分辨率、同一 RGB 光学 frame 的已校正彩色图（rgb8/bgr8）、已配准深度图（16UC1 毫米或 32FC1 米）和带时间戳的 RGB CameraInfo。检查光学 frame 到 `map` 的 TF；配准和内参来自车上的相机驱动。以下交互从车上录入真实话题名，无需猜测型号。先结束上一次项目 launch，保留底盘和传感器驱动。

```bash
source ~/limo_maze_ros1_ws/devel/setup.bash
read -rp '已校正的 RGB 话题: ' RGB
read -rp '已对齐到 RGB 的深度话题: ' DEPTH
read -rp 'RGB CameraInfo 话题: ' INFO
camera_args=(red_detector:=true rgb_topic:="$RGB" aligned_depth_topic:="$DEPTH" camera_info_topic:="$INFO")
roslaunch limo_maze_ros1 melodic_maze.launch "${camera_args[@]}"
```

把红色替身放到车前，在另一个同环境终端运行 `rostopic hz /limo_maze/processed_frame` 查看有效图像是否持续处理，运行 `rostopic echo -n 1 /limo_maze/target_observation` 查看相机坐标。默认同一目标在 3 秒内获得至少 3 个不同采集时刻的观测，经 TF 转为地图坐标后在 0.25 m 内合并。确认 RViz 标记的位置、前后和左右方向与现场一致。

确认机械模式为四轮差速、里程计与雷达正常、导航输出接到底盘且遥控已释放后，结束上一次项目 launch，在刚才定义了 `camera_args` 的同一终端执行：

```bash
roslaunch limo_maze_ros1 melodic_maze.launch autonomous:=true "${camera_args[@]}"
```

项目自带四轮差速初始参数，默认线速度上限为 0.15 m/s；首次上车仍需核对实际车身轮廓、走廊净空和速度。自带参数使用 move_base 的 Navfn 全局规划和 TrajectoryPlannerROS 局部规划，不依赖松灵仓库的目录结构。旧入口 `online_mapping.launch enable_navigation:=true` 仍可独立启动厂商配置供单点导航。只做几何探索时可省略 `camera_args`。以后替换检测器时，向 `/limo_maze/target_observation` 发布带采集时间、源 frame 和米制 XYZ 的 `geometry_msgs/PointStamped`。外部检测器若也在每个有效帧后发布 `/limo_maze/processed_frame`（`std_msgs/Header`），可设置 `require_perception:=true`。

### 小车何时停车，结果存在哪里

任务只通过 move_base Action 发目标。它从与车体相连的已知自由格选择靠近未知边界、具备车体净空的目标。默认至少 1 平方米的自由区域，连续 3 个新地图时间戳均无待探边界，才进入完成检查。有边界但找不到安全候选、传感器中断、导航丢失或超时均会写明中止原因。启用红色检测时，任务同时监测有效图像心跳。完成时通过新里程计样本确认停车，然后请求标注服务保存。

默认输出在 `~/limo_runs/ros1/`，可用 `output_dir:=...` 修改。任务报告名为 `mission-*.json`。报告内的 `bundle_directory` 指向本次 `map.pgm`、`map.yaml`、`targets.json` 和可直接打开的 `annotated.svg`。`targets.json` 的坐标系为 `map`，单位米。地图闭合和已确认目标的记录只说明已观测的区域和物品，完整视觉覆盖与正式物品精度仍需单独验证。重新开始 SLAM 会话时一起重启项目 launch，以隔离目标坐标。

### 验证范围

开发侧在 Ubuntu 18.04 的 amd64 容器中使用 ROS 1 Melodic、Python 2.7.17 构建。完整入口测试用合成激光、里程计、TF 和 RGB-D 驱动真实的 GMapping 1.4.1 和 move_base 1.16.7，验证封闭单室建图、红色目标投影、停车与导出。单室从原地可观测，无需发送探索目标。另用真实 ROS actionlib 和模拟导航服务器验证前沿目标派发、相机心跳中断取消及停车。真实 aarch64 小车的传感器配准、运动、迷宫覆盖和标注误差待测。

## 使用 Python 采集通用清单

`tools/collect_limo_inventory.py` 可以收集最小环境信息。此报告描述运行脚本的机器。

在实际小车的 Linux 终端运行，使用系统 Python 3.6 或更高版本，无第三方 Python 依赖：

```bash
python3 tools/collect_limo_inventory.py --output limo-inventory.json
```

文件必须是新路径，父目录须已存在。工具拒绝覆盖；省略 `--output` 时只向 stdout 输出 JSON。命令缺失、权限不足、文件不存在及查询超时分别记录 unknown/error，不把没有结果解释成小车没有该设备。勿将本项目早期 `probe_environment.py` 的默认 ROS graph 行为与本工具混淆。

默认采集内容：

- `/etc/os-release` 的 ID、VERSION_ID、PRETTY_NAME，以及 CPU 架构。
- `/proc/device-tree/model` 型号，不读取设备树 serial-number。
- 仅一个环境变量 `ROS_DISTRO`；未 source ROS 时可能为空。
- `/opt/ros` 下发行版目录名，仅代表安装痕迹。
- Debian 包数据库中 ROS、LIMO、RealSense/Orbbec/Astra/UVC 及常见雷达包的已安装版本。源码工作空间、pip 包和 ROS overlay 版本不在此范围内，不能凭清单保证相机驱动兼容。
- 基本 `lsusb` 的 VID/PID 与厂商/产品标签；不使用 `-v`/`-D` 查询序列号，不访问串口。WSL 未透传 USB、非 USB 相机或雷达都可能不出现在这里。

不查询用户名、主机名、IP、MAC、序列号、完整环境或凭据；不会启动驱动、修改参数、发送运动指令。命令 stderr 不写入报告。为识别 WSL，只检查 kernel release 是否含 microsoft，不保存完整 kernel 字符串；WSL 报告明确标为 `wsl_development_environment`。报告的 `excluded` 指这些身份字段没有被主动查询，不是任意文本的自动脱敏保证：设备产品标签和可选 ROS 名称可能包含用户自己写入的标识。

## 可选 ROS 2 graph

默认不访问 ROS graph。若需要现有驱动节点/话题名，在已按实际设备正常流程配置 ROS 环境的终端显式运行：

```bash
python3 tools/collect_limo_inventory.py --ros-graph --output limo-inventory-with-graph.json
```

工具先分别检查当前 `ros2 node list --help` 与 `ros2 topic list --help`，只有确认支持 `--no-daemon` 和 `--spin-time` 后，才执行：

```bash
ros2 node list --no-daemon --spin-time 1
ros2 topic list --no-daemon --spin-time 1
```

2026-10-28 已用本机 Jazzy CLI help 核准这两项参数；其 help 明确 `--no-daemon` 不启动也不使用已有 daemon。工具不会执行 daemon 子命令，不自动 source 工作空间，也不进行 ROS 1 master 查询。显式 graph 查询会建立短暂 DDS discovery 参与者，返回当前 shell 所在 discovery 范围的节点/话题名；它们可能属于其他设备，空列表也不证明没有驱动。报告保留 ROS 名称，不保留 CLI 的任意诊断行。

每条外部命令最多 4 wall 秒，所有外部命令共享 25 wall 秒预算；超时停止该命令，剩余不足时跳过后续命令。读取固定系统文件和写 JSON 的本地文件操作不属于硬实时超时保证。

## 验证与下一步

```bash
python3 -m unittest discover -s tests -p test_limo_inventory.py -v
```

测试覆盖默认不访问 graph、环境变量白名单、命令缺失与超时、总预算、CLI 安全参数验证、输出拒绝覆盖、USB/包解析及 WSL 标识。WSL 上试跑只能证明开发机可运行工具，不能回答实车型号；需将脚本放到实际小车执行，再结合清单和设备标签确认 ROS/相机/雷达，之后才选择相应 bringup 与检测方案。

## 四轮差速小迷宫实测

车上开启雷达、底盘、彩色与原生深度图后，启动外部 YOLO 桥向 `/coke_can/detections` 发布带原始 RGB 帧时间戳的检测结果。运行 `roslaunch limo_maze_ros1 melodic_maze.launch can_detector:=true` 可在静止时验证深度投影和地图标注。实车的 YOLO 服务运行在 Mac 上，车载 ROS 负责深度配准、坐标变换、建图和导航。

在同一场地启动导航时，使用 `autonomous:=true small_maze:=true can_detector:=true`。这组参数采用 0.21 m 规划净空、0.12 m/s 前进速度上限、150 s 单目标时限和 1500 s 任务时限。实测中前沿探索在起点附近重复选点，随后通过 move_base 补设通道和末端观测点。停车后调用 `rosservice call /limo_maze/save_annotated_map` 可保存栅格地图、目标坐标和标注图。该次试验以 122 次关联观测确认一个罐子，仍有 6 个空闲格与未知区相邻。
