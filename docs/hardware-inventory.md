# LIMO 实机环境检查与接入

用户反馈车载系统可能为 Ubuntu 17.04。ROS 1 Lunar 曾支持这个系统，实际安装的 ROS 和驱动要从车上读取。开发机的 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic 用于仿真。[ROS 官方支持平台](https://github.com/ros-infrastructure/rep/blob/master/rep-0003.rst#lunar-loggerhead-may-2017---may-2019)

## 先在小车上确认环境

进入小车平时运行 ROS 的终端，在仓库根目录执行下面的命令。也可以只把脚本复制到车上，用 `sh collect_limo_ros1_inventory.sh` 执行。脚本只需要系统 shell 和常见 Linux 命令，输出到终端。

```sh
sh tools/collect_limo_ros1_inventory.sh
```

先看 `[System]` 下的系统和架构，以及 `[ROS environment]` 中的 `ROS_DISTRO`、`ROS_VERSION` 和 `/opt/ros` 目录。如果环境变量为空，可能是当前终端还没加载车上的 ROS 环境。按车子原有流程加载对应的环境后，可执行 `rosversion -d` 复核。脚本也列出 USB 设备和部分已安装的 Debian 包；出厂镜像通过源码安装的驱动可能只在 catkin 工作空间里。

如果车上已经启动了 ROS 1 master 和原有驱动，再运行下面一条。它通过 `rosnode list` 和 `rostopic list -v` 列出节点、话题、类型和发布者数量。master 不可达时会报告失败，前面的本机清单仍可查看。

```sh
sh tools/collect_limo_ros1_inventory.sh --ros-graph
```

第一次联调需要四类信息：系统及 ROS 发行版、底盘机械模式、激光与里程计话题、相机型号及 RGB/深度/CameraInfo 话题。话题名称有命名空间时，以车上输出为准。可在已加载出厂环境的终端运行 `rospack find limo_bringup` 定位源码安装的松灵启动包。

## 确认 ROS 1 后，先接通在线建图

仓库提供独立 catkin 包 `ros1/limo_maze_ros1`，供已经启动底盘和雷达的四轮差速 LIMO 使用。先单独加载车上已有的 ROS 1 和松灵工作空间。下面的命令从本仓库根目录执行，创建一个单独的 catkin 工作空间；首次建立符号链接即可。

```bash
repo_dir="$PWD"
mkdir -p ~/limo_maze_ros1_ws/src
ln -s "$repo_dir/ros1/limo_maze_ros1" ~/limo_maze_ros1_ws/src/limo_maze_ros1
cd ~/limo_maze_ros1_ws
catkin_make
source devel/setup.bash
roslaunch limo_maze_ros1 online_mapping.launch
```

默认只启动 GMapping。它使用激光和里程计 TF，发布 `/map` 和 `map → odom`。默认激光话题为 `/scan`，车上的话题名不同时用 `scan_topic:=实际话题名` 指定。底盘及雷达侧需已经提供扫描、`base_link → 激光帧` 和唯一的 `odom → base_link`。可用 `rosrun tf tf_echo odom base_link` 检查该变换，用 `rostopic info /tf` 配合车上的 launch 核对发布者。若出厂底盘关闭了里程计 TF、且尚无其他发布者，可在 `/odom` 与 `/imu` 均可用时选择 `start_odom_ekf:=true`，由 EKF 提供这段 TF。[松灵 GMapping 配置](https://github.com/agilexrobotics/limo_ros/blob/master/limo_bringup/launch/limo_gmapping.launch)

单独建图时可在 RViz 把 Fixed Frame 设为 `map` 并显示 `/map` 和激光，按车上已有遥控流程低速移动，观察走廊与墙面是否随着运动正确成图。需要保存此次手动建图结果时，在已加载环境的新终端执行 `rosrun map_server map_saver -f ~/limo_trial_01`；每次试验换用新文件名前缀。

确认建图和里程计工作后，结束上一次项目 launch，再以 `enable_navigation:=true` 启动同一入口，可按需加上此前选定的 EKF 参数。此模式增加接收地图坐标目标的 `move_base`，等待上层发送目标。默认使用松灵差速配置，需按实际底盘确认 footprint、速度、雷达话题和 TF。项目启动包与出厂的建图、AMCL 或整套导航 launch 应择一管理各个节点，避免重复发布定位 TF。[上游配置核查](upstream-audit.md)

### 自主任务的移植范围

| 功能 | 当前实现 | ROS 1 实车下一步 |
|---|---|---|
| 建图与单目标导航 | 已提供 GMapping 和可选 move_base 的启动入口 | 验证里程计、激光、TF；在实际迷宫检查建图、目标到达和取消 |
| 全图探索与停车 | ROS 2 任务管理器通过 Nav2 的 `NavigateToPose` 选择与执行前沿目标 | 移植任务状态机的 ROS 接口，使用 `actionlib` 和 `move_base_msgs/MoveBaseAction` 发目标、接收结果并确认取消和停车 |
| 目标识别与地图标注 | ROS 2 仿真从 RGB-D 定位红色替身，多帧确认后导出地图和目标坐标 | 对接实际相机、内参、对齐深度和时间戳，在图像采集时刻将目标从相机坐标变换到 `map`，核验实物标注误差 |

前沿选择、重复目标合并、图像时间戳和地图坐标的约定都可沿用。现有 Python 任务包依赖 `rclpy`，部分算法代码使用 Python 3.10 类型语法，移植时要根据车上 Python 版本选择运行环境。当前 ROS 1 入口尚待真车验证，完整的自主建图标注任务目前在 ROS 2 仿真端实现。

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
