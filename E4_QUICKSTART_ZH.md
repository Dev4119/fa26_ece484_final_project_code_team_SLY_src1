# GEM07 实车操作

## 十分钟现场测试

在 GEM07 图形桌面使用 GNOME Terminal。更新后先执行一次：

```bash
cd ~/sly_public && git pull --ff-only && bash scripts/e4.sh build
```

| 现场任务 | 在仓库目录执行 | 操作 |
|---|---|---|
| 自主驾驶短测，同时保存终端日志与融合录包 | `bash scripts/e4_quick_test.sh` | 确认 record 窗口持续写入，stack 当前显示 `AWAIT_OPERATOR`，车辆静止、空挡、前方可通行，再在 enable 窗口输入 `ENABLE`。该窗口 Ctrl+C 请求停车。 |
| 用方向盘和踏板手动跑圈，同时记录 SLY 纯感知 | `bash scripts/e4_quick_test.sh record-lap` | 启动设备、fusion 录包和纯感知三个窗口。确认 record 持续写入、perception 显示 `INPUTS_FRESH` 后，手动开一两圈。 |

两种入口均默认使用 night 和 cuda-private。傍晚使用 v3 时在命令末尾加 `v3`。切换模式前先停稳、退出上一组进程。停车后让录包多录几秒，在 record 窗口按 Ctrl+C，等到 `Finalized` 再退出其他窗口。将启动时显示的整个 `results/e4/auto_*` 或 `results/e4/manual_*` 目录复制到笔记本，里面有版本、各终端日志、会话事件和完整录包分卷。手动模式由驾驶员控制，记录实测车速、挡位和方向盘反馈。

## Milestone 4 · GEM07 四终端

每个终端先执行 `cd ~/sly_public`。更新后执行一次 `git pull --ff-only && bash scripts/e4.sh build`。首次使用 GPU，先按下方“GPU 快速处理”验证两类模型。

| 终端 | 执行命令 | 现场看什么 |
|---|---|---|
| 1 设备 | `bash scripts/e4.sh devices` | OAK、Ouster 和 PACMod 各话题的频率与消息年龄。已有发布者会显示 `REUSE`。可用 `devices camera ouster` 只启动指定驱动。 |
| 2 感知与任务 | `bash scripts/e4.sh stack --model v3 --device cuda-private` | 显示配置、模型、设备、当前任务和首个未就绪原因。默认等线起步、终端许可，启动时保持未使能。 |
| 3 手动录包 | `bash scripts/e4.sh record vision` | 自选开始时机，Ctrl+C 保存当前包。下一次录制会新建目录。 |
| 4 驾驶许可 | `bash scripts/e4.sh enable --terminal` | 在驾驶位确认车辆静止、空挡、车道有效、前方可通行，且所选 LiDAR 模式已就绪。终端二显示 `WAIT_STABLE_LANE` 时继续等待。同一车道的有效结果连续覆盖至少 1 秒、至少 3 个不同采集帧，且其他条件就绪后，才显示 `AWAIT_OPERATOR`。看到该提示后，在本机前台运行此命令，Ctrl+C 请求停车。 |

驾驶员须能踩刹车接管。许可终端断开或停更超过 0.35 秒会请求停车。也可在另一终端运行 `bash scripts/e4.sh stop`。车辆停稳、回空挡并禁用后，再结束终端二和终端一。实车两圈终点由操作员停车。

### 只用 LiDAR 测 STOP 牌距离

在封闭、由驾驶员确认前方通行的 GEM07 试验中，终端 2 可直接运行：

```bash
bash scripts/e4.sh stack --model v3 --device cuda-private --lidar-mode stop-range
```

此模式用彩色画面找 STOP 牌，用 Ouster 点云量牌距。路面回波、路径内障碍和行人均不参与自动净空停车，由驾驶员观察并制动。连续看到近处红色 STOP 牌却取不到可靠牌距时，任务显示 `WAIT_STOP_RANGE` 并请求零速。Ouster 断流、人工接管和许可中断仍会停车。夜间将 `--model v3` 改为 `--model night`。终端 1、3、4 操作相同。

GEM07 的 `stack` 默认采用 `stop-range`。Ouster 提供 STOP 牌距，驾驶员判断前方通行。需要路径点云净空检查时显式传 `--lidar-mode clearance`。启动横幅和 `model_manifest.json` 均记录本次选择。

**行驶中怎样恢复。** 同一图像的状态、路径和请求超过 0.5 秒仍未齐备，旧结果即过期。看 `/sly/control/status` 的 `reason`、`lane_missing`、`observation_age_s` 和 `session_alive`。在 `WAIT_LANE_RECOVERY` 保持原许可终端运行。最近可靠观测后的 20 秒内，三个不同采集帧的车道身份和近场方向一致，系统可恢复跟踪。到达 `WAIT_REAUTHORIZE` 后，等车停稳、空挡、输入恢复并显示 `AWAIT_OPERATOR`，在原会话重新执行 `bash scripts/e4.sh enable --terminal`。人工接管或关键硬件故障需要解除故障并重新进行使能检查。

**先记录实车转弯。** 官方手柄驾驶时，在感知终端执行 `bash scripts/e4.sh perception --model night --device cuda-private --diagnostics`，录包执行 `bash scripts/e4.sh record fusion --add /joy`。检查 `/sly/lane/cache_preview` 的原路径、运动补偿路径、参考时间、位移和航向变化，对照实测车速、挡位、方向盘角和 IMU 的坐标系。车端主动缓存需要这辆车的运动误差界；未完成校核时，预览可以记录，主动模式在路径失效时等待重获。缓存每次最多 3 秒或 0.6 米，缓存速度上限 0.1 m/s。

`WAIT_STOP_DETECTOR` 表示 STOP 检测输出过期。`WAIT_STOP_RANGE` 表示近牌需要进一步测距。车辆等待时继续接收新证据。若车道身份重新编号，`LANE_IDENTITY_RECONFIRM_REQUIRED` 表示仍在等原车道证据。20 秒窗口结束后，车辆静止、空挡且重新就绪时，可在同一会话再次运行 `bash scripts/e4.sh enable --terminal`。行人／锥桶结果超时会显示 `STALE_AUX_DETECTION`。

### 官方手柄驾驶，同时运行 SLY 感知
车辆停稳后退出主动 `stack` 或 `session`，关闭已单独启动的 DBW 和 joy。在四个终端各自执行 `cd ~/sly_public`。

**终端 1 · 官方手柄与 PACMod**

```bash
source /opt/ros/humble/setup.bash
source "${SLY_DRIVER_WS:-$HOME/gem_ws}/install/setup.bash"
export VEHICLE_NAME=e4
ros2 launch basic_launch dbw_joystick.launch.py
```

**终端 2 · 前置相机与 LiDAR**

```bash
bash scripts/e4.sh devices camera ouster
```

**终端 3 · 车道、中心线、STOP 牌距、行人与锥桶**

```bash
bash scripts/e4.sh perception --model v3 --device cuda-private --diagnostics
```

夜间可选 `--model night`。已验证的车载 GPU 环境可用 `--device cuda-local`，CPU 采集可用 `--device cpu`。SLY 在此模式只发布感知结果，由官方手柄独占执行器。停车、换挡、使能均走官方手柄流程。模型加载成功且收到传感器和感知输出后，终端 3 显示 `INPUTS_FRESH`。

**终端 4 · 按需开始和结束录包**

```bash
bash scripts/e4.sh record fusion --add /joy
```

Ctrl+C 结束当前录包。录包保存 OAK、Ouster、车道、检测、手柄输入，以及官方 PACMod 发布的速度、转向等命令和反馈。此次行驶由驾驶员控制，分析时按采集戳对齐手柄、实测反馈和 SLY 路径。

### 模型、模式及录包

- 夜间模型用 `stack --model night --device cuda-private`。已有车载环境通过预检时选 `--device cuda-local`。CPU 驻车观察用 `stack --observe --device cpu`，可加 `--model night`。
- 给 `stack` 添加 `--diagnostics` 可记录压线估计、可观测范围、净空和时序。GEM07 使用 `--start-mode wait_lane`。Highbay 的无标线起步实验由仿真笔记本运行 `bash scripts/m4_highbay.sh debug_straight results/debug_start_01`，需要航向和里程计。
- 三档录包均支持 `--add /话题`、`--exclude /话题`，可以重复。例如 `bash scripts/e4.sh record fusion --exclude /ouster/imu`。

| 录包命令 | 内容 |
|---|---|
| `bash scripts/e4.sh record lite` | 车道、中心线、控制、对象与牌距、任务状态、PACMod 命令和反馈 |
| `bash scripts/e4.sh record vision` | lite 加原始 RGB、CameraInfo |
| `bash scripts/e4.sh record fusion` | vision 加 Ouster 点云、可用 TF 和 Ouster IMU |

终端三显示订阅、写入速率、剩余空间和保存位置，结束时显示实际消息数。磁盘余量降至 2 GiB 时单独结束录包。设备照常提供点云，终端二持续保存 `results/e4/gem07_*/events.jsonl`、配置和分节点日志。

### 旧的一键会话

仍可使用 `bash scripts/e4.sh session --permit terminal` 自动启动设备、感知、适配器和分卷录包，显示 `RECORDING` 后在另一终端执行 `enable --terminal`。使用一键会话时先结束同一 ROS 域中的独立 stack 和其他主动适配器。一键会话的录包就绪检查沿用旧行为。长按空格用 `session --permit keyboard` 搭配 `enable --keyboard`，手柄许可用 `session` 搭配 `enable`。

### CPU、夜间模型与 GPU 快速处理

先在项目根目录驻车执行 `bash scripts/e4.sh diagnose-session --device cuda-local`。看到 `OBJECT_FORWARD_OK` 就可在启动会话时加 `--device cuda-local`。

**若仍报 `libcublasLt.so.12`，用普通用户执行一次：**

```bash
bash scripts/e4.sh repair-gpu
```

该命令从官方源下载 Torch 2.7.1、TorchVision 0.22.1 对应的 CUDA 12.8 wheels 和依赖，把 cuBLASLt 12、cuDNN 和 YOLO 装到用户目录下的独立环境。本次安装后约占 7 GiB；首次联网下载、解包还需临时空间，安装前可用 `df -h ~ /tmp` 查看用户目录和临时目录的可用空间。脚本同时验证 ROS 接口、v3 和 night 的 GPU 前向、NMS、两份 YOLO 和 ROI。看到 **`GEM07_GPU_READY`** 后，终端二使用：

```bash
bash scripts/e4.sh stack --device cuda-private
```

终端四使用 `enable --terminal`。可先用 `stack --observe --device cuda-private` 检查实际帧率和延迟，夜间模型再加 `--model night`。重新检查已安装的环境用 `diagnose-session --device cuda-private`。修复日志默认在 `~/.local/share/sly-gem07/cu128-py310/repair.log`；设置了 `XDG_DATA_HOME` 或 `SLY_GPU_ENV` 时以脚本打印的路径为准。传感器与 PACMod 继续使用车载环境。

上次 A4000 能被枚举，Torch 报告 cu117，但实车 GPU 前向请求了 12 版库。现有日志无法确定具体请求方。不要把 11 版库软链接为 12 版。若报驱动无法访问，用户目录的库无法修复系统驱动；保留日志交给车辆管理员。CPU 观察仍用 `bash scripts/e4.sh stack --observe --device cpu --model night`。[PyTorch 官方版本组合](https://pytorch.org/get-started/previous-versions/)

车载 Python 3.10 需要 `torch`、`torchvision`、`ultralytics`（项目验证版本 8.3.203）、`cv_bridge` 和 `pacmod2_msgs`。已有解释器可用 `SLY_PYTHON` 指定，官方工作区默认为 `~/gem_ws`。配置与故障定位见 [GEM07 配置](src/sly_lane_following/config/e4_gem07.yaml) 和 [排障指南](E4_AI_HANDOFF_ZH.md)。

## 旧版车道跟随与分终端调试

观察模式不要求运行joy：未按手柄或缺少手柄消息仅记录为 `operator_permission`（HELD/RELEASED/INPUT_STALE），不再覆盖主要故障。`operator_permission_required: False` 表示仅观察；本节独立的旧版 drive 入口使用持续手柄许可。Milestone 4 键盘许可由上方 session 提供。CAN和反馈故障检查不变。

本版 `bash scripts/e4.sh drive` 在硬件配置未验证时进入 `UNVERIFIED_OBSERVE`：进程继续接收反馈，状态显示 `dry_run: True`，不创建执行器命令发布者，`enable` 被拒绝。中心线恢复或运行中修改YAML均不会自动转为主动模式；现场验证完成后需重新启动。原生主动入口仍默认拒绝未验证配置。

更新：2026-11-18。个人公开仓库目录：`~/sly_public`；车载 Ubuntu 22.04 / ROS Humble。默认仍为 ENet v3；可选 `night` 扩容候选（仅验证合成低光，未验证真实夜间驾驶）。本版更新离线分段质量与身份交接；有限缓存已接入Highbay仿真，但下面的实车入口尚未接入这套交接与续行策略。实车自主车道跟随尚未验收。

各终端的**快捷脚本与原生命令二选一，不要同时执行**。已有相机、DBW或同名节点正在运行时不重复启动。遇到问题，把 [AI排障交接文档](E4_AI_HANDOFF_ZH.md) 和完整终端输出交给网页版ChatGPT。

## 1. 拉取与构建

首次部署（保留旧项目，不覆盖现场修改）：

```bash
git clone https://github.com/learningintheworld/fa26_ece484_final_project_code_team_SLY.git ~/sly_public
cd ~/sly_public
bash scripts/e4.sh setup
```

`setup` 检查现有PACMod消息和真实GPU前向，成功后构建；不安装或升级Torch/CUDA、不新建venv、不启动车辆。v3与night权重均随普通Git文件下载，无需Git LFS或额外复制；night的同名JSON也必须保留。

后续更新：

```bash
cd ~/sly_public
git pull --ff-only
bash scripts/e4.sh build
```

更新后继续使用下方相同短命令；不会自动切换模型或启用驾驶。有本地修改冲突时保留现场修改，不强制reset。环境变化后重跑`setup`；`build`本身不做GPU验收。

只重新构建本地代码（不拉取更新）：

```bash
cd ~/sly_public
bash scripts/e4.sh build
```

构建时无需手动执行`unset`、`source`或`colcon`。脚本会清理旧ROS工作空间变量，加载Humble与官方驱动，再只构建本项目；不加载本项目旧安装层，不启动传感器或车辆控制。

## 2. 日常启动：每个终端复制一段

以下短命令自动加载环境，无需手动`source`。官方驱动默认`~/gem_ws`；如不同，先在各终端设置`SLY_DRIVER_WS`为实际目录。使用车载已有Python环境时先激活，或设置`SLY_PYTHON`为解释器绝对路径。

### 终端1：前置相机

```bash
cd ~/sly_public && bash scripts/e4.sh camera
```

### 终端2：PACMod驱动与车辆TF

```bash
cd ~/sly_public && bash scripts/e4.sh dbw
```

### 终端3：手柄输入

```bash
cd ~/sly_public && bash scripts/e4.sh joy
```

只读取手柄，不是官方手柄驾驶程序；不能与`pacmod2_game_control`同时控制执行器。

### 终端4：GPU感知与Pure Pursuit

```bash
cd ~/sly_public && bash scripts/e4.sh vision
```

默认命令使用v3。选择夜间扩容候选时，改为下面一条（**二选一**）：

```bash
cd ~/sly_public && bash scripts/e4.sh vision-night
```

GPU预检会实际加载所选模型并做一次前向，然后启动感知，只生成控制请求。启动日志会显示`v3`或`night`。night不做在线暗化，也不改变ROI、中心线或Pure Pursuit参数。

切换模型前先执行`stop`并确认车辆停稳，结束原感知节点（Ctrl+C），再启动另一模型；不要同时运行两个感知节点。重启会清空感知历史，不会自动启用驾驶。先用`observe`和`view`查看实际夜间图像。

仅停车观察/排障时，可结束GPU节点并改用v3 CPU：

```bash
cd ~/sly_public && bash scripts/e4.sh vision-cpu
```

night CPU排障替代命令：

```bash
cd ~/sly_public && bash scripts/e4.sh vision-night-cpu
```

CPU驾驶性能未验证；若`setup`仅因GPU失败未构建，可先`build`供CPU观察。两种模型和已知限制见[权重说明](models/README.md)。

### 终端5：观察车辆反馈，不控制执行器

```bash
cd ~/sly_public && bash scripts/e4.sh observe
```

### 终端6：查看识别图

```bash
cd ~/sly_public && bash scripts/e4.sh view
```

### 终端7：录制图像、状态与控制请求

```bash
cd ~/sly_public && bash scripts/e4.sh record
```

Ctrl+C结束录制并保存到`results/e4/`。bag包含执行器命令，不在连接实车的通信域中全包回放。

## 3. 现场验证后的启用与停止

先确认感知实时性、车辆反馈、转向、制动、换挡与手柄按钮，再按实测填写`e4_adapter.yaml`。未验证参数保持为空；当前实车速度上限0.2m/s。

**终端5：**结束`observe`，改为主动适配器：

```bash
cd ~/sly_public && bash scripts/e4.sh drive
```

**终端8：**车辆停稳、空挡、PACMod禁用，驾驶员按住已确认的使能按钮后启用：

```bash
cd ~/sly_public && bash scripts/e4.sh enable
```

正常停车：

```bash
cd ~/sly_public && bash scripts/e4.sh stop
```

保持适配器运行，等车辆实际停稳并完成空挡、禁用流程，再结束录制与其他进程。Ctrl+C或断开PACMod不能代替制动。

停稳、确认车道位置后，必要时重置感知（不会自动启用驾驶）：

```bash
cd ~/sly_public && bash scripts/e4.sh reset
```

## 4. 排障与可选传感器

DBW运行时，在新终端收集诊断报告：

```bash
cd ~/sly_public && bash scripts/e4.sh diagnose
```

诊断night候选时改用：

```bash
cd ~/sly_public && bash scripts/e4.sh diagnose-night
```

提供`results/e4_diagnostics/时间/report.json`与DBW日志；报告包含选定模型、权重哈希及其CPU/GPU前向结果。采集完成不等于检查通过。

Ouster、GNSS、Livox和纯手柄采集的原生命令见下方参考。它们不参与当前RGB车道跟随，无需为运行项目额外开启全部传感器。

## 5. 原生命令参考

日常优先使用上面的短命令；以下与快捷脚本二选一。先展开并执行公共环境，再选择对应命令。

<details>
<summary>展开：公共环境、传感器、感知与控制命令</summary>

### 公共环境：每个使用原生命令的新Bash终端执行一次

```bash
cd ~/sly_public
export SLY_RUN_PYTHON="$(command -v "${SLY_PYTHON:-python3}")"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION
source /opt/ros/humble/setup.bash
source "${SLY_DRIVER_WS:-$HOME/gem_ws}/install/setup.bash"
source ./install/local_setup.bash
export VEHICLE_NAME=e4
SLY_CONFIG="$PWD/src/sly_lane_following/config"
```

项目须已构建。沿用车载ROS通信域；不加载Jazzy或作业工作空间。下文用`SLY_CONFIG`缩短配置路径，不省略必需参数。

### 终端1：前置OAK相机

```bash
ros2 launch depthai_ros_driver rgbd_pcl.launch.py parent_frame:=oak_link
```

官方launch可能同时发布深度/点云，**本项目只读取RGB与CameraInfo**，不是RGB-D算法。

### 终端2：PACMod驱动与车辆模型

```bash
ros2 launch basic_launch dbw_only.launch.py
```

该launch同时启动车辆描述/TF与PACMod驱动，不必再启动`robot_description.launch.py`。

### 终端3：手柄输入

```bash
ros2 run joy joy_node
```

这里只发布`/joy`，供SLY读取使能/接管输入，**不是官方手柄驾驶控制器**。SLY主动控制时不能同时运行`dbw_joystick.launch.py`或`pacmod2_game_control`。

### 终端4：GPU感知与Pure Pursuit

先选择一组模型变量（二选一）：

```bash
SLY_MODEL=v3
SLY_VISION_CONFIG="$SLY_CONFIG/real_enet.yaml"
```

或夜间扩容候选：

```bash
SLY_MODEL=night
SLY_VISION_CONFIG="$SLY_CONFIG/real_enet_night.yaml"
```

然后GPU预检成功才启动：

```bash
"$SLY_RUN_PYTHON" scripts/e4_check.py gpu "$SLY_MODEL" && \
"$SLY_RUN_PYTHON" -m sly_lane_following.node --ros-args \
  -p use_sim_time:=false -p reliable_input:=false \
  -p config:="$SLY_VISION_CONFIG" \
  -p control_config:="$SLY_CONFIG/e4_pure_pursuit.yaml" \
  -p image_topic:=/oak/rgb/image_raw \
  -p camera_info_topic:=/oak/rgb/camera_info
```

产生识别图、路径和控制请求，不直接发布执行器命令。GPU失败时不自动转CPU。

CPU排障替代GPU节点，使用临时配置：

```bash
SLY_CPU_CONFIG="$(mktemp /tmp/sly_e4_cpu.XXXXXX.yaml)"
sed 's/^enet_device:.*/enet_device: cpu/' "$SLY_VISION_CONFIG" > "$SLY_CPU_CONFIG"
"$SLY_RUN_PYTHON" -m sly_lane_following.node --ros-args \
  -p use_sim_time:=false -p reliable_input:=false \
  -p config:="$SLY_CPU_CONFIG" \
  -p control_config:="$SLY_CONFIG/e4_pure_pursuit.yaml" \
  -p image_topic:=/oak/rgb/image_raw \
  -p camera_info_topic:=/oak/rgb/camera_info
rm -f -- "$SLY_CPU_CONFIG"
```

CPU实时驾驶性能未验证。若首次`setup`仅因GPU失败未构建，可先`build`供CPU观察。

### 终端5：只观察执行器适配器

先加载ROS/PACMod接口：

```bash
"$SLY_RUN_PYTHON" scripts/e4_check.py ros && \
"$SLY_RUN_PYTHON" -c 'from sly_lane_following.adapter import main; main()' --ros-args \
  -p platform:=e4 -p dry_run:=true \
  -p hardware_config:="$SLY_CONFIG/e4_adapter.yaml"
```

读取请求与车辆反馈，不发布执行器命令。

### 终端6：图像查看

```bash
ros2 run rqt_image_view rqt_image_view /sly/lane/debug_image
```

如需看原图，在另一个已加载环境的终端运行：

```bash
ros2 run rqt_image_view rqt_image_view /oak/rgb/image_raw
```

### 终端7：项目运行录制

Ctrl+C结束并保存：

```bash
mkdir -p results/e4
ros2 bag record -o "results/e4/run_$(date +%Y%m%d_%H%M%S)" \
  /oak/rgb/image_raw /oak/rgb/camera_info \
  /sly/lane/status /sly/lane/local_path /sly/control/request /sly/control/status \
  /pacmod/vehicle_speed_rpt /pacmod/global_rpt /pacmod/steering_rpt \
  /pacmod/brake_rpt /pacmod/shift_rpt /joy \
  /pacmod/global_cmd /pacmod/accel_cmd /pacmod/brake_cmd /pacmod/steering_cmd /pacmod/shift_cmd
```

只记录实际发布且订阅成功的话题。此bag包含控制命令，不能在接通实车执行器的通信域中全包回放。

### 可选传感器：Ouster、GNSS与Livox

这些传感器**不参与当前RGB车道跟随控制**。按车辆规程上电，下面每项单独一个新终端，先执行本参考的公共环境；读取车上官方e4配置，不手填IP或标定参数。

GNSS/INS：

```bash
ros2 launch basic_launch gnss.launch.py
```

顶部Ouster LiDAR（官方launch自动完成生命周期configure/activate）：

```bash
ros2 launch basic_launch ouster_driver.launch.py
```

前部Livox LiDAR（仅需要时启动）：

```bash
ros2 launch basic_launch livox_lidar.launch.py
```

不要同时运行`ros2 launch basic_launch sensor_init.launch.py`；它会联动启动多台传感器和角部相机，可能与以上独立进程重复。

只采集前置RGB、Ouster及GNSS时，可在录制终端用下面命令**替代**上面的项目录制。默认不录深度、OAK点云、角部相机或Livox：

```bash
mkdir -p results/e4
ros2 bag record -s sqlite3 --max-bag-size 1073741824 \
  -o "results/e4/sensors_$(date +%Y%m%d_%H%M%S)" \
  -e '^(/oak/rgb/(image_raw|camera_info)|/ouster/(points.*|imu|metadata)|/tf|/tf_static|/joint_states|/joy|/(.*/)?(navsatfix|twist_ins|twist_gnss|insnavgeod|pvtgeodetic))$'
```

GNSS话题按车载配置发布，正则允许命名空间前缀；没有发布的消息不会被补录。1GiB只限制单个分片，不限制总数据量。需要Livox时，在录制正则的最末`)$`之前加入`|/livox/(lidar|imu)`。

### 可选：官方手柄驾驶（替代SLY主动控制）

需要同时运行两套感知网络、中心线和录包时，使用上方四终端手柄流程。只在车辆停稳并按助教规程退出SLY主动控制后切换。先结束SLY适配器、独立DBW与独立joy节点，再在已加载环境的新终端运行：

```bash
ros2 launch basic_launch dbw_joystick.launch.py
```

此官方launch已包含PACMod驱动、joy输入和手柄控制器；不再同时启动终端2、3或SLY主动适配器。使能、换挡与接管按助教培训操作。

如果需要记录模型/TF，在另一个终端启动一次（本模式的手柄launch不包含它）：

```bash
ros2 launch basic_launch robot_description.launch.py
```

### 主动适配器（替换终端5的observe）

仅在第3节现场条件满足后使用：

```bash
"$SLY_RUN_PYTHON" scripts/e4_check.py ros && \
"$SLY_RUN_PYTHON" -c 'from sly_lane_following.adapter import main; main()' --ros-args \
  -p platform:=e4 -p dry_run:=false -p hardware_config:="$SLY_CONFIG/e4_adapter.yaml"
```

### 终端8：启用、停止或重置（按需单独执行）

启用：

```bash
ros2 service call /sly/control/enable std_srvs/srv/SetBool '{data: true}'
```

停车：

```bash
ros2 service call /sly/control/enable std_srvs/srv/SetBool '{data: false}'
```

停稳后重置感知：

```bash
ros2 service call /sly/lane/reset std_srvs/srv/Trigger '{}'
```

启停服务由适配器处理制动和换挡；不手工发布猜测的`/pacmod/*_cmd`数值。正常停止流程见第3节。

### 诊断

```bash
"$SLY_RUN_PYTHON" scripts/e4_diagnose.py --model v3
```

night模型将上面`--model v3`改为`--model night`。环境加载失败时改用`bash scripts/e4.sh diagnose`或`diagnose-night`，它能尽量记录缺失项。

</details>

命令核对来源：[项目启动脚本](scripts/e4.sh)、[官方basic_launch固定版本](https://github.com/UIUC-Robotics/gem_ws/tree/5afbd638d182b40d5300a38bd42e48df969fb42c/src/basic_launch/launch)。已核对源码，未在本次修改中执行实车命令。
