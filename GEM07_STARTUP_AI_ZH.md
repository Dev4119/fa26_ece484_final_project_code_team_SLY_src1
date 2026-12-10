# GEM07 直道起步｜AI 阅读与进度交接

更新于 2026-12-09。核对的本机代码为 `d14e4e8`。GEM07 上次运行的提交须用车端记录另行核对。

## 当前目标

第一阶段只回答一个问题：在有清晰标线的直道上，能否从静止、人工许可，一直走到 SLY 自主给出指令、实车开始前行，再按请求停车？现场请保留起步前后的时间线。整圈跟踪、弯道交接及 STOP 停车属于第二阶段。当前入口和验证记录见下方“模块拆分后的运行与验收”。旧版起步失败记录保留作对照。

## 已知证据

- 用户已在 GEM07 用官方手柄完成驾驶。官方 GNSS Pure Pursuit demo 尚未试跑。手柄成功说明当时的手柄线控链可用，SLY 的自动起步链须单独核对。
- 12 月 3 日上午终端出现“使能请求已接受 → WAIT_LANE → STOPPED / STALE_LANE”，随后许可终端报告 Broken pipe，重试时 Connection refused。最早明确记录的是完整车道结果过期。旧日志没有同步的三条车道消息、PACMod 输出和实测车速，无法判定具体哪条消息迟到、是否进入前进挡或是否已发油门。当前代码已有针对车道延迟的恢复分支，部署版本需要核对。
- 12 月 3 日下午主包来自人工驾驶。57.535–85.902 秒连续 309 条已记录的路径满足回放的起步几何对齐条件，可作为输入正常的对照段。该包未记录主动驾驶的控制请求和适配器状态，无法复原上午的启动链。几何对齐也不能代替车辆从静止起步的验收。
- 主包读取内置 NVMe 上的 `/mnt/Data/01_Projects/ECE484_GEMe4/data/record_fusion_20261203_163756_097684/bag`。仅迁移了五份分析产物，迁移前后 SHA-256 一致。[回放叠加视频](results/milestone4_stop_sign/gem07_20261203_manual_replay/gem07_manual_overlay.mp4) · [逐帧数据](results/milestone4_stop_sign/gem07_20261203_manual_replay/lane_evidence.csv) · [运动时间线](results/milestone4_stop_sign/gem07_20261203_manual_replay/motion_timeline.png) · [弯道关键帧](results/milestone4_stop_sign/gem07_20261203_manual_replay/turn_loss.jpg) · [其他关键帧](results/milestone4_stop_sign/gem07_20261203_manual_replay/other_losses.jpg)

## d14e4e8 的模块边界（改造前）

| 职责 | 当前 GEM07 程序 | 可单独验证的范围 |
|---|---|---|
| 车道线识别 | ENet 在视觉节点内处理相机帧 | 纯感知模式能看输出。尚无独立的分割节点向中心线节点提供边界 |
| 中心线预测 | 与 ENet 在同一进程，按同帧边界身份、可用侧和宽度生成路径 | 有路径、无路径及几何拒绝可从状态和路径检查。节点随视觉节点启动 |
| Pure Pursuit | 在视觉节点内把路径转换为目标和控制请求 | 算法可在测试中调用。实车入口缺少可独立启动、订阅外部参考路径的跟踪节点 |
| 目标识别 | YOLO 在单独的对象节点运行 | 可单独检查检测结果。主动任务还检查 STOP 分支与扫描的新鲜度，stop-range 模式也检查扫描时间 |
| 任务与执行器 | m4_adapter 同时负责组帧、任务状态与对 PACMod 的输出 | 适配器按同一采集时间配齐请求、路径、状态。终端 enable 提供驾驶许可，未提供键盘调速和转向 |

[会话入口](scripts/e4_session.py) · [视觉节点](src/sly_lane_following/sly_lane_following/node.py) · [任务适配器](src/sly_lane_following/sly_lane_following/m4_adapter.py) · [状态机](src/sly_lane_following/sly_lane_following/m4_mission.py) · [执行器顺序](src/sly_lane_following/sly_lane_following/adapter.py)

## 旧版起步断点（适用于原三话题适配器）

| 顺序 | 要看到的证据 | 缺少时先查 |
|---|---|---|
| 1 | 启动版本、节点、相机与设备数据均可辨认，只有选定程序发执行器指令 | 驱动、话题和发布者 |
| 2 | 同一采集时间的路径、状态和控制请求都到达，起步窗口完成，显示 AWAIT_OPERATOR | 分清“没有图”“路径无效”“有路径、三条没收齐或已过期” |
| 3 | 人工许可被接受，WAIT_LANE 后取得连续对齐的路径，任务开始给出正速度 | 区分许可前的稳定窗口和许可后的对齐计数。当前许可前至少 1 秒及 3 帧，许可后对齐计数重新开始 |
| 4 | 线控 e4_state 依次经过 ENABLING、BRAKING、SHIFTING、DRIVING | 看 PACMod 的使能反馈、制动反馈、前进挡实际反馈，并保留首个超时。与上行任务状态分别读取 |
| 5 | 正速度请求、松制动、油门命令、有效实测车速从零上升，最后停车 | 只在前几项均成立且车仍静止时排查纵向输出与实际响应 |

早期 0.2 m/s 配置在静止时的归一化油门最高为 0.12。当前 GEM07 的速度请求上限为 0.4 m/s。双侧直道、实测车速仍为零且请求达到上限时，起步油门为 0.6 × 0.4 = 0.24。官方说明给出 e4 克服静摩擦约需 0.2 的经验值。具体车辆响应应结合油门、制动和速度反馈判断。[车辆配置](src/sly_lane_following/config/e4_gem07.yaml) · [官方线控说明](https://github.com/UIUC-Robotics/gem_ws/blob/main/src/basic_launch/docs/dbw_instructions.md)

## 改造前的官方对照与讨论记录

1. 老师建议分别测试默认手柄和官方 Pure Pursuit，并保证同一时刻只有一套程序控制 PACMod。后者用 GNSS/INS 和路点，可隔离视觉依赖；使用前核对当前场地路线、定位和测试速度。按现场条件使用官方说明。[老师原帖](https://campuswire.com/c/G70BCCBCC/feed/198) · [官方排障](https://github.com/UIUC-Robotics/gem_ws/blob/main/src/basic_launch/docs/troubleshooting.md) · [官方 Pure Pursuit](https://github.com/UIUC-Robotics/gem_ws/tree/main/src/vehicle_drivers/gem_gnss_control)
2. 优先把上述起步证据串成一条时间线，能从一次尝试看出最早缺失的指令或反馈。先确认这一层是否已足以定位，再决定是否拆节点。
3. 拟把路径变成独立接口，包含采集时间、来源、有效状态。无边界时预测器继续运行并报告 NO_PATH。独立跟踪器可用录制路径或明确选择的有限测试直线做台架对照，再换回实时视觉路径。默认自主起步使用视觉路径。
4. 如需键盘手动控车，作为显式选择的独立指令源讨论。键盘与自动跟踪共用一个执行器出口，切换由操作员选择，接管和停止始终优先。键盘验证的是车辆执行链，最后仍需用视觉输入完成自主直道起步。

正式操作请以最新快速指南和本页末尾的实现记录为准。[原有 AI 排障手册](E4_AI_HANDOFF_ZH.md) · [实车操作指南](E4_QUICKSTART_ZH.md) · [里程碑进度](MILESTONE4_STOP_SIGN_PLAN_ZH.md)

## 12 月 3 日直道回放与当前起步参数

同一段 309 帧直道使用夜间 ENet 回放。段首冷启动时，各组在 1.367 秒取得首个目标，295 帧有效。带入包头历史时首帧即有目标，309 帧全部有效。e4 默认采用 5.0 m 名义前瞻和 2.565 m 轴距。视觉名义目标速度为 2.0 m/s，此次回放使用当时的 0.2 m/s 请求上限，油门上限为 0.5。实车从静止到移动仍需车上测量。[直道对照报告](results/milestone4_stop_sign/gem07_20261203_manual_replay/lookahead_comparison/README_ZH.md)

## 模块拆分后的运行与验收

本次从含本地起步参数修改的 d14e4e8 工作区实施。GEM07 使用 0.4 m/s 请求上限，视觉名义速度 2.0 m/s、油门上限 0.5、轴距 2.565 m、名义前瞻 5 m。

| 入口或数据 | 当前职责 |
|---|---|
| `e4_lane_detection` → `/sly/lane/evidence` | 一次曝光对应一条 StampedLaneMask，包含去畸变彩色图、白线掩膜和相机参数。保留曝光时间与相机光学坐标系。 |
| `e4_centerline` → `/sly/lane/path_frame` | 负责边界身份、宽度、时序关联和地面投影。原子路径含坐标系、路径点、路径纵向范围、由当前掩膜支持的纵向分段、来源、身份代号、有效性及原因。 |
| `e4_pursuit` → `/sly/auto/frame` | 只读取路径，发布同一曝光的目标、请求和路径依据。适配器直接消费这一条消息；旧的可视化、路径和控制话题仍可录制。 |
| `stack` 与 `operator` | 默认巡线，按 E 授权；有稳定有效路径或操作员发出 W 请求时才开始线控使能与换挡。S 保持制动，U 结束。 |
| `stack --stop-sign` | 新遇牌事件须有视觉和有效牌距；缺点云期间继续巡线并报告测距状态。已确认的事件保留。显式 `clearance` 另有净空要求。 |
| `/sly/control/startup_event` | 每次 E 的许可、路径、请求、线控阶段、首次实际发布的正油门和有效非零速度按时间记录。会话写入 events.jsonl，lite / vision / fusion 可录入同一事件。 |

Humble 构建包含接口包和应用包。源程序已有三段独立入口，可用对应 ROS 可执行名称运行；在车端通过 `stack` 获取已配置的 OAK QoS、模型和推理解释器。纯感知、旧 session、Highbay 与新的 GEM07 键盘入口分别选择。

**已测试的软件路径**

- 本地禁网 Humble 容器中，独立的跟踪节点、实际适配器、操作员 socket 和模拟 PACMod 完成起步及停车。覆盖先按 E 再来路径、路径就绪后按 E、无视觉时 W/A 接管及松键停车、无 LiDAR 的 STOP 任务和静止油门场景。退出时模拟回报为空挡和失能。[隔离线控测试](src/sly_lane_following/test/ros_gem07_modular_start.py)
- 将模拟车辆设置为油门超过 0.2 才给出非零车速时，直道请求产生的最大油门为 0.24。该数字表示模拟反馈下实际发布的归一化指令。GEM07 的起步响应仍需以现场反馈核对。
- 独立 Qt 桌面镜像用离屏窗口验证 W/A 按下及松开、S、U 和失焦事件；Humble 另测许可端断开、过期和接管优先级。[窗口测试](src/sly_lane_following/test/test_operator_window.py) · [指令选择测试](src/sly_lane_following/test/test_gem07_authority.py)
- 整个 stack 在无 YOLO 权重、无相机、无点云和无线控反馈的隔离容器中仍可保留可用节点，输出各模块状态。缺测不能当作已验证交通停车；旧版手柄成功的记录独立于这次模拟。

**CPU 图像链的限制**　一组预热后的跨进程合成 OAK 测试发送 90 对消息，实际识别节点收到 90 条 CameraInfo 和 19 幅 RGB。19 幅均配对并完成真实 night ENet 推理，掩膜完成时的采集年龄 P95 约 110 ms。RGB 接收间隔最长约 2.78 秒，该轮未产生正速度请求。同一合成直道在发布端和订阅端均使用 RELIABLE 的对照中，接收 90 幅 RGB 和 90 条内参，采样结束前完成的 89 帧均给出有效请求，采集到请求的 P95 约 195 ms。GEM07 的实际 OAK 发布端 QoS 和现场吞吐仍需测量，此为改造前的订阅设置。这些数字来自本机容器与合成相机；车上应分别看 RGB 接收间隔、掩膜年龄和路径状态，仍沿用 0.5 秒时效保护。

## 12 月 3 日主包直道起步验收

12 月 10 日在笔记本 RTX 5060（ROS 2 Jazzy）上，以 1× 回放 57.535–85.902 秒的 851 对相机消息。输入为原始 RGB 和 CameraInfo，night ENet 与 YOLO 同时运行，PACMod 从模拟静止、空挡开始回报。实车发布端在录包中提供 RELIABLE。旧 BEST_EFFORT 车道订阅复现 4 段使能后的 STALE_LANE，全段未给油。现由车道节点按图像和内参的发布端分别选择可靠性，在驱动启动或重启后重新核对，沿用 0.5 秒时效保护。

发布候选通过一次 Qt 窗口 E 验收。按键后 0.027 秒产生正速度任务请求，0.277 秒观察到首条正油门，峰值 0.204，1.743 秒观察到非零模拟车速。到 U 撤权期间 STALE_LANE 为零，U 后模拟车辆停稳、空挡且失能。片段末尾约 0.15 秒因单侧证据不足等待重获，随后自动恢复。首次有效输入前有一段车道尚未就绪。默认巡线的被动监控与 STOP 观测仍有独立的过期提示。Humble 的车端构建及 19 个相关回归测试通过。[本地验收记录](results/milestone4_stop_sign/gem07_20261203_straight_start/README_ZH.md)

**待实车确认**　GEM07 GPU 的连续帧时效、实际起步车速、制动响应与整圈 STOP 任务。现场保存完整的 auto 目录供核对。[实车操作指南](E4_QUICKSTART_ZH.md)
