# GEM Milestone 4 实施计划与验收记录

本文中的视频、原始点云和逐帧记录保存在实验电脑的 `results/` 目录。公开仓库提供代码、模型、指南和汇总结果。

## 本轮验收结论

Highbay 已用同一冻结版本完成三项短测和一次独立两圈。正式运行从有标线处一次使能，顺序通过八个赛段检查点。每圈凭新的 RGB 和 LiDAR 观测识别同一块 STOP 牌，线前停稳并自动恢复，第二圈过终点后自动停到 0.0 m/s。[正式验收 JSON](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/acceptance.json) · [实际加载指纹](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/driving_version.json)

| 圈次 | 圈时（仿真时钟，含交通停车） | 车头至停止线 | 最低里程计车速 | 连续低于 0.05 m/s |
|---|---:|---:|---:|---:|
| 第一圈 | 14 分 54.72 秒 | 0.360 m | 0.0 m/s | 8.10 秒 |
| 第二圈 | 14 分 56.04 秒 | 0.369 m | 0.0 m/s | 8.10 秒 |

两次通过终点累计 29 分 50.76 秒，计至终点停稳确认共 30 分 01.56 秒。赛道中心线进度 275.19 m，车辆里程计累计 273.49 m。车身和轮胎包络最小余量 0.115 m，越线累计 0 秒。两次短暂失去当前车道观测的时段均出现有界缓存与当前观测交替，随后恢复。终点监督器在静止后自动调用释放服务，日志中的终端 `OPERATOR_STOP` 对应该服务调用，时间见 `automatic_terminal_release_s`。[控制与停车曲线](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/speed_distance.png) · [状态、命令与实测速度](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/telemetry.jsonl)

**录像。** [第一视角，车道边界、中心线、目标及三类框](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/first_person_web.mp4) · [第三视角跟拍，叠加路径与同步前视小窗](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/third_person_web.mp4) · [两次停车与恢复的帧对照](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/traffic_event_frames)。两份 H.264 文件均实际解码出 18,016 帧，时长 30 分 01.6 秒、10 fps。图内 `PURE_PURSUIT v` 是上游车道跟踪的速度请求，交通停车后的实测速度见停车曲线。编码队列丢帧 0；有 1,283 个时刻缺少与前视 RGB 同戳的车道叠加，321 个时刻缺少同戳目标叠加。对应画面显示缺项，逐帧记录注明匹配来源。[视频同步记录](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/media_summary.json)

**识别。** 75 张清晰图（实车 39、独立仿真 36）的行人精确率/召回率为 92.45%/96.08%，锥桶 93.10%/92.05%。两圈录像中独立成功配对 17,983 帧，清晰行人 99.46%/99.39%，施工锥 99.28%/100%，锥被认作行人 0 帧。实车子集单列为行人 83.33%/90.91%、锥桶 81.82%/90.00%。行人仅做识别。实际闭环三网络同时运行时，目标检测节点处理耗时中位数 21.6 ms、p95 30.8 ms；采集到该节点发布结果的 p95 为 49 ms（仿真时钟）。[识别报告](results/milestone4_stop_sign/road_users/REPORT_ZH.md) · [闭环时延](results/milestone4_stop_sign/two_lap/qualification_v4_01/two_laps/latency_summary.json)

**实车记录与待验收事项。** 真实 e4 主包中有一次正向进近，首次稳定识别在 67.200 s，首次可靠牌面测距在 71.434 s，前向距离 11.538 m；远处侧向遇牌曾整段漏检。隔离 Humble 的 PACMod 模拟反馈覆盖同一使能下两次停车恢复、人工接管与反馈中断。GEM07 的真实 GPU/端到端延迟、实车两圈、线前制动位置及恢复仍待现场验证。仿真终点计圈使用平面里程计，当前 GEM07 会话由操作员通过 `stop` 结束。[实包测距证据](results/milestone4_stop_sign/real/lidar_final/FUSION_REPORT_ZH.md) · [Humble 会话](results/milestone4_stop_sign/e4_session_humble/v4_roi_mock_01)

**现场交付。** [GEM07 源码与模型离线包](results/milestone4_stop_sign/gem07_m4_v4.tar.gz) 内有 56 项带 SHA-256 的文件。在隔离 Humble 容器从空目录解压、验证全部哈希，按指南用 `bash scripts/e4.sh build` 构建成功。新版本由 `session` 启动观察和录包，`enable` 使能，`stop` 结束。[实车短命令](E4_QUICKSTART_ZH.md) · [现场故障定位](E4_AI_HANDOFF_ZH.md)

**复现实验。** 在已准备好的笔记本工程根目录执行，最后一个参数填新的本地目录。

```bash
bash scripts/m4_highbay.sh suite results/milestone4_stop_sign/two_lap/reproduction_01
```

三个短测分别为 [路外人锥弯道](results/milestone4_stop_sign/two_lap/qualification_v4_01/bend/acceptance.json)、[路内锥障碍](results/milestone4_stop_sign/two_lap/qualification_v4_01/intrusion/acceptance.json)、[同牌二次进近](results/milestone4_stop_sign/two_lap/qualification_v4_01/repeat/acceptance.json)。同牌短测两次车头间距为 0.372 m 和 0.357 m。正式运行记录的驾驶 SHA-256 为 `be1d293ee3ffc8d333bbf34839465f8f7b716e8a1559c58292b255d55f9eb284`。

## 第一阶段目标与约定

先用真实 e4 录包检验预训练 YOLO11n 识别 STOP 标志和 Ouster 点云测距，再在独立 Highbay 场景检验无车道调试起步、车道交接、线前停车与自动恢复。行人只输出识别结果。复用现有 ENet 和 Pure Pursuit，默认场景及硬件保护沿用原配置。原始录包只读，实验产物放入 `results/milestone4_stop_sign/`，本地交付。

## 真实录包

- 主包 `data/oak_front_image` 约 129 秒，含 3,870 帧 RGB、3,870 条 CameraInfo 和 1,264 帧点云，首条点云比录包开始晚约 2.78 秒。制作接触图，人工标记遇牌与负样本区间、首次可辨帧、远中近样例及可见行人。
- 两段 `data/results1118/e4` 作为晚间 RGB 对照，有车速反馈，缺 LiDAR。独立记录可见目标和误检。
- 固定 YOLO11n 权重来源、SHA256、输入设置和软件版本。在原始彩色图运行 stop sign 和 person。主包遍历全部 RGB，报告逐次遇牌检出、首次稳定识别、最长漏检与误触发。
- 按采集时间和点内 t 匹配，核对 os_lidar 到 oak_rgb_camera_optical_frame 的轴向、名义安装变换、CameraInfo 与畸变。按消息布局处理实际 1024×128 点云。比较候选深度簇、牌面内部支持和跨帧一致性，输出有效距离或无点、时间过期、候选歧义等原因。
- 展示原图、检测框、全部投影点和选定牌面点。人工抽查距离与背景误选，比较首次可靠测距与延迟、减速距离及停车余量。主包缺 TF、速度反馈及独立测绘真值，分别报告关联一致性与仿真有真值的定位误差。

## 控制接口

- 独立异步目标节点输出源时间、类别、检测框、距离、有效性及原因。任务控制消费观测、已有车道请求和运动反馈，平台适配器为唯一执行器出口。保留 /sly/control/enable。默认 wait_lane，可手动选 Highbay 调试模式 debug_straight，diagnostics 仅控制扩展记录。
- wait_lane 首次可靠双侧或单侧路径就绪后起步。debug_straight 经人工选择与使能后，沿初始航向低速前进，标称 0.2 m/s，起步累计预算 20 m。每次继续需新鲜点云支持的可停车空间。首次稳定、位置航向一致的车道目标平滑接管；始终未捕获则提前减速，在终点内停稳。交接后再次丢线不重置预算。
- 交通停车单独限速；确认本路线标志后锁定事件，短时丢框继续减速。新鲜实测速度低于 0.05 m/s 连续满 2 秒、车道有效且前方清空后恢复。驶过该牌后再允许新的遇牌。保留过期、故障、近场冲突与人工接管的处理。
- 提示等待路径、调试直行、车道跟踪、STOP 减速、已停稳、恢复和故障原因。记录最大越线量、持续时间和恢复情况。轻微压线单独计分。

## Highbay 闭环

设置独立试验场景，包含无标线起步段、后续带标线车道、路侧带纹理便携停止牌及横向停止线。驾驶输入为渲染 RGB、点云及里程计；场景位姿、线位、包络真值仅评分。仿真牌线纵向对齐，前保险杠目标距线 0.5 m，接受窗口 0.3–0.7 m。实车采用实测牌线偏置、前端尺寸与制动响应。

## 实施结果与证据

### 真实录包 · 识别

主包的 3,870 帧原始彩色图均已评分。按连续三帧且相邻框 IoU ≥ 0.3 评估，右侧正向进近从 58.034 s 可辨，首次检出 67.067 s，首次稳定 67.200 s，稳定后最长连续漏检 0.367 s。30.867–38.900 s 的转弯远景共 242 帧，全部漏检。反向经过时，左侧银色牌背也有 88 帧被识别为 STOP。红色路锥、警戒带等人工审阅片段没有产生额外停车框。[各次遇牌及代表图](results/milestone4_stop_sign/real/RECOGNITION_ZH.md) · [主包逐帧框](results/milestone4_stop_sign/real/oak_front_image/detections.jsonl)

两段晚间库均有受损的 SQLite 页。只读恢复得到 4,260/4,264 和 3,344/3,906 帧。第一段从开始已可看到正面，0.067 s 稳定检出；第二段可读的前 111.5 s 内没有人工确认的正面牌。行人框保留类别和置信度，部分小牌被误判为人，也观察到行人漏检。夜间录包均缺点云。行人过街决策和夜间牌面测距需分别验证。

### 真实录包 · 测距与定位

检测框内的有效点须支持同一深度簇，真实 Ouster 额外检查反光以及原图红色牌面。主包 651 帧产生 STOP 框，469 帧通过单帧牌面核查，464 帧通过跨扫描关联。88 帧灰色背面均被拒绝。首次稳定测距为 71.434 s，车体基准前方 **11.538 m**、右侧 **2.177 m**，有 41 个牌面点。[首个稳定距离的同帧叠加](results/milestone4_stop_sign/real/lidar_final/overlays/0071.434_f2143.jpg) · [点云分析与远中近复核](results/milestone4_stop_sign/real/lidar_final/FUSION_REPORT_ZH.md) · [逐帧距离和拒绝原因](results/milestone4_stop_sign/real/lidar_final/ranges.jsonl)

67.2 s 已有视觉框，独立查看该扫描也能找到约 24.8 m 的反光块；投影在远处偏离牌面，严格关联推迟了可用距离。九个抽查时刻中，反光中心相对框中心左偏约 12–22 px。五个有支持的帧与同一扫描独立选点的纵向差为 0.001–0.006 m。主包只有一次有可靠距离的正向进近，缺少独立测绘、录制 TF 和车速。若假定牌线对齐、名义车头前伸 1.835 m、预留 0.5 m，则首次稳定测距处尚有约 9.20 m。现场需实测牌线偏置、车头位置、带负载时延与制动距离，再判断允许速度。

在隔离的 ROS 域实际回放 70–77 s 的 RGB、CameraInfo 和 Ouster，调用同一个 e4 观测节点。0.5 倍速回放产生 164 条带采集时间的图像观测，81 条有有效牌面距离，覆盖 35 次独立扫描，纵距范围 4.665–12.684 m。此项检验实际消息话题、解码和在线关联。复现入口为 `scripts/check_m4_observer_replay.py BAG NEW_OUTPUT_DIR`。[ROS 观测记录](results/milestone4_stop_sign/real/ros_observer/summary.json)

### Highbay · 车辆行为

| 项目 | 实际结果 | 证据 |
|---|---|---|
| 默认等线 | 人工使能后，无有效路径时观测 2.2 s，全程静止。 | [等待模式](results/milestone4_stop_sign/sim/wait_01/acceptance.json) |
| 无线起步并交接 | 在 7.479 m 处一次交接，前轮请求变化 0.00072 rad。 | [独立评分](results/milestone4_stop_sign/sim/stop_acceptance/independent_score.json) |
| 20 m 全程未捕获 | 实际前进 19.986 m，在试行终点前停稳。 | [真实里程计评分](results/milestone4_stop_sign/sim/blank_01/independent_score.json) |
| 前方障碍 | 前进 2.938 m 后停稳并锁定，原因为 `OBSTACLE_IN_STOPPING_SPACE`。 | [障碍试验](results/milestone4_stop_sign/sim/blocked_04/acceptance.json) |
| 反馈中断 | 物体观测心跳中断，在起点前方 0.709 m 处停稳；单独切断控制器的里程计输入，在 0.721 m 处停稳。独立里程计继续用于评分。 | [目标心跳](results/milestone4_stop_sign/sim/feedback_01/acceptance.json) · [里程计](results/milestone4_stop_sign/sim/feedback_odom_01/acceptance.json) |
| STOP 停稳并恢复 | 正式试验一次停车、一次恢复。前保险杠距线中心 0.544 m，距油漆近边至少 0.469 m。车速到 0，进入 HOLD 到恢复连续 2.000 s 低于 0.05 m/s，自动恢复后实测行驶 3.058 m。车身及车轮越线事件 0。 | [速度、余量与状态曲线](results/milestone4_stop_sign/sim/stop_acceptance/independent_score.png) · [切换时刻](results/milestone4_stop_sign/sim/stop_acceptance/transitions.json) |
| 无牌与邻道牌 | 两组均完成 25 m，均无交通停车。邻道牌有 475 个 STOP 框、241 条有效测距，横向中位为右侧 6.009 m。已检出的无关标志被路线判定排除。 | [无牌](results/milestone4_stop_sign/sim/no_sign_01/acceptance.json) · [邻道牌](results/milestone4_stop_sign/sim/adjacent_01/acceptance.json) · [邻道牌观测](results/milestone4_stop_sign/sim/adjacent_01/objects.jsonl) |
| 横向停止线 | 1,170 个同时可见停止线且有选边的帧始终选中相同两条边界。1,107 帧的边界纵向范围到达停止线，误接横线 0 帧。Highbay 用黄色边界和白色横线，e4 的白边界与白横线组合待现场核对。 | [画面与边界](results/milestone4_stop_sign/sim/stop_acceptance/stripe_audit.jpg) |
| 诊断与回归 | 同一回放输入，实际 Ackermann 速度、转角和状态逐帧一致。控制、缓存和部署诊断 56 项通过，测距相关 6 项通过。五种原适配器故障保持停车锁定。 | [诊断对照](results/milestone4_stop_sign/sim/diagnostic_equivalence.json) · [回归记录](results/milestone4_stop_sign/sim/controls_regression.xml) · [门控故障](results/milestone4_stop_sign/sim/control_gate_regression.json) |

限速 0.2 m/s。每次进入实验都需要显式使能。调试直行用初始航向、里程计及真实扫描支持的前方可停车空间，稳定车道连续出现后只交接一次。有效停车牌由支持本路线的三个不同扫描确认，短时丢框后维持该事件。探测到灰背面、侧向无关牌、车辆故障和交通停车分别处理。横线、牌位和车体包络的场景真值仅供录像评分。20 m 从初始前保险杠位置向前量；等效于直线起步段的轴向位移。

正式停车试验从场景真值独立评分。328 次不同扫描的纵距绝对误差中位数为 0.00060 m，p95 为 0.00223 m。此精度对应理想的 Gazebo 渲染、仿真坐标和传感器模型。独立复跑也在线中心前约 0.541 m 停稳，自动恢复后行驶 3.010 m。[正式逐帧记录](results/milestone4_stop_sign/sim/stop_acceptance/telemetry.jsonl) · [独立复跑](results/milestone4_stop_sign/sim/stop_final/independent_score.json)

[第一视角录像，含 YOLO 框与牌面点](results/milestone4_stop_sign/sim/stop_acceptance/first_person_web.mp4) · [第三视角录像，固定高位观察](results/milestone4_stop_sign/sim/stop_acceptance/third_person_web.mp4) · [场景与评分输入](results/milestone4_stop_sign/sim/stop_acceptance/scoring_geometry.json)

### 代码入口与复现

- [YOLO11n 目标观测](src/sly_lane_following/sly_lane_following/m4_objects.py) 发布 `/sly/objects/observations` 和调试图。消息携带输入图像源时间，测距结果带匹配扫描时间。e4 选择 `/oak/rgb/image_raw`、`/oak/rgb/camera_info`、`/ouster/points`。相机订阅与独立推理线程之间只保留最新的待处理帧。部署前应记录同机 YOLO 与 ENet 并行的实测延迟。
- [Highbay 交通状态机](src/sly_lane_following/sly_lane_following/m4_mission.py) 和[仿真任务适配器](src/sly_lane_following/sly_lane_following/m4_adapter.py) 使用原有 Ackermann 出口和人工启停服务。当前 e4 交付面为只读目标观测与回放评估。20 m 调试直行和自动恢复只在显式选择的仿真实验入口启用。
- [真实 RGB 复现命令](results/milestone4_stop_sign/real/RECOGNITION_ZH.md) 与[点云复现命令](results/milestone4_stop_sign/real/lidar_final/FUSION_REPORT_ZH.md) 包含软件版本、推理设置、采集戳与抽查方法。[YOLO11 官方说明](https://docs.ultralytics.com/models/yolo11/) · [Gazebo 标志纹理出处](sim/milestone4/README.md)

在本项目根目录，使用现有 Jazzy 开发容器与本实验的本地权重。若容器临时依赖目录已清除，先在项目容器安装固定版 Ultralytics。若权重尚未下载，将[官方 YOLO11n 权重](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) 放入 `results/milestone4_stop_sign/models/yolo11n.pt`；加载器会核对 SHA-256。

```bash
bash scripts/dev.sh up
bash scripts/dev.sh exec /workspace/.venv/bin/python -m pip install --no-deps --target /tmp/sly-m4-yolo-deps ultralytics==8.3.203
R=results/milestone4_stop_sign/sim
bash scripts/m4_highbay.sh stop "$R/repeat_stop"
python3 scripts/score_m4_highbay.py "$R/repeat_stop"
```

[交付源码、配置与权重 SHA-256 快照](results/milestone4_stop_sign/delivery_snapshot.sha256)。在仓库根目录执行 `sha256sum -c results/milestone4_stop_sign/delivery_snapshot.sha256` 可复核本次交付版本。

每次指定新的结果目录。前一仿真退出后再运行同域下一项。短命令会隔离本机 ROS 和 Gazebo，启动真实渲染相机、扫描、ENet、YOLO 与任务控制，调用仿真使能并保存视频。精简诊断仅需在命令末尾追加 `--no-diagnostics`。

```bash
bash scripts/m4_highbay.sh wait "$R/repeat_wait"
bash scripts/m4_highbay.sh blank "$R/repeat_blank"
bash scripts/m4_highbay.sh blocked "$R/repeat_blocked"
bash scripts/m4_highbay.sh feedback "$R/repeat_feedback" --feedback-source odom
bash scripts/m4_highbay.sh feedback "$R/repeat_objects" --feedback-source objects
bash scripts/m4_highbay.sh no_sign "$R/repeat_no_sign"
bash scripts/m4_highbay.sh adjacent "$R/repeat_adjacent"
```

每个试验目录内的 `acceptance.json` 是运行判定，`telemetry.jsonl` 记录状态、车速与转角，`objects.jsonl` 记录检测框及牌面点支持，`transitions.json` 记录状态切换。评分器另写 `independent_score.json` 与 `independent_score.png`。较早的 `pilot`、`stop_01`、`stop_02` 和 `blocked_01/02` 保留启动、渲染与点云遮挡问题的排障记录。正式验收取上表的具名试验。

### e4 现场剩余工作

先实测牌面相对停止线的纵向偏置、车头最前点以及若干独立标准距离。在相机中核对远处点云与牌面，在车端同时运行两个网络并记录延迟、独立扫描覆盖和夜间反光表现。以实测制动响应核算允许的接近速度与留量。线前停车、保持和恢复的 e4 硬件验证仍待现场完成。

## 第二阶段 · 同版本 Highbay 两圈与 GEM07 准备

2026-12-02 开始实施。短测和正式两圈从有线起点等待有效路径，使用当前工作区同一入口、驾驶源码、权重和参数。保留 ENet、Pure Pursuit、旧的 20 m 独立调试入口。每次保存实际加载文件路径与 SHA-256。调整驾驶逻辑后重新运行受影响的短测。独立正式试验要求一次使能、两次同向过终点、每圈对同一块 STOP 牌停一次、前保险杠在线前 0.3–0.7 m 停稳、低于 0.05 m/s 保持两秒并自动恢复，测试结束计入停车的两圈总用时。

- 先测急弯旁的人与锥、侵入路径的障碍和同一 STOP 牌重复进近。人物与施工锥均输出带采集时间的框，清晰独立留出样本按 IoU ≥ 0.5 验证各类 Precision/Recall ≥ 90%，另报远小目标与混淆。场景真值仅作标注和评分。
- 正式结果应包含同一时轴的车道边界、中心线、目标与三类框第一视角，以及随车第三视角、局部路径与前视小窗。记录逐帧有效性、丢帧、每圈耗时、停距、保持时间和包络。
- GEM07 本车已用数值由操作者确认：stop_brake=0.7、shift_brake=0.7、max_throttle=0.5、speed_kp=0.6。牌线纵向对齐。车端会话整合观察、诊断、分卷录制与手动使能；Humble 模拟 PACMod 验证交通保持、恢复及接管。实车两圈单独记录。
- 已核对：旧整圈从 (-8, 0) 起步，长度 137.531 m；现有短程入口使用另一任务适配器与固定第三机位，既有正向停车及单圈证据可作回归基线。此次不推送 GitHub。


### 标线闭环开发记录

统一入口为 `bash scripts/m4_highbay.sh CASE 新结果目录`。case 为 bend、intrusion、repeat 或 two_laps；旧的 20 m 试验仍有独立 case。驾驶节点各自在进程内记录实际导入的源码、解释器及 ROS 参数。评分进程单独读取赛道、车身和真值框；驾驶进程读取相机、点云及里程计。

| 开发检查 | 观测及处理 |
|---|---|
| 有标线起步与第一段弯道 | dev_bend01 由等待车道切换到跟踪，行驶 23.89 m 后因点云过期停车。当时几何仍提供路径，已为仿真可靠点云发布端配置可靠订阅并新增源时间、接收时间和处理耗时记录。 |
| 初次同向进近 | dev_repeat01 实际收到牌面点簇，从接近、保持切换到恢复。恢复时前保险杠距线约 0.379 m；实测车速低于 0.05 m/s 持续 4.64 秒，最低 0.00194 m/s。已改为另行核查真正零速及完整保持时间。该旧版后续也触发点云过期。两次均为开发运行。 |
| GEM07 会话 | 已在隔离 Humble 中启动真实会话和模拟 PACMod，实测使能前零执行器命令、分卷录包、交通制动与恢复、释放手柄后停用。完整测试证据在 `results/milestone4_stop_sign/e4_session_humble/`，现场验收另记。 |

已完成的独立对照：

- 隔离 Humble 同一次使能、同一模拟牌两次停车，PACMod 模拟零速、制动保持 2.050 s 和 2.051 s 后恢复。人工接管和反馈中断各自独立触发锁定。三种会话的 179 个分卷和 16,841 条 CDR 均已实际读取。见 [Humble 会话结果](results/milestone4_stop_sign/e4_session_humble/HUMBLE_SESSION_ZH.md)。
- 第一版双类权重 108d6827… 加入后，路内锥实测触发 OBSTACLE_IN_STOPPING_SPACE 并降至实测零速。见 [路内锥结果](results/milestone4_stop_sign/two_lap/intrusion_01/acceptance.json)。路外弯道 bend_01 在 10.92 m 触发 STALE_OBJECTS。29.931–30.460 仿真秒之间原始候选与发布框同时出现 0.529 s 空档，而可靠车道订阅仍在处理连续画面。已将物体节点的仿真相机/标定订阅与桥接可靠性对齐，记录接收、工作线程等待和端到端延迟。保持原来超时门槛。
- 首版清晰留出样本未达到目标。行人 Precision/Recall 为 85.4%/80.4%，锥桶为 97.4%/86.4%。夜间人锥同框连续 121 帧无锥桶误确认为人，但最小路锥连续漏 28 帧。第二候选补充训练段困难样本，在原留出中改善了行人召回；完整采用决定在冻结后记录。

复现时每次指定新目录，短测使用 `bend`、`intrusion` 和 `repeat`。正式入口为 `bash scripts/m4_highbay.sh two_laps 新目录 --shorts 弯道结果目录 路内障碍结果目录 二次进近结果目录`。它在使能前核对三份验收结果与当前驾驶 SHA-256，全部匹配后才开始计时。录像保留渲染传感器数据、独立真值框和逐输出帧的匹配/缺失记录。

### 冻结 v2 的同版本验证

三路实推理使用 ENet v3、原版 COCO STOP 和新的行人/锥桶头。双类头的权重 SHA-256 为 `c2e5887ef2552d6d7293097d9ffade8a13d3ac55ed05dd26ee6e1c5fe0329428`。三个驾驶节点的版本签名为 `94e3fed7d9b19e5aec3f4b3337b6ad3326455d1a883123d2308fd7f5a5eab667`。

- 弯道路旁人锥对照已通过，全程 34.054 m。独立的 10 Hz 评分中，两类同时正确 838 帧，持续锥误判成人 0 次。第一、第三视角各 2,656 帧。路内锥对照行驶 2.871 m 后执行前方障碍保护，实测车速为零。见 [弯道](results/milestone4_stop_sign/two_lap/qualification_v2_01/bend/acceptance.json) 和 [路内锥](results/milestone4_stop_sign/two_lap/qualification_v2_01/intrusion/acceptance.json)。
- 在**原生无损 e4 RGB 与独立仿真**合并的清晰留出集中，v2 行人 TP/FP/FN 为 49/7/2（Precision 87.50%、Recall 96.08%），锥桶为 77/2/11（97.47%、87.50%）。旧 JPEG 审阅图的相同标签回归分别为 92.6%/98.0% 与 100%/87.5%。真实 e4 的清晰漏锥中，两个是低置信候选，五个没有局部候选。真实夜间同框片段 121 帧内没有锥被识别成人，右侧较小锥最长漏检 9 帧。见 [检测训练与评估](results/milestone4_stop_sign/road_users/REPORT_ZH.md)。
- 旧环境三模型已用包含 STOP 的实车 RGB 做过 CPU 前向。Humble/Python 3.10.12、Torch 1.13.1+cpu、TorchVision 0.14.1+cpu、Ultralytics 8.3.203。笔记本 4 线程三次模型串行中位 112.72 ms，p95 122.54 ms。见 [环境和复现](results/milestone4_stop_sign/e4_session_humble/cpu_models/README_ZH.md)。GEM07 的 A4000 推理、端到端延迟及实车停车位置仍待现场记录。

第一次 v2 同牌二次进近在 119.443 m 赛道进度（累计车身里程 118.491 m）结束。第一次真实检测停车在线前 **0.398 m**，里程计报告 **0.0 m/s**，低于 0.05 m/s 共 8.10 秒并自动恢复。第二次进近前，在回程右弯发生 `UNCONFIRMED_FORWARD_SPACE`。最后两帧仍有相同的 27 点视觉路径和新鲜点云；原先三个固定车头分区中的外侧地面是否仍受支持需复核。该次尚未触发第二次 STOP。保留 [验收记录](results/milestone4_stop_sign/two_lap/qualification_v2_01/repeat/acceptance.json)、[首个失效位置与地面几何推算](results/milestone4_stop_sign/two_lap/qualification_v2_01/repeat/first_clearance_failure.png) 及两路各 7,913 帧的实际视频。后续试验在首次故障额外保留最近连续 32 帧原生点云 CDR。

西弯定位已在三处相邻姿态取到 18 帧新的真实渲染 LiDAR 扫描。首次失效姿态旧规则三扇区地面点数为右 248、中 63、左 0，路径内未见正障碍。改为按照当前已观测视觉路径的方向核查三个地面分区后，点数为 127/100/73，确认净空 3.620 m，未越过观测路径终点。空云保持未知；加入路内 0.193 m 障碍时仍触发障碍保护。61 项控制、速度、缓存和失效回归通过。[点云与反例证据](results/milestone4_stop_sign/two_lap/fault119_native/evidence.json)

正式停车终点由独立的里程计监视器使用起步姿态、驶离起点、同向过线两次来识别。它只在第二次回到终点时逐步下调终端速度上限，达到实测静止后自动结束会话并继续观察零速。赛道 DAE、车身真值包络和 STOP 线坐标只供离线评分。压线的最大越线量、持续时间及回到车道的情况单列记录。隔离验证已用历史实测完整单圈里程计串联两次，确认起步不会误计为第一圈；此检查不计作两圈实跑。

### 西弯行驶复测与本次统一版本

西弯修复后，用最后一次可靠的双边界位置作为局部试验起点，实测行驶 23.02 m，途经原失效位置，车身及轮胎包络的最小余量约 0.503 m。[局部验收](results/milestone4_stop_sign/two_lap/west119_local02/acceptance.json)

同一入口已开始重新运行弯道、路内障碍、同牌二次进近及正式两圈。驱动版本 `6d4406243c4bd3e9c373a8dbd1ba7d01cd7d6ac84b98fa53fd679480bb60a192` 使用 ENet v3、COCO YOLO11n 和冻结的行人／锥桶 v2 模型。[实际加载的源码、模型与参数](results/milestone4_stop_sign/two_lap/qualification_v2_west02/bend/driving_version.json)

离线 v3 候选在 75 张清晰留出图上的行人 Precision/Recall 为 88.89%/94.12%，锥桶为 93.10%/92.05%。原始夜间同框片段 121 帧中，行人连续可见，锥桶被确认为人 0 帧，右侧小锥最长连续漏检 3 帧。19 张 STOP 对照图上的原 YOLO 输出逐值一致。行人精确率比目标低 1.11 个百分点；该候选仅用于离线分析。[检测报告](results/milestone4_stop_sign/road_users/REPORT_ZH.md)

### V4 正式验收版本

在同一 75 张清晰样例（39 张真实 e4、36 张独立仿真布景）上，加入基于原始图像的人框宽度回归后，行人 TP/FP/FN 为 49/4/2，精确率/召回率 92.45%/96.08%；施工锥 81/6/7，93.10%/92.05%。真实 e4 子集为 83.33%/90.91% 和 81.82%/90.00%；从画面边缘截断的真实人召回率为 40%。这些样本在开发中经过多轮回归，项目仍需全新场次的实车盲测。[原生测试计数](results/milestone4_stop_sign/road_users/cone_head/people_development/roi_fit/native_test.json)

V4 仅调整已经检出的人框的左右边缘。1,451 帧实包包含 311 个 STOP 框、2,466 个锥框，两者与上一候选逐值一致。121 帧夜间同框时行人和两只锥的最长连续漏检分别是 0、1、3 帧，锥被确认为人 0 帧。笔记本 RTX 5060 双检测＋ROI 的耗时中位数/p95 为 9.43/10.79 ms。隔离 Humble、Torch 1.13.1 CPU 用原始 e4 人物帧实跑 ENet、STOP、人锥与 ROI，顺序总耗时中位数/p95 为 103.39/118.30 ms。[模型与哈希](results/milestone4_stop_sign/road_users/cone_head/v4_staged/MANIFEST.json) · [实包对照](results/milestone4_stop_sign/road_users/cone_head/v4_staged/verification/full_summary.json) · [旧环境实测](results/milestone4_stop_sign/e4_session_humble/roi_v4_identity_cpu/person.json)

V2 的弯道重测与路内障碍均通过。V2 的二次进近在切换 V4 时主动结束，单独留档。V4 从第一项短测重新开始，新的整套目录为 `results/milestone4_stop_sign/two_lap/qualification_v4_01/`，驾驶源码/配置/模型签名为 `be1d293ee3ffc8d333bbf34839465f8f7b716e8a1559c58292b255d55f9eb284`。除两份 YOLO 权重及 ENet 外，正在运行的检测节点也报告实际读取的 JSON 和 3.9 KB ROI 系数的 SHA；模拟入口和 GEM07 会话分别核对。[实际加载](results/milestone4_stop_sign/two_lap/qualification_v4_01/bend/loaded_models.json) · [车载部署](E4_QUICKSTART_ZH.md)

## 2026-12-03 · GEM07 傍晚整圈实包与四终端验收

基线为 `25febc3742d25fc709a7b6a0a574b140165d6ea8`。在同一组 3,870 对原始 RGB/CameraInfo 上从头运行 GEM07 实际车道节点，保留原采集时间、e4 名义投影和 7 m 上限，全程未复位。[完整报告与复现命令](results/milestone4_stop_sign/prevehicle_dusk_25febc3/README_ZH.md) · [双模型同步回放](results/milestone4_stop_sign/prevehicle_dusk_25febc3/dusk_v3_vs_night.mp4)

| 层次 | 已完成与证据 | 剩余问题 |
|---|---|---|
| 车道线识别 | 同圈 75 张标注原图，v3 / night 的 IoU 为 88.60% / 89.48%，近场召回 98.67% / 98.37%。两段夜间录包的首次失效窗口已核对。 | 现有样本只覆盖同一次傍晚采集及两段夜间窗口。 |
| 中心线预测 | v3 有效路径 293 帧，night 295 帧，分别在 20.967 s 与 21.000 s 失效。上一阶段离线 v3 在首处分歧仍可按右侧白线生成目标。[逐帧对照](results/milestone4_stop_sign/prevehicle_dusk_25febc3/first_loss.jpg) | 共同图像跨度不足时，车端拒绝同时合格的两个单侧端点并锁定。本次未修改交接规则。 |
| 压线诊断 | 两模型分别开关诊断，7,740 个同戳帧对均无驾驶输出差异。可判定的 7 m 预瞄截面有 279 / 275 帧。 | 最近可靠白线仍在后轴前约 5.61 m。车头截面在 3.1254 m 处，实车越线量与是否回正均未知。 |
| 净空与 STOP | 98 次路径关联扫描均不能确认净空。92 次路径方位三区零点，6 次在更早的地面高度过滤就退出。453 帧有有效牌面距离，两模型与之同帧的有效路径均为 0。[点云图与时间线](results/milestone4_stop_sign/prevehicle_dusk_25febc3/scan/README.md) | 先核对实际地面支持高度与车体参考系，主包缺少 PACMod 车速。 |
| 实车启动与录包 | `devices`、`stack`、手动三档 `record` 与前台终端许可已接通。Humble 模拟 PACMod 通过未录包起步、手动录包启停、磁盘不足、许可退出、障碍、未知净空、断流与竞争发布者测试。原 `session` 保留自动录包。[现场指南](E4_QUICKSTART_ZH.md) · [AI 排障](E4_AI_HANDOFF_ZH.md) | GEM07 的 A4000 需要在本机完成实际前向预检。车辆实测与旧包回放、隔离台架分别记录。 |

## 2026-12-03 · GEM07 单侧交接、重新找路与手柄采集

傍晚原包 3,870 帧连续回放完成。v3 从 293 提升到 2,949 个有效路径帧，night 从 295 提升到 2,935 个。20.967 s 的 v3 采用已确认的右侧，目标前向 4.609 m。两模型的路径均与全部 453 帧有效 STOP 牌距重合。剩余最长缺口发生在 37 s 后，已实测当时右侧推算点退出 7 m；108 s 后仍有宽度和身份交接困难。诊断开关不改变逐帧路径和控制。主包没有同步车速，实车主动模式的前方净空条件仍未验收。[结果、剩余失效与证据](results/milestone4_stop_sign/gem07_reacquisition/README_ZH.md)

隔离 Humble 验证同一身份三帧重新确认、新路径净空、零速等待、许可退出及断流。新增 `perception` 可配合官方手柄，独立录制手柄输入和实际 PACMod 反馈。[四终端手柄采集](E4_QUICKSTART_ZH.md) · [修改前后视频](results/milestone4_stop_sign/gem07_reacquisition/before_after.mp4)

## 2026-12-03 · GEM07 当前观测交接与 STOP 牌测距模式

傍晚同一圈按采集时间通过实际车端车道节点，每个模型全程连续处理 3,870 帧。以此前已能重新找路的车端版本为比较基线。两套 ENet 的识别结果继续传给相同的官方 e4 投影和 Pure Pursuit。

| 模型 | 原有有效中心线 | 更新后 | 108.734–117.867 s 新增有效帧 | 该段首次重获 |
|---|---:|---:|---:|---:|
| v3 | 2,949 | 3,168（81.86%） | 219 / 273 | 110.067 s |
| night | 2,935 | 3,150（81.40%） | 215 / 273 | 110.167 s |

车端用已确认且连续可见的一侧核对返回边界。两侧当帧实测的几何宽度须连续三帧一致。可用最近 0.25 秒内的原始 RGB 将已确认路径直接对齐当前画面，检验新片段的左右角色。目标仍须落在当前白线支撑的 7 m 内。114.701 s 的 v3 采用 ID 86 作左边界，与较远的 ID 99 组成的左邻道被排除。112 秒附近仍有间歇无目标帧。

37 秒段保留停车请求。39.334–39.834 s 的 16 帧可从原图追踪同一条漆线的两个片段，39.500 s 的 v3 为 ID 34 和 43。此时上次确认路径已过去约 2.1 秒，无法用短时对齐证明其本车道角色。v3 于 46.867 s 重新获得路径，night 于 47.367 s 重获。起步约 11 秒、65 秒附近断线和其余失效帧列在本地逐帧表内。

原本有效的帧全部保留。14–18 s、20.93–21.11 s、37–47 s、65.46–66.38 s 及 96–99 s 的路径和控制请求逐帧一致。117.867 s 之后两版选定的左右身份和模式一致，控制器承接的转向历史和测得宽度略有差异。两模型在该段目标横向差最大分别为 1.66 cm、1.40 cm。对同一版本开启、关闭压线诊断，逐帧比较共 7,740 对，驾驶输出一致。录包缺少同步实测车速，覆盖率统计针对有效路径请求。

显式选择 `--lidar-mode stop-range` 时，仅用 Ouster 给 STOP 牌测距，由驾驶员负责前方通行判断。对先前无法确认地面的 98 次实包扫描，更新后的车端回调全部接受为有效点云，均未生成道路净空值。复用原有逐帧牌距证据后，453 帧有效牌距、157 次独立扫描全部与两模型有效路径重合。模式仍检查点云时效，观察到近处红牌但持续缺少可靠牌距会请求零速。

Humble 隔离台架使用无地面回波的有效点云，验证同车道重新确认、两次 STOP 停稳恢复、点云中断、无有效点及人工接管。另验证默认模式的路径内障碍、竞争命令源、手动录包启停和官方手柄替身独占执行器。相关回归用例 130 项通过。本次未在 GEM07 实车闭环行驶，也未重跑 Highbay 两圈。[GEM07 操作指南](E4_QUICKSTART_ZH.md)

本地证据位于 `results/milestone4_stop_sign/gem07_signed_handoff/`。其中 `v3_before_after.mp4` 为同帧修改前后对照，`v3_vs_night.mp4` 为新版双模型对照，`summary.json` 含逐段统计与失效区间，`98_transport.json` 记录逐扫描结果。

### 12 月 3 日夜间回放与起步许可

两段旧包的可读 RGB 分别为 4,260 和 3,344 帧。夜间 ENet 和目标检测并行的笔记本 1× 回放中，采集到完整车道输出的 p95 分别从 133.5 降至 114.5 ms、从 137.5 降至 111.4 ms。新鲜度仍按 0.5 秒检查。GEM07 的终端许可在同一车道连续有效至少 1 秒、至少 3 个不同采集帧后才就绪。固定其他条件，通过车端适配器重建的就绪进出次数分别从 12 降为 4、从 20 降为 6。该次车上故障没有录包，现场时延仍待核对。[回放报告与时序证据](results/milestone4_stop_sign/gem07_night_latency_20261203/README_ZH.md)

## 2026-12-03 · 断续标线与车道自动恢复

GEM07 从有标线处起步。有效期保持 0.5 秒。车道断续期间比较已确认的双侧、单侧和共同可见近段；新观测及缓存路径均经过现有 Pure Pursuit。预测路径不刷新原始观测时间。运动缓存的年龄、里程、目标距离和速度上限依次为 3 秒、0.6 米、7 米、0.1 m/s。GEM07 运动补偿先用官方手柄采集实测车速、方向盘角和挡位；主动续行需要本车标定的误差界。

车道不可用时保留会话并等待。自最后真实观测起 20 秒内，三帧同车道、近段位置及切线一致可自动恢复。窗口结束后停稳、退挡，在原会话重新请求许可。人工接管、许可终端退出、设备冲突、关键 PACMod 故障沿用撤权处理。STOP 检测与辅助分支分别报告，交通停车优先。监督场地默认 stop-range，路径净空试验显式选择 clearance。

傍晚 3,870 帧中 v3 和 night 分别有 3,168 和 3,150 帧提供有效中心线。37–47 秒分别仅 17/300 和 14/300 帧有效。单独把这组路径输入任务状态机时，约 47 秒新路径身份编号发生变化；车辆保持零速，约 57.4 秒进入原会话等待人工重新授权。Humble 模拟 PACMod 使用实际终端许可验证了 20 秒到期后重新使能、同车道三帧自动恢复、辅助分支中断只告警，以及人工接管撤权。

本轮按要求提前发布。冻结版 Highbay 弯道 3 米试验一次使能，里程计实走 3.216 米，段内最低 0.097 m/s。948 个前瞻目标均在本车道内。Humble 模拟 PACMod 的 15 项回归全部通过。退化段停车对照曾在线前 0.489 米停稳，但渲染网格存在重叠漆线，整项未通过。已修正场景，尚待闭环复测。冻结版的 5 米及连续两圈验收、GEM07 现场续行均待完成。数值和逐项状态见[发布验收摘要](results/milestone4_stop_sign/gem07_continuation_20261203/release_summary.json)。完整视频、速度曲线及复现记录保存在实验机同目录的 `README_ZH.md` 中。

## GEM07 默认起步和键盘接管

GEM07 的默认 `stack` 现用于直道巡线起步，操作员窗口按 E 授权、U 停车。正式遇牌停车使用 `--stop-sign`。本轮记录的是 ROS 2 软件和模拟 PACMod 验证。12 月 3 日主包的整链回放与本版实车两圈成绩待补。[模块、测试与待验证项目](GEM07_STARTUP_AI_ZH.md) · [实车操作](E4_QUICKSTART_ZH.md)

## 2026-12-10 · GEM07 场地巡线发布基线

12 月 3 日人工驾驶录包在有路线意图的 4,233 帧中取得 4,010 个有效目标，上一版为 3,857 个。新增的 153 帧均位于直道进入右弯的区间，右转首次重获提前 5.533 秒。两处长弯、正常直道和指定出口的原有有效中心线逐点保留。视觉与执行端前轮角上限均为 ±0.44 rad，本包最高需求 24.36°。右转入口仍有连续 82 帧无目标，本版整圈闭环待验证。下一次算法试验优先评分 86–96 秒。[完整数值](results/milestone4_stop_sign/gem07_turn_recovery_20261210/comparison.json) · [剩余问题和验收口径](GEM07_STARTUP_AI_ZH.md)

## 2026-12-10 · 右转入口交接局部验收

12 月 3 日主包 86–96 秒的同帧对照中，模拟执行端仅授权一次。复核当前圆环和历史外线后，入弯首次恢复正速度由 90.500 秒提前至 89.350 秒；加入短程参考路径后提前至 88.000 秒。三版累计零速依次为 3.65、2.50、1.45 秒。原先连续缺失的 43 帧中恢复 38 帧，全部 300 帧中仍有 13 帧无目标。95.335、95.402 秒新增两次歧义拒绝。本轮局部回放和 89 项回归已完成，整圈与实车自主入弯待验。[逐项指标](results/milestone4_stop_sign/gem07_turn_reference_20261210/summary.json) · [车端操作](E4_QUICKSTART_ZH.md)
