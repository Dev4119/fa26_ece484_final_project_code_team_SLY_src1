# GEM07 实车操作

## 更新与构建

在车载图形桌面的终端执行。自动驾驶前关闭官方手柄和其他控制程序。

```bash
cd ~/sly_public
git pull --ff-only
bash scripts/e4.sh build
```

## 快速测试与录包

在仓库根目录任选一条。快速脚本使用通用巡线、night 模型和私有 CUDA 环境，自动开启 fusion 录包。

| 目的 | 命令 |
|---|---|
| 有标线直道自主起步 | `bash scripts/e4_quick_test.sh` |
| 静止检查 GEM07 巡线和速度请求（观察模式） | `bash scripts/e4_quick_test.sh --observe` |
| 巡线并按 STOP 牌停车 | `bash scripts/e4_quick_test.sh --stop-sign` |
| 方向盘和踏板人工跑圈，同时采集 SLY 感知 | `bash scripts/e4_quick_test.sh record-lap` |

自动模式下，车辆静止、空挡、前方可通行时，聚焦“GEM07 · 操作员”窗口。显示 `AWAIT_OPERATOR` 后按一次 **E**。等待有效中心线时保持窗口焦点；有许可且路径稳定后自动起步。

观察模式使用同一套 GEM07 相机、中心线与 Pure Pursuit 配置，适配器以 dry-run 启动。另开终端查看 `ros2 topic echo /sly/auto/status` 和 `ros2 topic echo /sly/control/request`。直道居中时应持续看到 `TRACKING` 和正速度请求；若显示 `WAIT_LANE`，查看 `/sly/lane/path_frame` 的时间戳、有效标记和原因。结束观察会话后再启动自动测试。快速脚本默认使用脚本所在仓库，也可用 `SLY_PROJECT_DIR` 指定车端工作副本。

| 按键 | 作用 |
|---|---|
| **E / U** | 授予许可或恢复 / 停车并撤权 |
| **A / D** | 临时接管左、右转向 |
| **W** | 请求低速前进，可配合 A/D；松键且路径有效时交回自动 |
| **S** | 制动并保持；停稳后按 E 恢复 |

断图后松开 **W**，车辆停车等待。原许可有效时，20 秒内重新确认本车道可自动交回。显示 `WAIT_REAUTHORIZE` 时，确认车道、停稳后再按 **E**。

窗口失焦会撤权。结束自驾按 **U**，确认车速为零、空挡且 PACMod 失能。人工驾驶结束由驾驶员停车。在 record 窗口按 **Ctrl+C**，等录包显示 `Finalized` 后再拷贝。

## 场地巡线（四终端）

测试圆环右转交接时使用以下四个终端，各终端先 `cd ~/sly_public`。示例按 12 月 3 日起步方向选择左侧外圈。

```bash
bash scripts/e4.sh devices
bash scripts/e4.sh stack --model night --device cuda-private --field-outer left
bash scripts/e4.sh record fusion
bash scripts/e4.sh operator
```

| 命令或参数 | 作用 |
|---|---|
| `bash scripts/e4.sh stop` | 单独请求停车撤权 |
| `--model v3` | 切换傍晚模型；快速脚本也接受末尾参数 `v3` |
| `--stop-sign` | 开启交通停车；确认新停车事件需要视觉和有效牌距 |
| `--field-outer left` / `right` | 按起步行驶方向选外圈侧。用于 `stack` 或 `perception`，启用场地宽度和弯道交接。 |
| `--field-outer off` | 仅用场地宽度。省略此参数使用通用巡线。 |
| `--diagnostics` | 保存附加诊断；快速自驾默认启用 |
| `record lite / vision / fusion` | 状态与指令 / 再加图像和内参 / 再加点云等传感器 |
| `bash scripts/e4.sh diagnose-session --device cuda-private --model night` | 检查车上私有 GPU 环境 |
| `bash scripts/e4.sh repair-gpu` | 安装或修复当前用户的 GPU 环境 |
| `bash scripts/e4.sh perception --model night --device cpu` | CPU 纯感知观察 |

## 取走数据

快速脚本会打印本次目录。拷贝整个目录，保留日志与所有 bag 分卷。

| 内容 | 路径 |
|---|---|
| 自动测试及起步事件 | `~/sly_public/results/e4/auto_*/`，其中 `gem07_*/events.jsonl` 记录起步各阶段 |
| 方向盘人工采集 | `~/sly_public/results/e4/manual_*/` |
| 快速脚本的录包 | 本次目录下的 `record_fusion_*/bag/` |
| 单独启动的 fusion 录包 | `~/sly_public/results/e4/record_fusion_*/bag/` |
