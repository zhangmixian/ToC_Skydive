# XW5800 机械臂控制台

这是一个本机单步控制面板，有两个独立入口，都不提供底盘控制：

| 入口 | 默认地址 | 用途 |
|---|---|---|
| `./serve` | <http://127.0.0.1:8765/> | 离线模拟左臂与左手 G3，不需要 ROS 或机器人 |
| `./serve-live` | <http://127.0.0.1:8766/> | 实机只读预览 / 单步控制，需要实机网络和 ROS 2 |

## 1. 运行模拟页面

```bash
cd xw5800_panel
chmod +x serve serve-live
./serve
```

只需要 Python 3.10+ 和浏览器，不需要安装第三方包。终端保持运行，浏览器打开终端打印的地址；按 Ctrl+C 退出。直接双击 HTML 文件无法操作。

## 2. 运行实机面板

### 2.1 系统要求

- Linux（开发环境为 Ubuntu 24.04，系统 Python 3.12）
- `/opt/ros/jazzy`：ROS 2 Jazzy，包含 `rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs` 和 Fast DDS
- 实机专网连接：本机必须有且仅有一个物理网卡拥有 `192.168.25.0/24` 地址，到 `192.168.25.10` 为直连路由。面板自动识别满足条件的唯一物理网卡，不依赖固定网卡名；如需限定只允许某张网卡，可设置 `XW5800_PANEL_IFACES`（逗号分隔）。面板拒绝经网关、SSH 转发、隧道或虚拟网卡的连接。
- 以下实机运行资产不随仓库提供，必须本机提供并指定路径：

| 环境变量 | 指向 | 说明 |
|---|---|---|
| `XW5800_PANEL_WRIST_MAP` | `wrist_distance_map.npz` | 左臂腕距表；默认找 `vendor/wrist_distance_map.npz` |
| `XW5800_PANEL_MOTION_WS` | `motion_client/ws/install` | MotionControl 定义的 ROS 安装目录；默认找 `vendor/motion_client/ws/install` |
| `XW5800_PANEL_RUNTIME` | 含 `av`、`PIL`、`numpy` 的 Python 3.12 依赖目录 | **不会自动下载**；默认找 `vendor/runtime` |
| `XW5800_PANEL_AV` | `.../av/__init__.py` | 可选；当 PyAV 不在 `XW5800_PANEL_RUNTIME` 下时单独指定 |
| `XW5800_PANEL_TORSO_CLOCK_ROOT` | `openpi-drawer` 发布目录 | 腰膝校时依赖；默认 `~/.local/share/openpi-drawer/releases/c8808afb/opt/openpi-drawer` |
| `XW5800_PANEL_BRIDGE` | `xw5800_bridge` 数学源码目录 | 可选；仓库已带 `vendor/xw5800_bridge`，一般不用设置 |

仓库只携带面板源码、页面、离线测试、文档和 `vendor/xw5800_bridge/` 只读数学文件；`wrist_distance_map.npz`、MotionControl 安装、PyAV/Pillow/NumPy、现场标定 `station-calibration.json` 和 `evidence/` 验收记录都不提交。

### 2.1.1 不同笔记本先采集本机信息

笔记本的网卡名、接口号和现有地址可能不同。先在目标笔记本运行只读采集脚本：

```bash
cd xw5800_panel
python3 probe_env.py
# 保存完整 JSON
python3 probe_env.py --json > env-$(hostname).json
```

采集内容包括 OS/Python、ROS 2 Jazzy 所需文件、所有 IPv4 网卡及状态、到 `192.168.25.10` 的路由、`station_link()` 校验结果、面板资产路径和当前 `XW5800_*` 环境变量。它不会向机器人发探测包，也不会修改网络。多台笔记本只需分别运行并保存结果，面板运行时会按本机实际情况自动识别网卡。

### 2.2 配置环境变量并离线检查

```bash
cd xw5800_panel

export XW5800_PANEL_WRIST_MAP=/path/to/wrist_distance_map.npz
export XW5800_PANEL_MOTION_WS=/path/to/motion_client/ws/install
export XW5800_PANEL_RUNTIME=/path/to/runtime
export XW5800_PANEL_AV=/path/to/runtime/av/__init__.py
export XW5800_PANEL_TORSO_CLOCK_ROOT=/path/to/openpi-drawer-release

./serve-live --check
```

检查通过会打印“本机静态检查通过…未初始化 ROS。”它只检查依赖文件、数学摘要、网络模块和标定缺项，不连接机器人，也不探测现场。若缺少资产，会明确报缺失路径；面板不会回退到模拟画面。

### 2.3 实机只读预览

确认实机网络和现场安全后运行：

```bash
./serve-live
```

浏览器打开 <http://127.0.0.1:8766/>。先确认页面处于只读/锁定状态，再核对头部相机、左腕相机和反馈数值。面板通过 `timestamp` 和本机时钟检查数据新鲜度；缺失或过期时显示原因，不自动改道或切换模拟。

### 2.4 bench 调试控制（需物理急停在场）

```bash
./serve-live --allow-steps --bench
```

`--bench` 必须和 `--allow-steps` 同时使用。它跳过现场验收、姿态和左手时基检查，仅开放左臂和左手 G3；保留实机直达网络检查、唯一服务、Motion/Control 空闲与交还、关节限位、FK/IK、腕距、停止保护和连续静止检查。

打开页面后会自动取得当前页控制权，无需在终端输入授权码。多个页面同时打开时，同一时间只允许一个控制页；如果旧页面还占着控制，新页面顶部按钮显示为 **“接管本页”**，点击后当前前台页面接管，旧页面在下一次心跳失去控制。

bench 页面行为：

- **“清除异常”**：只在停止/交还未确认导致 `fault` 锁定时显示。点击后服务端核实 Motion/Control 已空闲且机械臂连续静止，再清除本页异常锁并重新核验；不满足条件会拒绝并继续锁定。
- **普通单步失败**（规划拒绝、Motion 拒绝、超时、控制权变化等非 `fault` 异常）不会撤销页面控制或锁死页面：停在当前位置并刷新准入，底部显示“动作未完成，已停在当前位置，可继续下一条”，可继续下一条命令。
- **Motion `duration_infeasible`**：左臂 `cartesian_goal` 首次仍请求 800 ms；若 Motion 表示路径按限速需要更久且尚未运动，会解析消息里的最短可行时间并加余量重试，最多重试两次。
- **用户停止 / 取消**或停止/交还未确认会进入锁定。页面“停止本页”只针对本页在途动作，不是硬件急停。

bench 面板的三指手使用 Motion status 的左手 `grip_hand` 开闭配置，经 `motion/hand_jog` 绝对四槽目标执行并在到位/停稳后交还；“复位”按钮使用面板内保存的 reset 位置。bench 不等同于正式四槽限位与现场验收。

### 2.5 正式单步模式

正式单步需要 `station-calibration.json`、独立验收记录和 `evidence/arm` / `evidence/hand` 的签核原件，流程见 [FIELD.md](FIELD.md) 与 [PROTOCOL.md](PROTOCOL.md)。满足条件后启动：

```bash
./serve-live --allow-steps
```

页面初始仍锁定；读取页面会话前 8 位，在本机交互终端输入 `enable 八位前缀`，回到同一页面后获得短期授权。失焦、停用、画面/反馈过期、心跳超时等都会撤销授权，不会排队、回放或自动复位。

### 2.6 从 Mac 等另一台电脑打开页面

页面只监听 Linux 本机回环地址，Mac 只需要浏览器和 SSH 端口转发，不需要在 Mac 上运行面板：

```bash
ssh -N -L 8766:127.0.0.1:8766 用户名@Linux主机地址
```

保持 SSH 会话运行，在 Mac 浏览器打开 <http://127.0.0.1:8766/>。Linux 必须保持在前台页面；浏览器失焦、切换标签页、关闭页面或阻止休眠都会停用控制。

## 3. 页面怎么操作

- 顶部左侧是状态：**已使能**、只读、不可用或锁定原因；右侧是 **启用控制 / 停用本页 / 接管本页**。
- 左上是 **头部相机** 与 **左腕相机** 双画面，左上角有文字标注；点击非主画面可交换主次画面。
- 中间是末端位姿数值与实时曲线（实机页面包含实时曲线面板）。
- 右上“步进”选择步长：精调 5 mm/1°/2%，细调 10 mm/2°/5%，粗调 30 mm/5°/10%，快速 50 mm/10°/20%。
- 右侧控制区：左臂移动、绕基座轴转动、三指手张开/握合/复位，以及拇指、食指末端、食指根部、中指的单指增减。
- 底部红色“停止本页”立即请求停止并锁定当前页；底部“最近操作”显示每次动作的回执和序号。
- 页面只控制左臂和左手 G3；腰膝只读，不提供底盘控制。

### 给鼠标/截图 AI 的操作约束

1. 只操作前台浏览器窗口，每次只做一次普通左键单击，不要拖动、长按或双击。
2. 点击前确认页面是“已使能”且按钮没有变灰；灰色按钮表示未使能、忙、方向未开放或缺少反馈。
3. 点击后等待 0.5–1.5 秒，读取底部“最近操作”和序号，再决定下一步，不要连续重复点击。
4. 看到“其他页面正在使用”时点顶部“接管本页”；看到异常锁定和“清除异常”时点“清除异常”并等待恢复“已使能”。
5. 看到“动作未完成，已停在当前位置，可继续下一条”表示普通单步失败，机器人已停住，不要把它当成页面锁死。
6. 除非需要立即停止动作，不要点击“停止本页”，它会进入停止/交还确认并可能锁定页面。

更完整的键位和状态表见 [checks/ui.md](checks/ui.md)。

## 4. 离线验证

```bash
cd xw5800_panel
python3 -IBS checks/wiring_backend_test.py
python3 -IBS checks/live_backend_test.py
python3 -IBS checks/backend_test.py
python3 -IBS checks/arm_time_test.py
python3 -IBS checks/stamp_diagnostics_test.py
python3 -IBS checks/field_review_test.py
node checks/ui_test.mjs
node checks/live_ui_test.mjs
node checks/live_ui_test.mjs --http
```

实机相关测试需要按上文导出运行资产环境变量；测试只使用离线替身，不会连接真实机器人或发送 ROS 控制命令。需要额外环境的部分见 [LIVE.md](LIVE.md)。

## 5. 常见问题

- **`实机无专网直达路径` / `Gateway 超时`**：Linux 没接到实机 `192.168.25.0/24`，先运行 `python3 probe_env.py` 查看网卡和路由；确认网线已插好、对应物理网卡有 `192.168.25.x/24` 地址，且 `ip route get 192.168.25.10` 直接显示该网卡（不能有 `gateway`/`via`）。若机器有多张网卡需要限定，设置 `XW5800_PANEL_IFACES=本机网卡名`。
- **`PyAV is unavailable` / 缺少 Pillow/NumPy**：把对应 Python 3.12 运行时目录设为 `XW5800_PANEL_RUNTIME`，或用 `XW5800_PANEL_AV` 指定 `av/__init__.py`。
- **缺少腕距表或 MotionControl 定义**：设置 `XW5800_PANEL_WRIST_MAP`、`XW5800_PANEL_MOTION_WS`；仓库不包含这些实机运行资产。
- **页面显示“其他页面正在使用”**：另一个标签页/浏览器还占用控制，在当前前台页面点“接管本页”。
- **页面显示异常锁定**：查看底部原因；bench 模式且显示“清除异常”时可点击，正式模式需按 `FIELD.md` 完成验收和授权。
