# XW5800 机械臂控制台

面板只有两个模式，均不提供底盘控制：

| 模式 | 启动命令 | 默认地址 |
|---|---|---|
| 模拟模式 | `./serve` | <http://127.0.0.1:8765/> |
| 正式模式 | `./serve-live --allow-steps` | <http://127.0.0.1:8766/> |

`./serve-live --check` 只做离线依赖检查，不启动 ROS 或网页，不属于运行模式。

## 1. 运行模拟模式

```bash
cd xw5800_panel
chmod +x serve serve-live
./serve
```

只需要 Python 3.10+ 和浏览器，不需要安装第三方包，也不需要 ROS 或机器人。终端保持运行，浏览器打开终端打印的地址；按 Ctrl+C 退出。直接双击 HTML 文件无法操作。

## 2. 运行正式模式

### 2.1 系统要求和已验证环境

- 已验证环境：Ubuntu 24.04.5 LTS (`noble`) x86_64，Linux `7.0.0-43-generic`，系统 Python `3.12.3`，ROS 2 Jazzy（`rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs`、Fast DDS）；已在该环境完成离线测试、模拟页面和实机只读就绪验证。其他发行版、Ubuntu/ROS/Python 版本未验证。
- `/opt/ros/jazzy`：ROS 2 Jazzy，包含 `rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs` 和 Fast DDS
- 实机专网连接：本机必须有且仅有一个物理网卡拥有 `192.168.25.0/24` 地址，到 `192.168.25.10` 为直连路由。面板自动识别满足条件的唯一物理网卡，不依赖固定网卡名；如需限定只允许某张网卡，可设置 `XW5800_PANEL_IFACES`（逗号分隔）。面板拒绝经网关、SSH 转发、隧道或虚拟网卡的连接。
- 仓库已自带腕距表和 MotionControl 客户端接口；以下路径按本机实际环境指定：

| 环境变量 | 指向 | 说明 |
|---|---|---|
| `XW5800_PANEL_WRIST_MAP` | `wrist_distance_map.npz` | 可选覆盖；仓库已带 `vendor/wrist_distance_map.npz` |
| `XW5800_PANEL_MOTION_WS` | `motion_client/ws/install` | 可选覆盖；仓库已带 `vendor/motion_client/ws/install` |
| `XW5800_PANEL_RUNTIME` | 含 `av`、`PIL`、`numpy` 的 Python 3.12 依赖目录 | 正常实机环境应已有，指定路径即可；默认找 `vendor/runtime` |
| `XW5800_PANEL_AV` | `.../av/__init__.py` | 可选；当 PyAV 不在 `XW5800_PANEL_RUNTIME` 下时单独指定 |
| `XW5800_PANEL_TORSO_CLOCK_ROOT` | `openpi-drawer` 发布目录 | 默认放宽模式不需要；仅严格正式模式需要，可通过环境变量指定或放到 `vendor/openpi-drawer/` |
| `XW5800_PANEL_BRIDGE` | `xw5800_bridge` 数学源码目录 | 可选；仓库已带 `vendor/xw5800_bridge`，一般不用设置 |

仓库携带面板源码、页面、离线测试、文档、`vendor/xw5800_bridge/` 只读数学文件、左臂腕距表 `vendor/wrist_distance_map.npz` 和 MotionControl 客户端接口 `vendor/motion_client/ws/install`；这些无需设置环境变量，默认直接使用。PyAV/Pillow/NumPy 运行时通常已存在于实机环境；腰膝校时 `openpi-drawer` 只在严格正式模式需要，默认无标定走放宽模式，不需要它。现场标定 `station-calibration.json` 和 `evidence/` 验收记录不提交。

### 2.2 不同笔记本先采集本机信息

笔记本的网卡名、接口号和现有地址可能不同。先在目标笔记本运行只读采集脚本：

```bash
cd xw5800_panel
python3 probe_env.py
# 保存完整 JSON
python3 probe_env.py --json > env-$(hostname).json
```

采集内容包括 OS/Python、ROS 2 Jazzy 所需文件、所有 IPv4 网卡及状态、到 `192.168.25.10` 的路由、`station_link()` 校验结果、面板资产路径和当前 `XW5800_*` 环境变量。它不会向机器人发探测包，也不会修改网络。多台笔记本只需分别运行并保存结果，面板运行时会按本机实际情况自动识别网卡。

### 2.3 配置环境变量并离线检查

```bash
cd xw5800_panel

# 首次使用先运行检测脚本，缺什么会报出来
python3 check_env.py

export XW5800_PANEL_RUNTIME=/path/to/runtime
export XW5800_PANEL_AV=/path/to/runtime/av/__init__.py
# 仅严格正式模式需要；默认放宽模式不设置
# export XW5800_PANEL_TORSO_CLOCK_ROOT=/path/to/openpi-drawer-release

./serve-live --check
```

`check_env.py` 会逐项检查系统版本、Python 3.12、ROS 2 Jazzy（含 `foxglove_msgs`）、腕距表、MotionControl 接口、PyAV/Pillow/NumPy 运行目录、直连网卡，以及严格模式才需要的腰膝校时；缺少项会打印 `[FAIL]` 和处理提示，全部通过返回 0，可以接着运行 `./serve-live --allow-steps`。

`./serve-live --check` 通过后会打印“本机静态检查通过…未初始化 ROS。”它只检查依赖文件、数学摘要、网络模块和标定缺项，不连接机器人，也不探测现场。没有 `station-calibration.json` 时默认按放宽模式运行，不检查腰膝校时依赖；放入完整标定和验收记录后才按严格正式模式检查 `openpi-drawer`。若缺少运行时路径，会明确报缺失路径；面板不会回退到模拟画面。

### 2.4 正式模式启动与网页直接控制

先在本机交互终端启动：

```bash
./serve-live --allow-steps
```

如果存在 `station-calibration.json` 及 `evidence/arm` / `evidence/hand` 的签核原件，面板按正式验收记录逐项核对（流程见 [FIELD.md](FIELD.md) 与 [PROTOCOL.md](PROTOCOL.md)）；如果没有任何标定/验收文件，面板会打印警告并以**放宽准入**运行：左臂默认基座轴、手部开闭行程取自 Motion `hand_tune.grip_hand`（通过 Gateway `motion/hand_jog` 执行），跳过现场验收、姿态、碰撞登记和左手时基检查，但保留网页直接控制、专网直连、Control/Motion 独占、关节限位、FK/IK、腕距和停止保护。

浏览器打开 <http://127.0.0.1:8766/>，页面会自动为当前聚焦页面启用网页直接控制，无需在终端输入授权命令。同一时间只有一个控制页；窗口失焦、切到其他标签页或手动点“停用本页”都会停用本页；回到页面或点“启用控制”/按 P 可重新启用。页面失焦、画面/反馈过期或心跳超时都会撤销控制，不会排队、回放或自动复位。

正式模式行为：

- 普通单步失败（规划拒绝、Motion 拒绝、超时、控制权变化等非 `fault` 异常）不会撤销页面控制或锁死页面：执行器停稳并交还当前操作，刷新准入，页面停在当前位置并等待下一条命令。
- Motion 返回 `duration_infeasible`（0.8 秒短于限速所需时间）且尚未运动时，面板解析消息里的最短可行时长并加余量重试，最多重试两次。
- 用户停止/取消或停止/交还未确认（`Unconfirmed`）进入锁定，页面不提供网页“清除异常”或接管按钮；需要现场按验收流程核对后重新启动面板。
- 页面“停止本页”只针对本页在途动作，不是硬件急停。

正式模式使用网页直接控制（仍只监听本机回环），不提供 bench、只读预览、接管或清除异常按钮。已验证的正式验收记录存在时走严格 DDS 控制路径；缺少标定/验收记录时自动使用上述放宽回退。

### 2.5 从 Mac 等另一台电脑打开页面

页面只监听 Linux 本机回环地址，Mac 只需要浏览器和 SSH 端口转发，不需要在 Mac 上运行面板：

```bash
ssh -N -L 8766:127.0.0.1:8766 用户名@Linux主机地址
```

保持 SSH 会话运行，在 Mac 浏览器打开 <http://127.0.0.1:8766/>。Linux 必须保持在前台页面；浏览器失焦、切换标签页、关闭页面或阻止休眠都会停用控制。

## 3. 页面怎么操作

- 顶部左侧是状态：**已使能**、只读、不可用或锁定原因；右侧是 **停用本页 / 启用控制**。
- 左上是 **头部相机** 与 **左腕相机** 双画面，左上角有文字标注；点击非主画面可交换主次画面。
- 中间是末端位姿数值与实时曲线。
- 右上“步进”选择步长：精调 5 mm/1°/2%，细调 10 mm/2°/5%，粗调 30 mm/5°/10%，快速 50 mm/10°/20%。
- 右侧控制区：左臂移动、绕基座轴转动、三指手张开/握合，以及拇指、食指末端、食指根部、中指的单指增减。
- 底部红色“停止本页”立即请求停止并锁定当前页；底部“最近操作”显示每次动作的回执和序号。
- 页面只控制左臂和左手 G3；腰膝只读，不提供底盘控制。

### 给鼠标/截图 AI 的操作约束

1. 只操作前台浏览器窗口，每次只做一次普通左键单击，不要拖动、长按或双击。
2. 点击前确认页面是“已使能”且按钮没有变灰；灰色按钮表示未使能、忙、方向未开放或缺少反馈。
3. 点击后等待 0.5–1.5 秒，读取底部“最近操作”和序号，再决定下一步，不要连续重复点击。
4. 页面打开后会自动启用网页控制；窗口失焦会自动停用，回到页面或点“启用控制”/按 P 可重新启用。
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
python3 -IBS checks/field_review_test.py
node checks/ui_test.mjs
node checks/live_ui_test.mjs
node checks/live_ui_test.mjs --http
```

实机相关测试需要按上文导出运行资产环境变量；测试只使用离线替身，不会连接真实机器人或发送 ROS 控制命令。需要额外环境的部分见 [LIVE.md](LIVE.md)。

以上测试和模拟页面测试在 Ubuntu 24.04.5 LTS x86_64、系统 Python 3.12.3、ROS 2 Jazzy 环境通过；实机只读就绪验证也在同一系统上完成。其他系统版本未验证。

## 5. 常见问题

- **`实机无专网直达路径` / `Gateway 超时`**：Linux 没接到实机 `192.168.25.0/24`，先运行 `python3 probe_env.py` 查看网卡和路由；确认网线已插好、对应物理网卡有 `192.168.25.x/24` 地址，且 `ip route get 192.168.25.10` 直接显示该网卡（不能有 `gateway`/`via`）。若机器有多张网卡需要限定，设置 `XW5800_PANEL_IFACES=本机网卡名`。
- **`PyAV is unavailable` / 缺少 Pillow/NumPy**：把对应 Python 3.12 运行时目录设为 `XW5800_PANEL_RUNTIME`，或用 `XW5800_PANEL_AV` 指定 `av/__init__.py`。
- **腕距表或 MotionControl 接口**：仓库已自带，一般无需设置；如需替换路径，再用 `XW5800_PANEL_WRIST_MAP`、`XW5800_PANEL_MOTION_WS` 覆盖。
- **页面显示“其他页面正在使用”**：另一个页面正在控制实机；关闭或切走另一个页面（自动停用）后，当前页面刷新或点“启用控制”即可重新控制。
- **页面显示异常锁定**：查看底部原因；正式模式按 `FIELD.md` 核对后重新启动面板。
