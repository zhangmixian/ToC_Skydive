# XW5800 机械臂控制台

有两个独立入口，都不提供底盘控制。首次做鼠标点击实验请用模拟入口。

| 入口 | 默认本机地址 | 可以做什么 |
|---|---|---|
| `./serve` | http://127.0.0.1:8765/ | 离线模拟左臂和左手 G3。可用鼠标模型点击测试。 |
| `./serve-live` | http://127.0.0.1:8766/ | 默认只读，接收相机和姿态反馈。左臂及手部单步另有准入条件，现场验收前锁定。 |

仅检查本机文件时运行 `./serve-live --check`，不会启动 ROS 或网页。真实反馈需要能直达工位网段的 Wi-Fi 或有线连接以及可用的 ROS 2 数据通道。通过 SSH 跳转登录 Orin 不能为这个面板转发 DDS。没有反馈时显示缺失值，页面不会切换到模拟。网页停止只锁定面板，不能停止其他程序或代替实机急停。

实际反馈订阅、网络要求和限制见 [LIVE.md](LIVE.md) 及 [相机说明](CAMERAS.md)，现场验收要求见 [FIELD.md](FIELD.md) 与 [PROTOCOL.md](PROTOCOL.md)。

## 本仓库包含的运行资产

仓库携带面板源码、页面、离线测试、文档和只读数学定义 `vendor/xw5800_bridge/`。以下工位运行资产不提交，放在运行主机上并通过环境变量指定：

- `XW5800_PANEL_WRIST_MAP`：工位 `wrist_distance_map.npz`
- `XW5800_PANEL_MOTION_WS`：MotionControl `ws/install`
- `XW5800_PANEL_RUNTIME`：PyAV/Pillow/NumPy 运行时目录
- `XW5800_PANEL_AV`：PyAV `av/__init__.py`
- `XW5800_PANEL_IFACES`：可选的网卡白名单覆盖
- 系统还需要 ROS 2 Jazzy 的 `rclpy` 与 `foxglove_msgs`

## 启动

```bash
cd xw5800_panel
./serve        # 离线模拟
./serve-live   # 实机只读预览
```

打开终端打印的本机地址，保持终端运行。若端口已被占用，在命令末尾加 `--port 0`，打开终端打印的地址。退出时在终端按 Ctrl+C。直接双击 HTML 文件无法操作。

## bench 调试模式

现场允许并确保物理急停在场时：

```bash
./serve-live --allow-steps --bench
```

bench 模式跳过现场验收、姿态和左手时基检查，仅开放左臂；保留关节限位、FK/IK、停止保护、工位直达网络校验和 Motion/Control 空闲检查。打开页面后自动获得本页控制，无需终端授权；窗口失焦、页面关闭或手动停用会自动撤销。

bench 页面行为：

- 页面为面板侧异常锁定提供 **“清除异常”** 按钮：服务端先核实 Motion/Control 已空闲并保持、机械臂连续静止，再清除本地 `fault` 并重新核验；条件不满足时拒绝并保留锁定。
- 普通单步失败（例如 Motion 拒绝、超时或控制权被抢）会尽量停稳并释放当前操作，保持页面可用，停在当前位置等待下一条命令；只有停止/交还未确认或用户停止/取消的 `fault` 才锁定页面。
- bench 左臂单步若被 Motion 以 `duration_infeasible`（0.8 秒短于限速所需时间）拒绝且尚未运动，会自动读取消息里的最短可行时长并加余量重试（最多两次），避免 0.8 秒边缘失败。
- bench 下如果另一个页面正在占用控制，新页面顶部的“启用控制”会变为 **“接管本页”**，点击后由当前前台页面接管 bench 控制，旧页面在下次心跳失去控制。

bench 的 G3 使用 Motion status 的左手 `grip_hand` 开闭配置，经 `motion/hand_jog` 绝对四槽目标执行并确认到位后停止交还；面板“复位”按钮使用面板内保存的 reset 位置。bench 不等同于正式四槽限位与现场验收。

## 鼠标 AI 操作要点

- 只操作前台浏览器窗口；失焦或切换标签页会自动停用本页。
- 每次只做一次普通左键单击，点击后等待并读取底部“最近操作”回执，不要连点或长按。
- 顶部显示“其他页面正在使用”时点“接管本页”；显示异常锁定时点“清除异常”并等待重新“已使能”。
- 页面左上是头部相机与左腕相机，右上是步进和左臂移动/转动按钮，右手区是三指手与单指按钮，底部是回执与停止按钮。
- 页面只控制左臂和左手 G3；腰膝只读，不提供底盘控制。

详细键位、状态含义和浏览器回归说明见 [checks/ui.md](checks/ui.md)。

## 离线验证

```bash
cd xw5800_panel
python3 -IBS checks/wiring_backend_test.py
python3 -IBS checks/live_backend_test.py
python3 -IBS checks/backend_test.py
node checks/ui_test.mjs
node checks/live_ui_test.mjs
node checks/live_ui_test.mjs --http
```

运行实机相关测试时按 [LIVE.md](LIVE.md) 导出上述环境变量。测试不会连接真实机器人或发送 ROS 控制命令。
