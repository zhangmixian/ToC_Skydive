# ToC_Skydive

本仓库包含 XW5800 左臂与左手 G3 的本机单步控制台，以及给鼠标/截图 AI 使用时的操作说明。

## 下载后怎么用

### 1. 直接运行模拟页面（不需要机器人）

只需要 Linux、Python 3.10+ 和浏览器，不需要安装第三方 Python 包：

```bash
git clone https://github.com/zhangmixian/ToC_Skydive.git
cd ToC_Skydive/xw5800_panel
chmod +x serve serve-live
./serve
```

浏览器打开终端打印的地址，默认是 <http://127.0.0.1:8765/>。

模拟页面可以测试鼠标点击、步进、左臂移动/转动、三指手按钮和停止回执，不会连接真实机器人。

### 2. 正式模式（实机）

实机运行需要 Ubuntu 24.04 自带的 Python 3.12、ROS 2 Jazzy（带 `rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs`）以及下面这些**未随仓库提交的实机运行资产**。从已有实机环境复制或使用本机已有目录，然后导出环境变量：

```bash
cd ToC_Skydive/xw5800_panel

export XW5800_PANEL_WRIST_MAP=/path/to/wrist_distance_map.npz
export XW5800_PANEL_MOTION_WS=/path/to/motion_client/ws/install
export XW5800_PANEL_RUNTIME=/path/to/runtime          # PyAV / Pillow / NumPy
export XW5800_PANEL_AV=/path/to/runtime/av/__init__.py
export XW5800_PANEL_TORSO_CLOCK_ROOT=/path/to/openpi-drawer-release

./serve-live --check
```

`--check` 通过后，只在确认实机网络和物理急停后、并已备好现场验收资料后运行：

```bash
./serve-live --allow-steps
```

页面初始只读/锁定；在本机交互终端输入 `enable 八位会话前缀` 后才会在限定时间内使能。浏览器打开 <http://127.0.0.1:8766/>。页面只监听本机回环地址；从 Mac 访问时在 Mac 终端建立 SSH 转发：

```bash
ssh -N -L 8766:127.0.0.1:8766 用户名@Linux主机地址
```

然后在 Mac 浏览器打开 <http://127.0.0.1:8766/>，并保持浏览器窗口在前台。页面失焦、切换到其他标签页或关闭都会自动停用本页控制。

### 3. 缺失资产和网络要求

仓库只携带源码、页面、测试、文档以及 `vendor/xw5800_bridge/` 只读数学定义，不包含：

- 腕距图 `wrist_distance_map.npz`：用 `XW5800_PANEL_WRIST_MAP` 指定；
- MotionControl 编译安装目录 `motion_client/ws/install`：用 `XW5800_PANEL_MOTION_WS` 指定；
- PyAV / Pillow / NumPy 运行时：用 `XW5800_PANEL_RUNTIME` / `XW5800_PANEL_AV` 指定；
- 腰膝校时用的 `openpi-drawer` 发布目录：默认取 `~/.local/share/openpi-drawer/releases/c8808afb/opt/openpi-drawer`，可用 `XW5800_PANEL_TORSO_CLOCK_ROOT` 覆盖；
- 现场标定、审核记录和测试证据：按 `xw5800_panel/FIELD.md`、`xw5800_panel/PROTOCOL.md` 在现场生成/保留；
- 底部构建的 deb/zip 安装包：仓库不提供，直接运行源码即可。

实机直连还要求 Linux 上有且仅有一个接口配置了 `192.168.25.0/24` 地址，到机器人 `192.168.25.10` 的路由是该接口的直连路由，不能走网关、SSH 或隧道。面板会自动识别当前机器上满足条件的唯一物理网卡，不依赖预设网卡名；如需限制只允许指定网卡，可设置 `XW5800_PANEL_IFACES`（逗号分隔）。网线未接或路由不对时，页面会显示“实机无专网直达路径”并保持锁定。

不同笔记本的网口名、地址和路由可能不同，先在各台笔记本上运行只读采集脚本：

```bash
cd ToC_Skydive/xw5800_panel
python3 probe_env.py
# 或保存 JSON 发给维护者
python3 probe_env.py --json > env-$(hostname).json
```

脚本会打印 OS/Python、ROS 2 Jazzy 关键文件、所有网卡及地址、到机器人的路由、面板资产路径和 `station_link()` 校验结果，不会探测机器人或修改网络。

面板只有模拟模式（`./serve`）和正式模式（`./serve-live --allow-steps`）两个运行模式；没有 bench、只读预览或网页免授权模式。

## 目录

- [`xw5800_panel/README.md`](xw5800_panel/README.md)：完整运行步骤、正式模式授权、鼠标 AI 操作要点和离线测试；
- [`xw5800_panel/LIVE.md`](xw5800_panel/LIVE.md)：吞吐节流、准入、授权、停止交还和网络/资产约束；
- [`xw5800_panel/checks/ui.md`](xw5800_panel/checks/ui.md)：页面控件、状态与浏览器回归说明；
- [`xw5800_panel/FIELD.md`](xw5800_panel/FIELD.md)、[`xw5800_panel/PROTOCOL.md`](xw5800_panel/PROTOCOL.md)：正式现场验收和记录要求；
- [`xw5800_panel/CAMERAS.md`](xw5800_panel/CAMERAS.md)：头部/左腕相机接口；
- [`xw5800_panel/vendor/xw5800_bridge/PROVENANCE.md`](xw5800_panel/vendor/xw5800_bridge/PROVENANCE.md)：vendored 数学文件来源与摘要。

## 安全说明

网页“停止本页”只停止本页在途动作并锁定面板，不能代替物理急停，也不能阻止其他程序抢占机器人。bench 模式跳过现场验收检查，仅用于物理急停在场时的调试；正式运行前必须按 `FIELD.md` 和 `PROTOCOL.md` 完成现场核对。
