# ToC_Skydive

本仓库包含 XW5800 左臂与左手 G3 的本机单步控制台，以及给鼠标/截图 AI 使用时的操作说明。

## 已验证环境

- 操作系统：Ubuntu 24.04.5 LTS (`noble`) x86_64，Linux `7.0.0-43-generic`
- Python：系统 Python `3.12.3`
- ROS 2：Jazzy（`rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs`、Fast DDS）
- 验证范围：在该环境完成离线测试、模拟页面与浏览器测试，并在 XW5800 实机上完成只读就绪验证

其他 Linux 发行版、Ubuntu 版本、ROS 2 发行版或 Python 版本未经验证。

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

实机运行需要 Ubuntu 24.04 自带的 Python 3.12、ROS 2 Jazzy（带 `rclpy`、`geometry_msgs`、`sensor_msgs`、`foxglove_msgs`）。仓库已包含左臂腕距表 `vendor/wrist_distance_map.npz` 和 MotionControl 客户端接口安装 `vendor/motion_client/ws/install`，无需额外路径。PyAV/Pillow/NumPy 运行时正常实机环境应已有，按实际路径指定即可。默认没有标定/验收资料时走**放宽正式模式**，不需要腰膝校时 `openpi-drawer`；只有以后启用严格正式模式（放入 `station-calibration.json` 和验收记录）时才需要指定它：

```bash
cd ToC_Skydive/xw5800_panel

export XW5800_PANEL_RUNTIME=/path/to/runtime          # PyAV / Pillow / NumPy
export XW5800_PANEL_AV=/path/to/runtime/av/__init__.py
# 仅严格正式模式需要；默认放宽模式不用设置
# export XW5800_PANEL_TORSO_CLOCK_ROOT=/path/to/openpi-drawer-release

# 首次使用先做环境检测，缺什么会逐项报出
python3 check_env.py

./serve-live --check
```

首次使用建议先运行 `python3 check_env.py`，逐项确认系统、Python 3.12、ROS 2 Jazzy、腕距表、MotionControl 接口、运行时和直连网卡是否齐备；并通过 `--check` 后，在确认实机网络和物理急停后运行：

```bash
./serve-live --allow-steps
```

浏览器打开 <http://127.0.0.1:8766/> 后页面会直接启用网页控制，无需在终端输入授权命令；窗口失焦、切换标签页或手动停用会自动停用本页，切回或点“启用控制”即可重新启用。页面只监听本机回环地址；从 Mac 访问时在 Mac 终端建立 SSH 转发：

```bash
ssh -N -L 8766:127.0.0.1:8766 用户名@Linux主机地址
```

然后在 Mac 浏览器打开 <http://127.0.0.1:8766/>，并保持浏览器窗口在前台。页面失焦、切换到其他标签页或关闭都会自动停用本页控制。

### 3. 运行依赖和网络要求

仓库携带源码、页面、测试、文档、`vendor/xw5800_bridge/` 只读数学定义、`vendor/wrist_distance_map.npz` 腕距表和 `vendor/motion_client/ws/install` 客户端接口（后两者自动使用，也可用 `XW5800_PANEL_WRIST_MAP`、`XW5800_PANEL_MOTION_WS` 覆盖）。不包含：

- PyAV / Pillow / NumPy 运行时：正常实机环境应已有，用 `XW5800_PANEL_RUNTIME` / `XW5800_PANEL_AV` 指定路径即可；
- 腰膝校时用的 `openpi-drawer` 发布目录：默认放宽模式不需要；仅严格正式模式（存在 `station-calibration.json` 和验收记录）需要，通过 `XW5800_PANEL_TORSO_CLOCK_ROOT` 指定，或放到面板目录 `vendor/openpi-drawer/`；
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

面板只有模拟模式（`./serve`）和正式模式（`./serve-live --allow-steps`）两个运行模式；正式模式使用网页直接控制，页面失焦自动停用；没有 bench、只读预览、接管或清除异常模式。

## 目录

- [`xw5800_panel/README.md`](xw5800_panel/README.md)：完整运行步骤、首次环境检测、网页直接控制、鼠标 AI 操作要点和离线测试；
- [`xw5800_panel/LIVE.md`](xw5800_panel/LIVE.md)：吞吐节流、准入、网页直接控制、停止交还和网络/资产约束；
- [`xw5800_panel/checks/ui.md`](xw5800_panel/checks/ui.md)：页面控件、状态与浏览器回归说明；
- [`xw5800_panel/FIELD.md`](xw5800_panel/FIELD.md)、[`xw5800_panel/PROTOCOL.md`](xw5800_panel/PROTOCOL.md)：正式现场验收和记录要求；
- [`xw5800_panel/CAMERAS.md`](xw5800_panel/CAMERAS.md)：头部/左腕相机接口；
- [`xw5800_panel/vendor/xw5800_bridge/PROVENANCE.md`](xw5800_panel/vendor/xw5800_bridge/PROVENANCE.md)：vendored 数学文件来源与摘要。

## 安全说明

网页“停止本页”只停止本页在途动作并锁定面板，不能代替物理急停，也不能阻止其他程序抢占机器人。默认无标定/验收资料时使用放宽准入，跳过现场验收、姿态范围、碰撞登记和左手时基检查；正式运行前必须按 `FIELD.md` 和 `PROTOCOL.md` 完成现场核对。
