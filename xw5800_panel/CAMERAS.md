# XW5800 只读画面接口

后端使用 `from camera_live import CameraFeed`。导入、构造和未启动时的查询不加载 ROS 或编解码组件，不访问设备。只有后端已明确确认本机直连与 DDS 环境时才能调用 `start()`。无直连时不调用。初始化失败抛出异常，后端应报告相机不可用。启动成功表示订阅已经创建，出图仍需各路收到完整关键帧。退出在 finally 中调用 `close()`，先使画面失效，再等执行线程退出，销毁自己的节点及上下文。重复关闭安全。

| 查询 | 固定 ROS 话题 | 方向 |
|---|---|---|
| `latest("head")` | `/camera/head/left/compressed` | 头部左目，原向 |
| `latest("wrist")` | `/camera/left_wrist/left/compressed` | 左腕左目，旋转 0°，无镜像 |
| `latest("external")` | 无 | 固定返回 None |

以上对应本机 active 与 stage/after 副本的 `root/examples/xw5800_bridge/drawer_policy.py` 第 112–114 行。通用 `ros_cameras.py` 默认腕部右目，实际抽屉策略明确指定腕部左目。没有读取历史相机覆盖设置、内置摄像头、视频文件或模拟画面。

`latest(view)` 返回 `(jpeg_bytes, age_ms)` 或 `None`。同一帧重复读取时年龄递增，不刷新时间。后端应按最新查询值设置 cameras，帧接口缺失或过期时返回非 200，禁缓存。页面须及时移除已经失效的画面。图像可用性不代表运动许可。

- 接收 `foxglove_msgs/msg/CompressedVideo` 的 h264。每路独立解码器，支持 Annex B 与四字节大端长度前缀。沿用现场 640×480 规格，要求一条消息一帧。以带 SPS 的 IDR 起步，坏包、重复时间戳、乱序、断流、格式或分辨率异常都拒绝。当前眼失效后等新关键帧，不重用已破坏的预测链。只在内存保留每路最新 JPEG。
- 采用独立 ROS 2 Jazzy Context、单线程执行器、Best Effort、Keep Last 深度 1。禁用应用 ROS 日志初始化、rosout、参数服务和日志服务，不主动发业务消息、控制请求或写文件。ROS 中间件自身仍有发现与节点元数据行为。后端的传感器反馈 age_ms 与图像帧龄独立。
- 仅接受可唯一对应本机系统时钟或单调时钟、距离回调不超过 500 ms 且严格递增的 DDS `received_timestamp`。源帧 `timestamp` 必须非零且严格递增。先将本机 DDS 接收时刻换算到本机单调时间，帧龄包含本机排队、解码、JPEG 编码、读取前等待，以及相对该眼历史最小接收与源戳差的额外积压。任一查询超过 500 ms 即返回 None。源时钟没有保证与主机同步，因此无法测量第一帧之前已存在的固定上游延迟，也不能把此值当成曝光至浏览器显示的完整延迟。时间戳缺失、为零或不兼容会拒绝出图。若源时钟重置，需对来源重新核验，不自动重连。
- `serve-live` 使用本机系统 Python。优先导入可用 PyAV，也可用 `XW5800_PANEL_AV` / `XW5800_PANEL_RUNTIME` 指向本机 PyAV、Pillow、NumPy 所在目录；仍需系统 ROS 2 Jazzy 的 rclpy 与 foxglove_msgs。缺依赖不会换成模拟源。

## 网络与双路有效性

实机 JPEG 响应用 `X-Panel-Frame-Age-Ms` 传递这张图像的本机帧龄。浏览器另计请求开始至当前的耗时，合计达到 500 ms、响应头缺失或数值无效时停用该画面。重复获取同一张图不能延长操作期限。

本机已有证据只确认有线直连路由。工位 `arm_client/dds_cable_only.sh` 第 7–15 行说明办公室无线网络会收到其他工位同网段的 DDS 公告。`motion_client/kairos_mt/README.md` 第 80 行和 `docs/RUNBOOK.md` 第 8 行都要求接线。已有 active 副本 `cli-port/eno1.xml` 只允许 192.168.25.10 上的 UDPv4，禁用内置传输。未在指定材料中发现可独立使用的无线 ROS 转发服务、只读图像桥或接口约定。SSH 可达无法证明 DDS 可达。

`live_transport.route()` 返回唯一可核实的本机 IPv4 字符串，失败抛 RuntimeError。`station_link()` 另返回接口名。通过本机内核路由查询、地址表和主路由表交叉核对，要求到 192.168.25.10 的源地址在唯一的 192.168.25.0/24 直连物理网卡上；自动识别当前机器的接口，不依赖固定网卡名，可用 `XW5800_PANEL_IFACES` 限定。拒绝网关、隧道、虚拟网卡、手工替代网段路由、更具体的覆盖路由、接口歧义和链路失效。查询不探测对端，也不修改网卡。路由判定无法认证设备身份、组播转发能力或现场连通性。务必确认属于目标实机的隔离网络，并在后端固定同一接口地址，链路变化后重新核验。

`CameraFeed.status()` 对 head、wrist、external 分别返回 ready、age_ms、reason、frames。无效时年龄为 null，frames 为本次启动以来有效新画面数。固定订阅各自必须匹配恰好一个发布者，数量不可查、消失或冲突会清图，恢复须等关键帧。亮度范围小于 3 或至少 99.5% 像素亮度不高于 12 时拒收。相同 JPEG 摘要仅沿用首次画面的年龄，计数不增，超过 500 ms 失效。完全静止的清晰画面也可能因重复而失效，画面噪声、循环播放等有变化的异常源无法凭摘要识别。两路均需有效，始终另行核对运动所需反馈、独占和人工授权。

## 独立无线只读验收

仅适用于未来经明确授权、确认目标工位拥有独立二层 Wi-Fi 且能透传 DDS 组播与单播的场合。它不会建立桥接、切换网络、发现任意摄像头或回退有线。当前本机 Wi-Fi 缺少该工位网段，不能据此宣称无线已经接通。

从面板目录在新进程运行以下命令可单独验收相机。该命令会参与 DDS 发现，本次离线开发未运行。

```sh
env -i PATH=/usr/bin:/bin LANG=C.UTF-8 AMENT_PREFIX_PATH=/opt/ros/jazzy ROS_DISTRO=jazzy ROS_VERSION=2 \
  LD_LIBRARY_PATH=/opt/ros/jazzy/lib:/opt/ros/jazzy/lib/x86_64-linux-gnu \
  /usr/bin/python3 -IBS live_transport.py --wifi-readonly
```

验收将 Fast DDS Domain 0 的 UDPv4 白名单限制为唯一无线直连地址。与面板共用的 XML 放在 `/dev/shm` 的私有临时文件中，关闭后清理。启动前和接收中复查路由，轮询中双路需同时有效且各新增至少 3 帧，默认接收观察窗 15 秒。成功输出双路状态 JSON 后退出，超时或路由改变时失败关闭。仅在内存解码，无图像落盘，无控制接口。验收不证明动作或停止回执可用。

## 离线验证

从面板根目录执行 `/usr/bin/python3 -IB checks/wiring_network_test.py`。该套件继承 `checks/live_camera_test.py` 的原相机断言，共用提供发布者计数并交替生成不同有效帧的 ROS 替身。用真实 PyAV 和 Pillow 核对两路 H.264 转 JPEG 的非对称色块方向、排队 12 ms 加处理 17 ms 得 29 ms、500 ms 后 1 ns 过期，以及断流、重复、黑帧、接口冲突、无线白名单和关闭。ROS、内核网络查询、消息和时钟均由替身提供。现场帧戳、方向、实际时延、无线发现及设备身份仍须现场核对。
