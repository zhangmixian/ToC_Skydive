# XW5800 本机单步面板

**左臂与 G3 已接入正式启动路径，当前现场可动轴为零。** 本机没有本站运动标定及停稳验收记录。腰膝仅接收反馈并参与姿态、静止和互斥检查。所有正向运动结果来自隔离替身。网页停止只针对本页在途动作，不能替代急停。

在面板目录执行离线自检。该命令只核对本机软件定义、数学文件和标定缺项，不启动 ROS，不探测现场。

    cd xw5800_panel
    ./serve-live --check

`./serve` 保持纯模拟，端口 8765。以下为以后现场允许时的使用方式，本次现场暂停期间没有实际运行。

面板直接使用工位 ROS 2 接口。只读预览和单步都不依赖 `openpi start` 启动的抽屉 TUI，面板也不调用 new1209u5 流执行器。单步和策略共用 Motion 与 Control，现场必须保证排他。面板会检查所有权和交接状态，不能据此认定另一程序不会同时发起控制。

1. 确认工位身份和隔离专网后，只读预览用 `./serve-live`，在本机浏览器访问 http://127.0.0.1:8766/ 。直连检查通过才建立 ROS 参与者和传感器订阅。先确认动作锁定，再核对头部和左腕左目画面是否分别更新、帧龄是否在 500 ms 内，以及末端、左臂七轴、手指弧度和腰膝反馈是否在 250 ms 内。错误时显示原因与未知值，无自动改道或切模拟。Ctrl+C 退出。
2. 现场完成标定和保护验收后，单独启动 `./serve-live --allow-steps`。该模式载入 Station，先查只读状态和限位，网页仍锁定。未通过检查时无法取得许可。手部发布器只在授权后的单次手部命令中创建。
3. 读取浏览器会话前八位，切到本机交互终端，输入 `enable 八位前缀`，在 10 秒内回到同一页面。服务端在新心跳时复核，一次授权最多 30 秒，无法在线续期。浏览器或鼠标模型只能点已开放的动作。失焦、手动停用、终端 `lock`、终端断开、任一路画面过期、反馈异常、直达地址变化或心跳超过 1.2 秒即撤销。切回原页要重新人工授权。无队列、回放、复位或自动回位。
4. 停止按钮立即撤销本页许可。若显示停止待确认，须查看后续回执。代号变化、交还不明或回执失败一律锁住，禁止盲目补发。网络中断时本机无法保证停止请求送达，独立制动依靠控制端，须事先实测。

## 临时 bench 模式（跳过现场验收，仅供物理急停在场时调试）

    ./serve-live --allow-steps --bench

该模式必须同时带 `--allow-steps`，不要求终端授权：打开页面后自动进入本页控制，无需输入 `enable`。同一时间只允许一个页面持有控制；窗口失焦或隐藏、手动点“停用本页”、停止、画面或反馈异常、心跳超过 1.2 秒或页面关闭都会撤销；页面可点“启用控制”重新取得，仍不需要终端操作。它显式跳过 `station-calibration.json`、独立验收原件、姿态范围、碰撞模型登记和左手时基检查，开放左臂 12 个方向及 G3 10 个方向。bench 的 G3 使用 Motion status 的左手 grip_hand 开闭配置，经 `motion/hand_jog` 绝对四槽目标执行并确认到位后停止交还，不等同于正式四槽限位与独立验收。仍保留工位直达网络校验、唯一服务、Motion/Control 空闲与交还、故障/急停、在线关节限位、FK/IK/腕距、单步 0.8 s、请求代号、停止交还和连续静止检查。它不等于现场验收，不能替代 `FIELD.md` 的停稳与排他证据；物理急停不能防止自碰、其他程序抢占或误操作，现场须自行承担风险。

bench 左手 grip_hand 当前四槽（拇指、食指末端、食指根部、中指）为：open_position `[1.3352, 0.3577, 0.0102, 0.0000]`，closed_position `[0.4057, 0.6693, 0.8404, 0.6693]`（通过 `motion/settings grip_hand` 写入并持久化）；面板三指手区的“复位”按钮目标为 reset_position `[1.1590, 0.4028, 0.2826, 0.3470]`。Motion 的 `grip_hand` 格式只接受 open/closed，复位位置保存在面板内。手部单步按实际停稳、校准端点和进度容差判断到位，手部超时上限 5 秒，避免接近开闭端点时误等候到 22 秒。

bench 的控制 RPC 走机器人 HTTP Gateway v2（与 Robot Viewer 相同的控制通道，默认机械臂板 `192.168.25.201:8767`，可用环境变量 `XW5800_ARM_GATEWAY` 覆盖），目标仍是末端位姿 `/motion/cartesian_goal`；反馈、画面和 `controller_state` 仍走 DDS。

bench 模式单步关节变化上限为 0.8 rad（正式模式保持 0.5 rad）；左臂单步规划不再因真实手指反馈接近上限而被拦截。本地关节限位与 Motion 合同一样扣除 0.02 rad 余量，避免本地 IK 通过但 Motion 报 `goal_out_of_limits`；Motion 拒绝时会把具体关节和原因带回页面。错误“单步关节位移过大”表示局部 IK 解相对当前关节的变化超过该上限（旧版本为 0.08 rad，3 cm/5 cm 档会频繁触发），仍会核对 FK/IK 残差、关节限位、腕距与 Motion 规划。

bench 交还确认允许制动/释放后的短暂沉降瞬态：在 1 秒窗口内重新开始连续 40 ms 静止计时，确认静止后交还；若到窗口结束仍未静止才进入 `Unconfirmed` 并锁定。正式模式仍对任何中途移动立即拒绝。

bench 页面为面板侧异常锁定提供“清除异常”按钮（`clear_fault`）。服务端只在 bench 模式、页面会话有效且 Control/Motion 已空闲并保持、机械臂连续静止时清除本地 `fault` 和残留操作权，然后重新核验准入并恢复本页控制；控制被占用、未保持、反馈移动或中断时拒绝清除并继续锁定。正式模式仍不提供清除入口。

普通单步失败（规划拒绝、Motion 拒绝、超时或操作中控制权变化等非 `fault` 异常）不会撤销页面控制或锁定页面：执行器会停止并交还当前操作，刷新准入报告，页面停在当前位置并等待下一条命令。只有停止/交还未确认（`Unconfirmed`，进入 `fault`）才锁定页面；bench 可点“清除异常”在重新核实控制空闲和静止后解除。

bench 左臂 `cartesian_goal` 首次仍以 `duration_ms=800` 请求；若 Motion 返回 `duration_infeasible`（路径按限速需要更长时间）且尚未运动，面板从消息读取最短可行时长并加余量重试，最多重试两次。bench 同一时间仍只允许一个控制页面；若旧页面仍持有控制，当前前台页面顶部会把“启用控制”显示为“接管本页”，点击后显式转移控制，旧页面在下次心跳自动失去控制。

## 文件与准入

`live_transport.py` 自动探测本机满足条件的唯一物理网卡：该接口有且仅有一个有效的 `192.168.25.0/24` 地址，到 `192.168.25.10` 的路由直达该接口，网卡支持组播。它不依赖固定网卡名；可用 `XW5800_PANEL_IFACES` 显式限定接口名。Fast DDS 只绑定核验过的 IPv4 地址。SSH 可在另有管理链路时管理笔记本，普通 TCP 端口转发无法提供 UDPv4 发现和数据通道。网关、隧道、虚拟网卡、多接口同网段均会被面板拒绝。

仓库只携带面板源码和 `vendor/xw5800_bridge/` 只读数学文件；实机运行需要本机提供腕距表、MotionControl 定义、PyAV/Pillow/NumPy 和 ROS 2 Jazzy，分别用 `XW5800_PANEL_WRIST_MAP`、`XW5800_PANEL_MOTION_WS`、`XW5800_PANEL_RUNTIME`、`XW5800_PANEL_AV` 指定；不同笔记本可先运行 `probe_env.py` 采集本机网卡/路由/资产信息，需要限定接口时用 `XW5800_PANEL_IFACES=网卡名`。

Fast DDS 读取 XML 前会核对真实文件路径。面板在 `/dev/shm` 创建权限为 0600 的临时 XML，关闭相机和反馈后清理。如有 `XMLPARSER Error`，请停止面板，检查专网配置是否加载。网页能打开或显示“初始锁定”均不能证明网卡隔离生效。

只读预览可显示来自 `base_link` 或 `left_base_link` 的相对末端位姿，顶部标明实际坐标系。更换坐标系会清除原点并重新配对。采样时延只统计通过检查的反馈，顶部会分别提示缺失或异常的通道。只读面板对每组末端和七轴要求同一测量源戳，配对误差为零，满足 30 ms 内的要求。

左臂预览每轮等待 50 ms，通过专网只读查询一次 `/control/manager` 的 status。通过请求序号、唯一服务与 RTPS 回包源戳，用前后两次往返界定 Control 系统时间相对于笔记本 CLOCK_MONOTONIC_RAW 的区间。Control 0.5.20 七轴按系统时间标记测量，Motion 0.6.21 末端沿用同一源戳。时钟连续且相对速率在 0.9 到 1.1 之间时按区间向外舍入，预览采样时延取上界。单次往返或测量时间区间宽度超过 10 ms、观测间隔超过 120 ms、时钟跳变或配对缺失时清空该组预览。反馈时效上限仍为 250 ms。网页状态的 `stamp_diagnostics.arm_clock` 包含往返耗时、接受观测数、配对数、失效计数、原因和帧龄区间。

预览保持只读隔离。手动启动时独立采集同戳样本，用帧龄上界复核左臂点动和停稳。腰膝使用独立的只读 Cora 进程 `torso_time.py`。它复用本机 c8808afb 安装包的 `torso_clock.BodyClock`，只查 `torso/manager` 的 status，校验唯一服务、客户端及请求编号、原始 RTPS 回包，沿用已核验的专网网卡白名单。与 ROS 2 Jazzy 隔离加载两套 DDS 库。失败时清空数据，丢弃失效客户端，重新发现后须取得两次有效观测。代码或依赖摘要变动、源戳倒退、校时中断时锁定。腰膝反馈只用于姿态和静止检查。

左手 `measured` 表示 Control 采用测量源戳。本机参考源码 `../ref/mc-control/app/plugins/physical/g3_hand.hpp` 的 `g3Components` 和 `onStatus` 以及 `xw5800_system.cpp` 的接收分支支持 GD 461 和 LKS 562。左侧 GD 组件 9 具备四槽映射，LKS 组件 11、12 分别对应协议槽 0–1、2–3。不能由此确定现场每帧、每槽的实际来源，仍须核对运行版本、样本来源与各板授时状态、应答年龄和误差上界。预览要求 Control 报告校时、左手健康、包含左手同步配置和近期同步应答，再检查源戳微秒精度、递增、发送与接收顺序。按同步标称时间估算左手时延，仅供显示。同步计数由多个板卡共用，无法据此确认左手板的最大时钟误差。`stamp_diagnostics.hand_clock.preview_only` 为 true 时，数据不进入运动或停稳判断。正式模式仍需左手静止反馈的可靠时基。单独点动左臂无需 G3 开闭行程标定。现场若提供左手板同步误差上界及对应检查接口，须先实现并验证其对测量时延上界的约束，才能使用该时间来源。笔记本上以临时用户服务加载的预览可用 `systemctl --user stop xw5800-panel-preview` 退出，服务不随开机启动。

## 左臂和左手模型

本机模型为 `../ref/mc-motion/app/models/xw5800_2c_g3/arm_left_g3/arm_left_g3_body_guard.urdf`，SHA-256 为 `b872db9b03be88a4ec657364afec552f0a7161cfecaf832ce9c77dc299e63909`。与面板锁定的 `openpi-drawer/examples/xw5800_bridge/joint_bounds.py` 一致，`joint1…7` 按序对应 `arm_left_link1_joint…arm_left_link7_joint`，绕各自局部 +Z 转动。V1.5 的 `tool_fixed` 相对 `link7` 平移为 (0, −0.05462, 0) m，RPY 为 (1.5708, 0, 0) rad。旧 `../ref/xw5800_2c_urdf/assemblies/arm_left_g3.urdf` 的 J2 下限和 J7 上限不同。面板沿用 Motion 配套的运动学与在线限位检查。

| 面板槽 | 功能 | Motion 模型关节 | 左手反馈与命令 | 面板上限 rad，未扣余量 |
|---|---|---|---|---|
| 0 | 拇指 | g3_l41j | left_g3_l41j | 1.4835 |
| 1 | 食指末端 | g3_l32j | left_g3_l32j | 1.5707963 |
| 2 | 食指根部 | g3_l31j | left_g3_l31j | 1.5707963 |
| 3 | 中指 | g3_l11j | left_g3_l11j | 1.5707963 |

按锁定的 `hand_model.py` 当前代槽序匹配名称，不能按 XML 出现次序取数。四槽 URDF 范围均为 [0, 1.5707963] rad。面板保留拇指更严上限和各槽上界 0.02 rad 余量，现场限位更严时取交集。模型范围只提供静态保护，不能据此推导开闭端点、在线限位、实际授时或制动能力。

Motion 的左右臂各用自己的基座，话题名区分两侧。单步按现场记录 pose_source 匹配 base_link 或 left_base_link。每次取样用左臂七轴正解复核，工具点偏差超过 1 mm 或方向差超过 0.3° 即拒绝。平移按左臂自身基座 X/Y/Z 轴，Rx/Ry/Rz 按右手定则绕经过当前工具点且平行于对应基座轴的直线转动。读数展示相对首帧姿态的 Rz Ry Rx 分解角，连续绕不同轴转动时与按钮角度不逐项相加。

Control 管理端须确认空闲、代号 0 和停止保持。控制器统计中的非零代号只有在明确报告 `standby`、无所有者且与管理端的上一次释放代号一致时才可解释为历史代号。本页交还时还须核对本次代号及连续静止反馈。Motion 报告失败的操作仍会阻止点动。

实机 HTTP 层只允许左臂和手部的单步方向。即便下层报告腰膝可用，实机页也会拒绝。停止期间 `stop_status` 为 `pending`，执行器无法确认交还时为 `unconfirmed`。仅在本页这次取消收到与持有代号一致的 last_release_generation 和连续停稳反馈时为 `confirmed`。其余情况为 null，不能从停止按钮、页面已锁定或无在途动作推断设备已经停稳。交还后若观测到运动、控制权变化或反馈中断，停稳检查失败。

G3 命令以最近 250 ms 内至多 400 条有效机械臂反馈估计机器人时间，取源戳减接收单调时间的最大值，与工位客户端采用同一估算方式。命令在最后一次准入复查后打戳，提前 24 ms。原有源戳、接收戳和本机时钟检查继续生效。若现场时钟基准不一致或延迟过大，仍须保持锁定，不能据此证明控制端实际收到的提前量。

- `live_start.py` 使用 `live_transport.station_link()`，在 DDS 初始化前后复核同一网卡和 IPv4 地址。Fast DDS 采用单接口 UDPv4、Domain 0。单步模式运行中一旦检测到网卡或地址变化，或无法核验链路，本次进程持续锁定，即使原路径恢复也须重新核验工位并重启面板。SSH 可达不能证明 ROS 可达。入口只监听本机回环。网络与图像细节见 CAMERAS.md。
- `live_server.py` 在正式入口挂接执行器，检查人工限时许可、会话、Origin、Cookie、序号、唯一 ID 与请求时延。网页禁止 enable/reset。GET /api/state 建立会话，后续状态和两路帧携带 X-Panel-Session。POST /api/command 只接受 session、id、seq、action、step。忙时拒绝第二步。
- `live_backend.py` 验证唯一来源、递增源戳、DDS 接收与本机时钟，数值年龄上限 250 ms。额外记录前一帧以判静止。腕距表改用同摘要的长期文件 `../arm_client/wrist_distance_map.npz`，SHA-256 为 `98c516533ccb11d54036e9cc5f003f055c4ed76f8e95950bcff6d1d641824f36`。数学源固定到本机 openpi-drawer 的 6fc9a614 对应副本，加载前验摘要。
- `live_station.py` 负责实际 ROS MotionControl 消息、准入、单步、撤销和停稳确认。复用 `live_step.Planner`。之前的直接臂伺服适配没有接入网页。只允许固定的 /motion/status、/motion/cartesian_goal、/motion/operation 和 /control/manager。审核状态包括交接阶段、owner、generation、held、readiness、左手回零、故障、急停和在线限位。现场 ROS 服务应答需要满足单次 120 ms、整次准入 220 ms，历史慢链路可能无法通过。反馈和服务均须满足，单靠摄像头不能放行。
- `checks/wiring_backend_test.py` 通过正式入口、替身终端、临时回环 HTTP、合成反馈、实际数学运算与内存 ROS 消息验证，禁止真实 ROS、外部子进程及非回环连接。

| 组别 | 已实现 | 仍需现场证据 |
|---|---|---|
| 左臂 | /motion/left/arm/pose_state 为 left_base_link 下原始工具点，显示相对首个与关节相差 ≤30 ms 的有效样本，mm 和 Rz Ry Rx 分解角度。/control/left/arm/joint_states 依次为 arm_left_link1_joint 到 arm_left_link7_joint。面板做 FK、IK 预检、余量与腕距检查。按左臂基座 frame=base_link 发送 left 的米制坐标与 xyzw 四元数。Motion 以实测关节独立求解，max_joint_change_rad=0.5，负责整段规划与自碰检查。若实际关节偏离预检范围，立即按本代号停止。单点请求 0.8 s，只有 reached 加实测到位才算完成。 | 工具点一致、当前 Motion 自碰与速度保护、客户端突然断开时的独立制动。普通单点轨迹可能在断网后继续，未证明控制端能在 500 ms 内停住前禁止准入。 |
| 左手 | /control/left/hand/joint_states 四槽为 left_g3_l41j、left_g3_l32j、left_g3_l31j、left_g3_l11j，对应拇指、食指末端、食指根部、中指。在线 grip_hand 的四槽索引重排为 0、3、2、1，须与本站实测相符。单步复用 hand_tune_ui.SideHand 的按侧 /control/left/hand/joint_command，hold 插值、24 ms 提前、500 ms 命令超时，单步 ≤0.1 rad。 | 需各槽实测开闭端点、回零、速度及保持保护、命令时钟与停止验收。未标定时仅显示 hand_rad。motion_client/README.md 记录按侧版本 hand_jog 可能报完成但手没动，因此必须核对实际接纳和位移。 |
| 腰膝 | /torso/joint_states 的 leg_link_joint、waist_link_joint 按腰、膝顺序显示绝对角度。gen:0、静止和单步中漂移保护参与互斥。 | 现有 torso.py 明确没有自碰检查，现场 CLOCK_V1 依靠 Cora 管理器与电机双反馈，抽屉版本只有配对预置轨迹。未把该预置范围用于单轴运动。 |
| 停止 | 参考现场副本 cli-port/control.py。只对当前操作、owner 和正整数 generation 一致者调用 stop(代号)，从不使用全局 motion/stop。确认 braking/adopted、释放且 held、操作终态和两次间隔至少 40 ms 的静止反馈。 | 实际接纳、抢占、独立看门狗和制动时延均未测试。Control 和 Motion 之间的站点排他须由现场保障，本机查询无法替代硬件互锁。 |

## 本机标定记录

在只读预览中展开「现场验收」，按[分组核验说明](FIELD.md)在笔记本上采集和审查证据。只能由工位验收人员核实后登记同目录的 `station-calibration.json`，必须为本机用户私有普通文件。网页没有写入或切换参数的接口。

- 公共字段为 control 版本 0.5.20、frame 为 left_base_link、arm_names 和 hand_names 与上表逐项一致、review 指向工位验收记录。每组独立清单已核对 interlock.json，无需重复填写 interlock_review。
- arm 可选，包含 disconnect_stop_ms 实测独立制动时间和 motion_review 规划及保护验收记录。hand 可选，包含 open_rad、closed_rad 四槽实测值和 hold_review 保持及制动记录。未提供某组则该组禁用。正式入口会重新核对独立记录、摘要和分组实测，不能用历史默认值代替工位测量。
- 本次未创建正式记录。只在临时隔离目录验证读取、权限与超时拒绝。双画面与时钟、真实 Wi-Fi 路径、现场版本、接管与停稳均未验证。现场不能据此开始点动。

- 每组还须在该组字段中登记 review_sha256，绑定 evidence/arm 或 evidence/hand 的 review.json 原始摘要。公共字段 station、motion_instance、contract、collision_model、pose_source 要与原件一致。资料不全或篡改时启动拒绝准入，不得使用模拟记录。实际工位、硬件身份和当前执行版本须由现场人员独立核验，Motion 实例号与合同摘要均不能证明资产身份。
- 左臂使用 posture.json 受审膝腰姿态范围。旧方向映射 left_base_q_panel_xyzw 会被拒绝。G3 准入要求在线手型与四槽限位匹配审核记录。缺少 G3 在线限位时仍会拒绝手部点动。更新记录后须重新审核并重启，不热切换。

## 页面布局与实时曲线

实机页面采用头部与左腕双大画面并排、下方横向紧凑末端位姿条和实时曲线面板的布局；不再显示“反馈基准”卡片。画面左上角保留“头部相机 / 左腕相机”标注，放大按钮继续隐藏，避免遮挡主要画面。姿态、腰膝、手指反馈仍保留在状态条和操作区，点击非主画面可交换主次画面。


实时曲线只读接口为 `GET /api/curves`，无参数返回可用 topic 与字段目录，带 `series=...&window=5|10|20` 返回最近时间窗采样（最多 8 条曲线，后端按 50 Hz 抽稀并保留最近 20 秒）。曲线不参与准入、单步、停止确认或任何控制写入。当前数据源：

- `/control/left/arm/joint_states`：J1–J7 位置、速度与 effort（`N·m`）；其中 **J6/J7 腕部力矩** 是观察腕部电机负载变化的主要曲线。
- `/control/left/hand/joint_states`：四槽位置（拇指 l41j、食指末端 l32j、食指根部 l31j、中指 l11j，`rad`）。
- `/arm/left/tactile/finger0`、`finger1`、`finger2`：左手指尖触觉点云（拇指、食指、中指），解析唯一 UINT16 `pressure` 字段并输出每指最大压力、平均压力与接触点数。抓握保持/打滑排查优先看这组触觉曲线与手指位置，再结合 J6/J7 腕力矩。
- `/imu/left_wrist`：左腕 IMU 三轴角速度（`rad/s`）与加速度（`m/s²`）。

当前 DDS 上 `/control/left/hand/joint_states` 的 `effort` 为空，未发现独立的 G3 手指电机电流/力矩 topic；因此“续抓”观察以触觉压力、手指角度和腕部 J6/J7 力矩为主。页面默认添加左腕 J6+J7 力矩，可切换预设三指最大触觉压力或按 topic 分组添加/移除曲线，混合单位共用纵轴时看数值范围取舍。

## 离线验证

    /usr/bin/python3 -IBS checks/wiring_backend_test.py
    /usr/bin/python3 -IBS checks/live_backend_test.py
    /usr/bin/python3 -IBS checks/backend_test.py

测试覆盖正式入口只读、终端授权、左臂和拇指单步、按组准入、无标定、交接变化、失联、忙碌、限位、超时、腰膝占用、急停和制动失败。临时监听随测试结束关闭。
