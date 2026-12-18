# 8766 分组验收

先让实机负责人核对机器人铭牌资产号、实机隔离、当前持有方已经停稳交还、与抽屉策略和其他程序的排他联锁。若 Motion 报 failed/control_released，先由实机维护方复核原操作。页面、相机或 SSH 在线都无法替代这些证据。

## 现场可直接做的只读采集

保持 8766 正式模式运行，切到笔记本面板目录。现场验收读取只使用只读反馈，不需要点击网页控制按钮；如页面已占用当前控制权，可先停用本页。

    cd xw5800_panel
    python3 -IBS checks/field_review.py
    python3 -IBS checks/field_review.py --capture arm

采集命令检查 12 个连续观测点的稳定性、两路相机是否更新和反馈时效，保存膝腰、左臂和四槽手指等数据到 evidence。预览的 torso 为腰、膝角度，正式记录的 torso_knee_waist_rad 为膝、腰弧度。现场另有独立的手部验收设备完成开闭确认后，按已确认的位置使用 --capture hand-open 或 --capture hand-closed 采集对照。标签只由操作者选择，不能自动证明当前位置为端点。

若报「时钟异常」且接收减源戳为负值，当前消息源时间领先于笔记本接收时刻。请实机维护方先核查时钟同步与时间戳来源。不能通过取绝对值、把负值置零或改用网页接收时间来证明反馈有效。

## 首先确认独立保护

请现场验收负责人确认同一 Motion 版本在 /motion/cartesian_goal 接纳单点、目标时长 0.8 秒时是否具备独立的断链制动。Motion 接口文档中无面向客户端的租约，Control 的输入看门狗可能仍然收到 Motion 产生的帧。控制端主动停止 12 ms、网页上的停止按钮或正常到达终点都无法证明这一项。没有现场认可的独立保护和验收流程时，到此保持锁定，不要在运动中拔线或结束进程做试验。

各组共用的依据由现场已认可的独立验收设备或维护程序导出，由负责人核对实机、现场限位、速度保护、碰撞规划、交还和急停保障，留存原始记录。笔记本断链后无法通过本机的网页轮询证明设备已停。独立记录必须能观察断链时点及断链之后的保持与静止反馈。若实机未配备该能力，须由实机维护方补足，不能从旧日志猜测。只接受实际使用的机器人、硬件代次、控制版本和相同路径。可单独审核左臂或三指手。

## 导入独立记录并做一致性核对

在笔记本上保留现场原件。以下为本工具的输入约定，须由独立记录对照导出，禁止按预期结论填数。没有找到可直接调用的站点标准导出器。每组用一个独立目录，保留适配前的原始记录、时间基准、资产核验和审核签字。

    python3 -IBS checks/field_review.py --review arm "$ARM_RECORDS"
    python3 -IBS checks/field_review.py --review hand "$HAND_RECORDS"

- review.json 记录 station（唯一资产号）、group（arm 或 hand）、control（0.5.20）、source（independent）、witness（现场见证人）、arm_names 与 hand_names（完整槽序）和 sha256（以下每个文件的去后缀文件名映射到原始字节 SHA-256）。
- 每份 review.json 还记录签核时的 motion_instance（Motion instance_id）、contract（Control 限位合同）、collision_model（整机自碰撞模型摘要）、pose_source（实际末端坐标系）。手部另含 hand_model。资产号由现场人员对照铭牌与证据独立核准，实例号和合同只能复核运行环境。Motion 重启导致实例变化后，必须重新核验。
- 其余 JSON 文件各自带 station、group 和 path。左臂为 /motion/cartesian_goal，左手为 /control/left/hand/joint_command。interlock.json 的 exclusive 必须为 true，competing_request 必须为 rejected，现场需独立核查原始排他测试记录。
- stop.json 与 disconnect.json 分别来自同一路径的按代号主动停止和独立断链制动，须用不同操作标识和控制代号。clock 为 observer_monotonic_ns，rows 为独立观测端同一单调时钟的原始序列。臂保留 points 和 target_time_ns，手保留 interpolation、delay_ms、timeout_ms。各项须与面板路径一致。
- rows 每行带 station、path、operation_id、clock_id、interlocked、takeover、t_ns、arm_rad（七轴）、hand_rad（四槽）、generation、owner、event。普通帧为 sample。运动中唯一事件行对应 stop 或 disconnect，带原持有者和代号。臂的 owner 格式为 motion: 加操作标识，手为 hand_tune: 加操作标识。事件前须有连续运动证据。释放后带 stop_state、last_release_generation 及 cause。独立监测端应能证明释放原因 scoped_stop 或 independent_brake。交还后要求无持有者、代号为 0、held 且原代号相符。各行间隔不超过 150 ms，交还后连续复核至少 40 ms，臂及手各自偏移不得超过 0.001 和 0.002 rad。本工具按事件至连续停稳确认计入 500 ms，包含采样与确认等待。
- 左臂提供 posture.json，frame 为 left_base_link，torso_knee_waist_rad 和 torso_tolerance_rad 分别为受审膝腰姿态与实测允许偏差，按膝、腰顺序，单位为弧度。左臂直接沿自身基座轴点动，无需测量前、左、上方向。
- 三指手另提供 open.json、closed.json 和 limits.json。每份带 names（G3 槽序），开闭记录各自有 hand_rad 二维数组，至少两次独立稳定测量，每次四个值。实测限位记录须包含 min_rad、max_rad 四槽数组。此前取得的在线关节限位只有双臂，未取得现场四槽限位前不得按手册默认值替代。

工具只核对记录间的一致性，无法认证设备真实身份、签字真伪、独立性和缺失的数据。它不会生成 station-calibration.json 或发送动作。合格后仍须由现场人员依照 LIVE.md 和原始验收证据登记对应组并完成在线复核。不得将实机实例名、模拟数据、配置中的行程或脚本输出直接当成合格证明。

## 现场复核与登记

独立验收通过并经现场人员确认后，在面板的 evidence/arm 或 evidence/hand 保留该组的 review.json 和原件。禁止符号链接。按 LIVE.md 要求核准后登记该组 review_sha256，取自现场审核过的 review.json 原始字节，不能用相同目录下的未签核文件替代。独立断链至连续停稳的实测毫秒数、手指实测中位数要与各自记录一致。正式启动和每次单步执行前都会再次完整核对已登记组。标定和原件在运行期间须保持不变，撤销批准时由现场操作者先停用面板。

与实测相比，膝腰姿态超范围、碰撞模型变化、缺少腰膝碰撞信息会锁定左臂，G3 手型或四槽限位不符会锁定手部。无当前在线四槽限位时，独立测量仍不能替代在线保护。姿态与限位还会在对应动作发送前和执行反馈期间核对。设备实例或 Control 合同改变会阻止两组准入。
