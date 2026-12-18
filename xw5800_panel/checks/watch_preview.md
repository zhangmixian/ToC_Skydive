# 8766 只读跟踪

在面板根目录执行以下命令仅管理独立的监测进程，不会启停网页或控制器。

```bash
systemctl --user status xw5800-panel-watch --no-pager
tail -n 5 evidence/preview-watch.jsonl
systemctl --user stop xw5800-panel-watch
```

如需在恢复只读预览后重新启动监测，执行

```bash
systemd-run --user --collect --unit=xw5800-panel-watch --property=UMask=0077 --property=NoNewPrivileges=yes --property=LimitCORE=0 --property=Nice=15 --working-directory="$PWD" /usr/bin/python3 -IBS "$PWD/checks/watch_preview.py"
```

监测仅访问本机 8766 的只读状态，每 5 秒采样一次，不发送已有会话标识，不保留相机画面。发现非预览模式、使能或在途操作时立即退出，面板连续离线 5 分钟也退出。临时服务不会开机自启。

按变化及约每分钟输出摘要，最多保留三个 2 MB 的日志。时间采用本机带时区的系统时间和单调时钟。每条 summary 的计数覆盖自上次摘要以来的样本，change 是同一区间内的累计快照，不能重复相加。四路反馈分别为末端、七轴、三指手和腰膝。时钟异常和源戳重复或倒退单独计数。帧计数只表示预览接口的序号。5 秒间隔可能漏掉短时故障，接口不提供每条 ROS 消息的原始源戳。

日志记录面板根目录站点标定文件和 evidence 内各组验收文件的新增、移除及修改时间。存在文件不等于确认证据合格。监测不执行控制、验收或签署，不能证明断链停稳。现场要求见 [FIELD.md](../FIELD.md)。

四路姿态反馈全部失效时，只读接口仍保留两路相机的帧计数和帧龄。旧接口若仅报告相机可用却缺失这些数据，监控按未知记录，`head_unknown` 或 `wrist_unknown` 递增。明确不可用、过期或连续采样帧号不增长时才计入对应的 `_missing`。这些统计不改变控制条件。

只读接口的 `stamp_diagnostics` 按 pose（末端）、arm（七轴）、hand（手）、torso（腰膝）记录回调中的拒收次数。每条消息只计第一个未通过的检查。clock 表示源戳无效、超龄或超出接收时序，delta_ns 为接收减源戳，负值表示源戳领先。duplicate 和 rollback 分别表示同戳和倒退，delta_ns 为当前源戳减上次通过检查的源戳。各项的 at_ns 为最近一次拒收的笔记本系统时间，source_age_ns 为该时间减源戳。它们不能单独证明哪台设备时钟有误。

首次读取建立 stamp_baseline，已有计数只作基线。stamp_restart 表示采集实例已更换，stamp_reset 表示同一实例的计数下降。摘要中的 stamp_rejects 按差值统计拒收消息，重启时从新实例的零起算，复位时只重算下降项。只汇总 summary，不能再加 change 快照或 counts 里的轮询样本数。旧接口缺字段时 no_stamp_counters 标记缺失，恢复时沿用最后一次有效基线。未取得的旧实例末尾数据无法补回。
