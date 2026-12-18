---
name: observe-target-depth
description: >-
  在 XW5800 上只读使用头部双目深度定位目标，输出 base_link 下的目标 3D 点、顶面高度、
  表面法向、桌面平面和置信度。适合“腕部相机看不到物体/需要抓取前先定目标高度”时使用；
  不控制臂、手、腰、膝。用户提到头部双目、深度图、目标位姿、抓取前定位、高度不确定时使用。
---

# observe-target-depth

## 用途

抓取前先用头部双目深度把目标在 `base_link` 下的位置定出来，再交给后续抓取规划。腕部相机**不作为必需条件**。

深度来自实机 tinyarm2 头部双目推理链路，只读订阅：

- `/inference/stereo/depth`：`16UC1` 毫米深度图，`camera/head/left/optical_frame`；
- `/inference/stereo/points`：按图像排列的 XYZRGB 点云，`base_link`，单位米，与深度图同一时间戳；
- `/workflow/state_text`：确认 workflow 为 `idle`；同时通过 Gateway 只读查询 Control owner 为 `none`。

## 硬安全 Rules

- **只读**：不要调用任何臂、手、腰、膝的发布器/服务/动作；本 skill 脚本也不会创建任何写接口。
- 默认要求实机空闲（workflow=`idle` 且 Control owner=`none`）；不空闲时脚本返回 `robot_busy`，不得继续移动。
- 任何 `ok=false`（深度缺失、过期、点云不足、离散过大、连续帧不稳定、低置信度）都**拒绝移动**，不要猜测高度。
- 目标像素/ROI 要从头部相机画面里确认；`--auto` 只给候选簇，必须人工/上游检测确认后才能用。
- 不要用腕部相机缺失作为失败理由；本 skill 不依赖腕部画面。

## 用法

```bash
python3 skills/observe-target-depth/scripts/observe_target_depth.py \
  --u 640 --v 512 --radius 12
```

或给定头部画面像素框（左图坐标，包含边界）：

```bash
python3 skills/observe-target-depth/scripts/observe_target_depth.py --roi 560 400 720 600
```

没有目标像素时可先看桌面目标簇（几何启发式，必须视觉复核）：

```bash
python3 skills/observe-target-depth/scripts/observe_target_depth.py --auto
```

若运行环境未设置路径或 panel 不在仓库旁，先设置：

```bash
export XW5800_PANEL_DIR=/path/to/ToC_Skydive/xw5800_panel
export XW5800_PANEL_RUNTIME=/path/to/runtime
```

离线几何回归：

```bash
python3 skills/observe-target-depth/scripts/observe_target_depth.py --self-test
```

## 输出

成功时输出 JSON：

- `ok: true`、`read_only: true`
- `target.position_m`：目标/表面点的 `base_link` 坐标 `[x, y, z]`
- `target.top_z_m`、`target.surface_normal`、`target.valid_points`、`target.spread_rms_m`
- `table.z_m` / `table.normal`：检测到的桌面平面；无法检测时给 warning
- `capture.stamp_ns`、`capture.age_at_processing_ms`、`capture.temporal_shift_m`
- `confidence`：0–1，综合有效点、内点比例、离散度和连续帧稳定性
- `robot_state`：workflow 状态、Gateway owner 检查结果

失败时输出 JSON：

```json
{"ok": false, "error": "depth_unavailable", "message": "...", "read_only": true}
```

常见错误码：`depth_unavailable`、`stale_frame`、`target_not_visible`、`target_depth_spread`、`target_unstable`、`low_confidence`、`robot_busy`、`robot_status_unavailable`、`invalid_arguments`。

## 算法来源与说明

tinyarm2 头部双目深度算法位于：

- `src/tinyarm2/src/inference/depth/stereo_engine.py`：`TensorRTStereo`（LiteAnyStereo TensorRT 引擎，输入左右校正图，输出毫米深度）
- `src/tinyarm2/src/inference/depth/scene.py`：`SceneDepth`（机器人/工作区几何处理）
- `src/tinyarm2/src/ros2/msg/stereo_message.py`：`16UC1` 深度图和 `base_link` 有序点云的发布格式

本 skill 直接复用实机 tinyarm2 已发布的头部深度/点云（`/inference/stereo/depth`、`/inference/stereo/points`），不在控制电脑上重复加载 TensorRT 模型。若推理服务没运行、两个 topic 没有数据，脚本会返回 `depth_unavailable` 并拒绝移动。

## 下一步

拿到 `target.position_m` / `top_z_m` / `surface_normal` 后再进入抓取规划 skill；`plan_grasp` 未实现前不要自动执行动作。
