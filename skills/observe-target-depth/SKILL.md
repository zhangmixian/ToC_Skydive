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
- `/workflow/state_text`：确认 workflow 为 `idle`；同时通过 Gateway 只读查询 Control owner 为 `none`。

**不再依赖 `/inference/stereo/points`**：脚本用恢复出的头部相机内参与外参，把深度图反投影到 `base_link`（当前工位姿态下；不动腰/膝）。标定来源与参数会写入输出的 `source.calibration`。

## 硬安全 Rules

- **只读**：不要调用任何臂、手、腰、膝的发布器/服务/动作；本 skill 脚本也不会创建任何写接口。
- 默认要求实机空闲（workflow=`idle` 且 Control owner=`none`）；不空闲时脚本返回 `robot_busy`，不得继续移动。
- 任何 `ok=false`（深度缺失、过期、有效点不足、离散过大、连续帧不稳定、低置信度）都**拒绝移动**，不要猜测高度。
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

本 skill 只订阅实机 tinyarm2 已经发布的 `/inference/stereo/depth`（不运行模型，也不订阅点云），然后用头部相机标定做反投影：

- 内参 `fx≈fy≈537.024`、`cx=640`、`cy=512`（1280×1024，校正图）；
- 头部相机到 `base_link` 的旋转和平移来自之前保存的同一机器人对齐 depth+points 样本反推，并在当前实时深度上复核（工作桌面主平面约 `z≈0.717 m`，与先前 `0.712 m` 读数一致）；重建误差中位数约 3 mm；
- 这组外参对应标定时的腰/膝/头部姿态；`staged-pick` 全程不动腰膝。如果以后头部或腰膝姿态改变，需要重新获取/校准。

若推理服务没运行、depth topic 没有数据，脚本会返回 `depth_unavailable` 并拒绝移动。

## 下一步

拿到 `target.position_m` / `top_z_m` / `surface_normal` 后再进入抓取规划 skill；`plan_grasp` 未实现前不要自动执行动作。
