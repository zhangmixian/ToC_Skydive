---
name: staged-pick
description: >-
  仿照 RUA 分步技能的 XW5800 真机左臂抓取状态机：HOVER -> GRASP -> RAISE -> PLACE。
  一次只做一个阶段，按固定顺序推进，失败即停止并记录；支持离线 dry-run
  和只通过本机面板 HTTP 的 panel 驱动。用于“分步确认抓取阶段/先定目标再悬停夹取/演示
  HOVER-GRASP-RAISE-PLACE 状态机”等场景。
---

# staged-pick

## 阶段

```text
HOVER -> GRASP -> RAISE -> PLACE
```

`STAGES = PICK_STEPS = ("HOVER", "GRASP", "RAISE", "PLACE")`。观察与规划不再是独立阶段，
首次执行 `HOVER` 时内部自动用 `observe-target-depth` 定位目标并做 IK/腕距预检：

- `HOVER`：内部自动完成目标观察/规划，张手并移动到目标上方（默认顶面 + 95 mm）；
- `GRASP`：下降到抓取点并闭合手部，必须看到手部实际变化；
- `RAISE`：提起（默认 +80 mm）；
- `PLACE`：移动到放置点、张手释放、上撤。

每个阶段只能执行当前 `next_stage`，不能跳步、不能重复；任何阶段失败会把会话标成 `failed`，后续阶段拒绝执行。

## 安全规则

- **默认 `--driver dry-run` 是离线和纯几何模拟，不连接机械臂、手、腰膝，也不发任何真实运动命令。**
- 真实运动必须显式 `--driver panel --panel-url http://127.0.0.1:8766`，并且只允许本机回环面板；由现有面板继续执行关节限位、腕距、反馈新鲜度、停止回执和独占检查。本 skill 不直接访问 Gateway 或 DDS 控制接口。
- panel 驱动在 HOVER 时先闭环旋转到垂直向下抓取姿态，再按夹取点做位置伺服；规划会自动选择可行的抓取偏航角。
- 任何 `ok=false` 都必须停止，不得继续下一阶段；普通单步错误也会直接令本会话失败（分步技能不做自动重试或跳步）。
- `--coach steps` 会拒绝 `auto`；即使用默认模式，也建议像 RUA 一样一条一条执行阶段并检查画面/手部反馈。
- 真实抓取成功/打滑不能用面板有限反馈完全证明；RAISE/PLACE 后仍要人工或视觉复核物体是否随手抬起/释放。

## 使用

首次运行（默认 dry-run，安全离线）：

```bash
# 在 ToC_Skydive 仓库根目录；hover 会自动完成内部观察与规划
python3 skills/staged-pick/scripts/pick_staged.py hover \
  --state /tmp/pick-demo.json --driver dry-run
```

实机（**必须获得现场允许并确认现场安全**）：

```bash
# 第一步：从头部画面选目标像素，按 7/执行 hover；内部自动观察、规划并悬停
python3 skills/staged-pick/scripts/pick_staged.py hover \
  --state /tmp/pick-real.json --driver panel --panel-url http://127.0.0.1:8766 \
  --u 640 --v 512 --radius 12 --coach steps

# 后续每次只发一个阶段，阶段间检查画面、手部和现场
python3 skills/staged-pick/scripts/pick_staged.py grasp --state /tmp/pick-real.json --coach steps
python3 skills/staged-pick/scripts/pick_staged.py raise --state /tmp/pick-real.json --coach steps
python3 skills/staged-pick/scripts/pick_staged.py place --state /tmp/pick-real.json --coach steps
```

查看状态 / 中止：

```bash
python3 skills/staged-pick/scripts/pick_staged.py status --state /tmp/pick-real.json
python3 skills/staged-pick/scripts/pick_staged.py abort --state /tmp/pick-real.json
```

离线自测：

```bash
python3 skills/staged-pick/scripts/pick_staged.py self-test
```

常用参数：

- `--hover-height`（默认 0.095 m）、`--grasp-z-offset`（默认 0）、`--lift-height`（默认 0.08 m）
- `--place-x/--place-y`（默认等于目标 XY）、`--place-clearance`（默认 0.095 m）、`--retreat-height`（默认 0.06 m）
- `--position-tolerance`（默认 0.004 m）、`--orientation-tolerance-deg`（默认 2°）
- `--grip-min-change`（默认 0.02 rad）、`--panel-timeout`（默认 30 s）

## 与 RUA 的对应

RUA 用 `STAGES`/`PICK_STEPS` + `Workbench.stage(op)` 强制分步；本 skill 用持久化 JSON 状态文件 + `next_stage` 校验实现同样约束，只保留 `HOVER -> GRASP -> RAISE -> PLACE` 四个强制动作阶段；目标观察/IK 规划在首次 HOVER 内部自动完成。

输出为 JSON，包含 `ok`、`status`、`stage`、`history`、`state_file`；失败返回非零退出码并标出 `failed_stage`。
