#!/usr/bin/env python3
"""首次运行前检查实机面板依赖；缺什么就报什么并给出处理提示。"""

from __future__ import annotations

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import probe_env  # noqa: E402

WRIST_SHA256 = "98c516533ccb11d54036e9cc5f003f055c4ed76f8e95950bcff6d1d641824f36"
ROS_REQUIRED = {
    "rclpy": "/opt/ros/jazzy/lib/python3.12/site-packages/rclpy/__init__.py",
    "geometry_msgs": "/opt/ros/jazzy/lib/python3.12/site-packages/geometry_msgs/msg/_pose_stamped.py",
    "sensor_msgs": "/opt/ros/jazzy/lib/python3.12/site-packages/sensor_msgs/msg/_joint_state.py",
    "std_msgs": "/opt/ros/jazzy/lib/python3.12/site-packages/std_msgs/msg/__init__.py",
    "foxglove_msgs": "/opt/ros/jazzy/lib/python3.12/site-packages/foxglove_msgs/msg/_compressed_video.py",
    "rmw_fastrtps_cpp": "/opt/ros/jazzy/lib/librmw_fastrtps_cpp.so",
}


def main() -> int:
    info = probe_env.collect()
    failures = []

    def ok(name: str, detail: str) -> None:
        print(f"[OK]   {name}: {detail}")

    def fail(name: str, detail: str, hint: str) -> None:
        failures.append(name)
        print(f"[FAIL] {name}: {detail}")
        print(f"       处理: {hint}")

    def note(name: str, detail: str) -> None:
        print(f"[INFO] {name}: {detail}")

    os_info = info.get("os", {})
    os_id = os_info.get("ID", "")
    os_version = os_info.get("VERSION_ID", "")
    os_name = os_info.get("PRETTY_NAME", "未知系统")
    if os_id == "ubuntu" and os_version == "24.04":
        ok("系统", f"{os_name} ({info.get('architecture', '?')})")
    else:
        fail(
            "系统",
            f"{os_name}，已验证的是 Ubuntu 24.04",
            "使用 Ubuntu 24.04 x86_64 控制电脑；其他系统未验证",
        )

    py = probe_env.run(["/usr/bin/python3", "--version"])
    if py.get("ok") and "Python 3.12." in py.get("stdout", ""):
        ok("Python", f"{py['stdout']} (/usr/bin/python3)")
    else:
        detail = py.get("stdout") or py.get("stderr") or py.get("error") or "未找到 /usr/bin/python3"
        fail("Python", detail, "安装 Ubuntu 24.04 自带的 /usr/bin/python3 3.12")

    ros_present = Path("/opt/ros/jazzy").is_dir()
    missing_ros = [name for name, path in ROS_REQUIRED.items() if not Path(path).exists()]
    if not ros_present:
        fail("ROS 2 Jazzy", "未找到 /opt/ros/jazzy", "安装 ROS 2 Jazzy 及 foxglove_msgs 等依赖")
    elif missing_ros:
        fail(
            "ROS 2 Jazzy",
            "缺少 " + ", ".join(missing_ros),
            "安装 ROS 2 Jazzy 对应包（含 foxglove_msgs；rmw_fastrtps_cpp 随 Jazzy 安装）",
        )
    else:
        ok("ROS 2 Jazzy", "rclpy / geometry_msgs / sensor_msgs / std_msgs / foxglove_msgs / Fast DDS")

    assets = info.get("assets", {})
    wrist = assets.get("wrist_map", {})
    if not wrist.get("exists"):
        fail(
            "腕距表",
            f"找不到 {wrist.get('path', 'vendor/wrist_distance_map.npz')}",
            "恢复仓库自带的 vendor/wrist_distance_map.npz，或用 XW5800_PANEL_WRIST_MAP 指定路径",
        )
    elif wrist.get("sha256") and wrist["sha256"] != WRIST_SHA256:
        fail(
            "腕距表",
            f"SHA-256 不匹配: {wrist['sha256']}",
            "恢复仓库自带的 vendor/wrist_distance_map.npz，或提供摘要匹配的腕距表",
        )
    else:
        ok("腕距表", wrist.get("path", "vendor/wrist_distance_map.npz"))

    motion = assets.get("motion_ws", {})
    motion_missing = [key for key, present in motion.get("markers", {}).items() if not present]
    if not motion.get("exists"):
        fail(
            "MotionControl 接口",
            f"找不到 {motion.get('path', 'vendor/motion_client/ws/install')}",
            "恢复仓库自带的 vendor/motion_client/ws/install，或用 XW5800_PANEL_MOTION_WS 指定",
        )
    elif motion_missing:
        fail(
            "MotionControl 接口",
            "缺少 " + ", ".join(motion_missing),
            "恢复仓库自带的 vendor/motion_client/ws/install，或用 XW5800_PANEL_MOTION_WS 指向完整安装目录",
        )
    else:
        ok("MotionControl 接口", motion.get("path", "vendor/motion_client/ws/install"))

    runtime = assets.get("runtime", {})
    runtime_missing = [key for key, present in runtime.get("markers", {}).items() if not present]
    if not runtime.get("exists"):
        fail(
            "PyAV/Pillow/NumPy 运行时",
            f"找不到运行目录 {runtime.get('path', 'vendor/runtime')}",
            "设置 XW5800_PANEL_RUNTIME=/path/to/runtime（含 av、PIL、numpy 的 Python 3.12 目录）",
        )
    elif runtime_missing:
        fail(
            "PyAV/Pillow/NumPy 运行时",
            f"{runtime.get('path')} 缺少 " + ", ".join(runtime_missing),
            "设置 XW5800_PANEL_RUNTIME 指向包含 av、PIL、numpy 的完整 Python 3.12 运行目录",
        )
    else:
        ok("PyAV/Pillow/NumPy 运行时", runtime.get("path"))

    av = assets.get("av", {})
    if not av.get("exists"):
        fail(
            "PyAV",
            f"找不到 {av.get('path', '.../av/__init__.py')}",
            "设置 XW5800_PANEL_RUNTIME 指向含 av 的运行目录，或用 XW5800_PANEL_AV 指定 av/__init__.py",
        )
    else:
        ok("PyAV", av.get("path"))

    if "station_link" in info:
        link = info["station_link"]
        ok("直连网卡", f"{link['interface']} {link['address']} -> 192.168.25.10")
    else:
        reason = info.get("station_link_error", "未找到 192.168.25.0/24 的物理直连网卡")
        fail(
            "直连网卡",
            reason,
            "插好实机网线，给物理网卡配置 192.168.25.x/24，确保到 192.168.25.10 是直连路由（ip route get 192.168.25.10 无 via）；"
            "多张网卡时用 XW5800_PANEL_IFACES=网卡名 限定",
        )

    torso = assets.get("torso_clock", {})
    calibration = ROOT / "station-calibration.json"
    if not torso.get("exists") and calibration.exists():
        fail(
            "腰膝校时",
            "检测到 station-calibration.json（严格正式模式），但找不到 openpi-drawer",
            "设置 XW5800_PANEL_TORSO_CLOCK_ROOT，或移除标定/验收资料改走默认放宽模式",
        )
    elif not torso.get("exists"):
        note("腰膝校时", "未配置 openpi-drawer；当前无标定默认走放宽模式，不需要")
    else:
        ok("腰膝校时", torso.get("path"))

    if not calibration.exists():
        note("准入模式", "未发现 station-calibration.json / 验收记录，将使用默认放宽正式模式")
    else:
        note("准入模式", "发现 station-calibration.json，启动时会按严格正式模式核对验收记录")

    if failures:
        print(f"\n检查未通过：缺少或不符合 {len(failures)} 项：{', '.join(failures)}")
        print("请按上面提示处理后重新运行本脚本。")
        return 1
    print("\n检查全部通过，可以运行：./serve-live --allow-steps")
    print("启动后打开 http://127.0.0.1:8766/ ，页面会直接启用控制（仍需保持窗口在前台）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
