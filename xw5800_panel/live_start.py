"""Route and local dependency checks; no network probe or alternate route."""

import ipaddress
import os
from pathlib import Path
import subprocess
import sys

from live_backend import verify_math

ROOT = Path(__file__).resolve().parent
ROS = Path("/opt/ros/jazzy")
WS = Path(os.environ.get("XW5800_PANEL_MOTION_WS") or ROOT / "vendor/motion_client/ws/install").expanduser()
RUNTIME = Path(os.environ.get("XW5800_PANEL_RUNTIME") or ROOT / "vendor/runtime").expanduser()
TORSO = Path(os.environ.get("XW5800_PANEL_TORSO_CLOCK_ROOT") or ROOT / "vendor/openpi-drawer").expanduser()
SITE = "lib/python3.12/site-packages"


def route() -> tuple[str, str]:
    from live_transport import station_link

    interface, source = station_link()
    address = ipaddress.IPv4Address(source)
    if address not in ipaddress.IPv4Network("192.168.25.0/24") or int(address) % 256 in (0, 10, 255):
        raise RuntimeError("拒绝非专网直达地址")
    return interface, str(address)


def dependencies():
    if sys.version_info[:2] != (3, 12):
        raise RuntimeError("需要系统 Python 3.12")
    for path in (
        ROS / SITE / "rclpy/__init__.py",
        ROS / SITE / "geometry_msgs/msg/_pose_stamped.py",
        ROS / SITE / "sensor_msgs/msg/_joint_state.py",
        ROS / SITE / "foxglove_msgs/msg/_compressed_video.py",
        ROS / "lib/librmw_fastrtps_cpp.so",
    ):
        if not path.is_file():
            raise FileNotFoundError(path)
    paths = [str(WS / SITE), str(ROS / SITE), "/usr/lib/python3/dist-packages"]
    if RUNTIME.is_dir():
        paths.insert(1, str(RUNTIME))
    sys.path.extend(paths)


def selfcheck():
    dependencies()
    if Path(__file__).with_name("station-calibration.json").exists():
        for relative in ("cli-port/torso_clock.py", "root/examples/xw5800_bridge/torso.py", "python/cora"):
            if not (TORSO / relative).exists():
                raise FileNotFoundError(TORSO / relative)
    verify_math()
    definition = WS / SITE / "discover/srv/_motion_control.py"
    if not definition.is_file():
        raise FileNotFoundError(definition)
    from live_station import calibration
    from live_transport import station_link

    if not callable(station_link):
        raise RuntimeError("缺少专网校验")
    _, _, blocked, _, _ = calibration()
    print(
        "本机静态检查通过，已核对 ROS 2 Jazzy、MotionControl 定义、相机消息类型、IK 源码、腕距图及网络模块。未初始化 ROS。"
    )
    print("离线检查不代表设备已就绪。在线还须核对反馈、双画面、时钟、独占与停稳。")
    for group in ("arm", "hand"):
        print(group, blocked.get(group, "已读取本机标定，待在线复核"))


def clean_environment():
    # Set the dynamic loader paths before binding HTTP or starting any threads.
    parts = [f"{WS}/lib", f"{ROS}/lib", f"{ROS}/lib/x86_64-linux-gnu"]
    for name in ("av.libs", "pillow.libs", "numpy.libs"):
        path = RUNTIME / name
        if path.is_dir():
            parts.append(str(path))
    libs = ":".join(parts)
    if os.environ.get("LD_LIBRARY_PATH") != libs or os.environ.get("XW_PANEL_CLEAN") != "1":
        preserved = {k: v for k, v in os.environ.items() if k.startswith("XW5800_")}
        env = {
            "XW_PANEL_CLEAN": "1",
            "LD_LIBRARY_PATH": libs,
            "PATH": "/usr/bin:/bin",
            "LANG": "C.UTF-8",
            "HOME": str(Path.home()),
            "AMENT_PREFIX_PATH": str(WS) + ":" + str(ROS),
            "ROS_DOMAIN_ID": "0",
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
            "ROS_DISTRO": "jazzy",
            "ROS_VERSION": "2",
            "OPENBLAS_NUM_THREADS": "1",
            **preserved,
        }
        os.execve("/usr/bin/python3", ["/usr/bin/python3", "-IBS", *sys.argv], env)


def connect(provider):
    from live_transport import dds_profile

    try:
        link = route()
        _, addr = link
        dependencies()
    except (ValueError, KeyError, OSError, RuntimeError, ImportError, subprocess.SubprocessError) as e:
        provider.reason = "锁定 · 专网直达检查未通过 · " + str(e)
        print(provider.reason, flush=True)
        return
    try:
        if route() != link:
            provider.reason = "锁定 · 初始化前直连网卡或地址变化"
            return
        provider.profiles.enter_context(dds_profile(addr))
        provider.start()
        if route() != link:
            provider.close()
            provider.reason = "锁定 · 初始化期间直连网卡或地址变化"
            return
        provider.link = link
        if not provider.relaxed:
            provider.start_pair_clock()
    except Exception as e:
        provider.close()
        provider.reason = f"只读初始化失败 {type(e).__name__}，未连接"
