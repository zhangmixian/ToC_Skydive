"""Validate the local direct robot route. No probe packets, shell commands or network changes."""

from __future__ import annotations

from contextlib import contextmanager
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time

STATION = ipaddress.IPv4Network("192.168.25.0/24")
ORIN = "192.168.25.10"
WIFI = "wlp132s0f0"
CABLE = "enp131s0"
_IP = "/usr/bin/ip"


def allowed_interfaces() -> tuple[str, ...]:
    """Optional extra restriction; by default any single physical NIC with the direct route is accepted."""
    raw = os.environ.get("XW5800_PANEL_IFACES", "")
    names = tuple(item.strip() for item in raw.split(",") if item.strip())
    return names


def _physical_interface(dev) -> bool:
    if not isinstance(dev, str) or not dev or dev == "lo":
        return False
    path = Path("/sys/class/net") / dev
    return path.is_dir() and (path / "device").exists()


def _wireless_interface(dev) -> bool:
    path = Path("/sys/class/net") / dev
    return path.is_dir() and ((path / "wireless").exists() or (path / "phy80211").exists())


def _kernel(*args):
    result = subprocess.run(
        [_IP, "-j", "-4", *args],
        capture_output=True,
        text=True,
        timeout=0.5,
        check=True,
        env={"PATH": "/usr/bin:/bin", "LC_ALL": "C"},
    )
    rows = json.loads(result.stdout)
    if not isinstance(rows, list) or not all(isinstance(row, dict) for row in rows):
        raise RuntimeError("无法核对实机直达路由")
    return rows


def _check():
    # RTM_GETROUTE looks up the kernel's selected path, including policy routing.
    # No application socket is opened to the destination.
    routes = _kernel("route", "get", ORIN)
    if len(routes) != 1:
        raise RuntimeError("实机直达路由不唯一")
    route_info = routes[0]
    dev = route_info.get("dev")
    allowed = allowed_interfaces()
    if (
        (allowed and dev not in allowed)
        or not _physical_interface(dev)
        or route_info.get("dst") != ORIN
        or route_info.get("type", "unicast") != "unicast"
        or route_info.get("table", "main") not in ("main", 254)
        or route_info.get("flags")
        or any(k in route_info for k in ("gateway", "via", "nexthops", "encap"))
    ):
        raise RuntimeError("实机无专网直达路径，拒绝经网关、隧道或非物理网卡连接")
    src = ipaddress.IPv4Address(route_info["prefsrc"])
    if (
        src not in STATION
        or str(src) in (ORIN, "192.168.25.1", "192.168.25.201")
        or src in (STATION.network_address, STATION.broadcast_address)
    ):
        raise RuntimeError("本机缺少可用的实机直达地址")
    addresses = _kernel("address", "show")
    candidates = [
        (link, address)
        for link in addresses
        for address in link["addr_info"]
        if address.get("family") == "inet" and ipaddress.IPv4Address(address["local"]) in STATION
    ]
    if len(candidates) != 1:
        raise RuntimeError("实机直达地址缺失或多接口同网段，拒绝自动切换")
    link, address = candidates[0]
    if (
        link.get("ifname") != dev
        or link.get("operstate") != "UP"
        or not {"UP", "LOWER_UP", "MULTICAST", "BROADCAST"}.issubset(link["flags"])
        or address["local"] != str(src)
        or address["prefixlen"] != 24
        or address.get("scope") != "global"
        or address.get("preferred_life_time") == 0
        or any(address.get(k) for k in ("tentative", "dadfailed", "deprecated", "peer"))
    ):
        raise RuntimeError("实机直达接口、掩码或链路状态不符")
    paths = _kernel("route", "show", "table", "main")
    network = [r for r in paths if r.get("dst") == str(STATION)]
    if (
        len(network) != 1
        or any(
            network[0].get(k) != v
            for k, v in (("protocol", "kernel"), ("scope", "link"), ("dev", dev), ("prefsrc", str(src)))
        )
        or any(k in network[0] for k in ("gateway", "via", "nexthops", "encap"))
        or network[0].get("flags")
    ):
        raise RuntimeError("实机专网缺少唯一的内核直达路由")
    for entry in paths:
        dst = entry.get("dst")
        if dst and dst != "default" and dst != str(STATION) and ipaddress.IPv4Network(dst).subnet_of(STATION):
            raise RuntimeError("实机网段有更具体的覆盖路由，无法确认直达")
    return dev, str(src)


def station_link() -> tuple[str, str]:
    try:
        return _check()
    except (OSError, KeyError, AttributeError, TypeError, ValueError, subprocess.SubprocessError) as error:
        raise RuntimeError("本机实机直达路由读取失败，无法确认专网") from error


def route() -> str:
    """Return the single verified local IPv4 string for live_start's DDS whitelist."""
    return station_link()[1]


def wifi_address() -> str:
    dev, address = station_link()
    if not _wireless_interface(dev):
        raise RuntimeError("实机直达路径当前为有线，无已核实的 Wi-Fi DDS 专网")
    return address


@contextmanager
def dds_profile(address: str):
    if any(
        key in os.environ
        for key in (
            "ROS_DISCOVERY_SERVER",
            "ROS_STATIC_PEERS",
            "ROS_LOCALHOST_ONLY",
            "ROS_AUTOMATIC_DISCOVERY_RANGE",
            "FASTDDS_BUILTIN_TRANSPORTS",
            "FASTDDS_ENVIRONMENT_FILE",
            "SKIP_DEFAULT_XML",
            "SKIP_DEFAULT_XML_FILE",
            "RMW_FASTRTPS_USE_QOS_FROM_XML",
            "ROS_SECURITY_ENABLE",
            "ROS_SUPER_CLIENT",
        )
    ):
        raise RuntimeError("拒绝混用其他 ROS 发现或传输配置")
    xml = f"""<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <transport_descriptors><transport_descriptor><transport_id>panel_udp</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>{address}</address></interfaceWhiteList></transport_descriptor></transport_descriptors>
    <participant profile_name="panel" is_default_profile="true"><rtps>
    <userTransports><transport_id>panel_udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports>
    </rtps></participant></profiles>"""
    # Fast DDS calls realpath(3) before reading XML. A memfd has no resolvable filesystem name.
    with tempfile.NamedTemporaryFile(dir="/dev/shm", prefix="xw5800-panel-", suffix=".xml") as profile:
        profile.write(xml.encode())
        profile.flush()
        path = os.path.realpath(profile.name, strict=True)
        if not os.path.samefile(path, profile.fileno()):
            raise RuntimeError("专网 DDS 配置路径已变化")
        env = dict(
            FASTRTPS_DEFAULT_PROFILES_FILE=path,
            FASTDDS_DEFAULT_PROFILES_FILE=path,
            RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
            ROS_DOMAIN_ID="0",
        )
        old = {k: os.environ.get(k) for k in env}
        try:
            os.environ.update(env)
            yield
        finally:
            for key, value in old.items():
                if value is None:
                    os.environ.pop(key, None)
                else:
                    os.environ[key] = value


def wifi_readonly(feed_factory, duration: float = 15.0):
    """Camera-only acceptance in a fresh process. DDS discovery, no service clients or actuator imports."""
    if not 0 < duration <= 30:
        raise ValueError("只读验收超时时间必须在 0 到 30 秒内")
    address = wifi_address()
    with dds_profile(address):
        if wifi_address() != address:
            raise RuntimeError("初始化前实机无线链路变化")
        feed = feed_factory()
        try:
            feed.start()
            deadline = time.monotonic() + duration
            baseline = None
            while time.monotonic() < deadline:
                if wifi_address() != address:
                    raise RuntimeError("接收期间实机无线链路变化")
                status = feed.status()
                if all(status[v]["ready"] for v in ("head", "wrist")):
                    seq = tuple(status[v]["frames"] for v in ("head", "wrist"))
                    if baseline is None:
                        baseline = seq
                    elif all(s >= b + 3 for s, b in zip(seq, baseline, strict=True)):
                        return {v: status[v] for v in ("head", "wrist")}
                else:
                    baseline = None
                time.sleep(0.1)
            raise RuntimeError("无线只读验收超时，未确认两路持续更新")
        finally:
            feed.close()


if __name__ == "__main__":
    import argparse
    import sys
    from pathlib import Path

    cli = argparse.ArgumentParser(allow_abbrev=False)
    cli.add_argument("--wifi-readonly", required=True, action="store_true")
    cli.parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    # An independent process has not yet loaded any DDS participant profiles.
    sys.path.extend(["/opt/ros/jazzy/lib/python3.12/site-packages", "/usr/lib/python3/dist-packages"])
    from camera_live import CameraFeed

    try:
        print(json.dumps(wifi_readonly(CameraFeed), ensure_ascii=False))
    except (RuntimeError, ImportError, OSError) as exc:
        cli.exit(1, f"未通过无线相机只读验收：{exc}\n")
