"""Local route fixtures and real in-memory H.264; ROS/DDS and devices are never loaded."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "checks")]
import live_camera_test as fixtures  # noqa: E402

import live_start  # noqa: E402
import live_transport as net  # noqa: E402
from live_backend import ReadOnlyBridge  # noqa: E402


def path_data(dev=net.WIFI, address="192.168.25.88"):
    return (
        [dict(dst=net.ORIN, dev=dev, prefsrc=address, flags=[])],
        [
            dict(
                ifname=dev,
                operstate="UP",
                flags=["UP", "LOWER_UP", "BROADCAST", "MULTICAST"],
                addr_info=[dict(family="inet", local=address, prefixlen=24, scope="global")],
            )
        ],
        [dict(dst=str(net.STATION), dev=dev, prefsrc=address, scope="link", protocol="kernel", flags=[])],
    )


class Routes(unittest.TestCase):
    def test_only_kernel_queries(self):
        for dev in (net.WIFI, net.CABLE):
            answers = [NS(stdout=json.dumps(x)) for x in path_data(dev)]
            with (
                patch.object(net, "_physical_interface", return_value=True),
                patch.object(net.subprocess, "run", side_effect=answers) as invoke,
            ):
                self.assertEqual(net.route(), "192.168.25.88")
                self.assertEqual(
                    [c.args[0] for c in invoke.call_args_list],
                    [
                        ["/usr/bin/ip", "-j", "-4", "route", "get", net.ORIN],
                        ["/usr/bin/ip", "-j", "-4", "address", "show"],
                        ["/usr/bin/ip", "-j", "-4", "route", "show", "table", "main"],
                    ],
                )
                for c in invoke.call_args_list:
                    self.assertTrue(c.kwargs["check"])
                    self.assertFalse(c.kwargs.get("shell", False))
                    self.assertLessEqual(c.kwargs["timeout"], 0.5)

    def test_no_route_guessing(self):
        for label, mutate in {
            "gateway": lambda r, a, p: r[0].update(gateway="192.168.25.1"),
            "unknown interface": lambda r, a, p: r[0].update(dev="tun0"),
            "wrong target": lambda r, a, p: r[0].update(dst="192.168.25.22"),
            "policy route": lambda r, a, p: r[0].update(table=111),
            "missing": lambda r, a, p: r.clear(),
            "ambiguous": lambda r, a, p: r.append(r[0]),
            "two interfaces": lambda r, a, p: a.extend(path_data(net.CABLE)[1]),
            "offline": lambda r, a, p: a[0].update(operstate="DOWN"),
            "no multicast": lambda r, a, p: a[0].update(flags=["LOWER_UP", "UP", "BROADCAST"]),
            "bad mask": lambda r, a, p: a[0]["addr_info"][0].update(prefixlen=16),
            "missing address": lambda r, a, p: a.clear(),
            "wrong source": lambda r, a, p: r[0].update(prefsrc="192.168.25.89"),
            "manual network": lambda r, a, p: p[0].update(protocol="static"),
            "routed": lambda r, a, p: p[0].update(gateway="192.168.25.2"),
            "duplicate network": lambda r, a, p: p.append(p[0]),
            "host override": lambda r, a, p: p.append({"dst": "192.168.25.201", "dev": "other"}),
        }.items():
            data = path_data()
            mutate(*data)
            with (
                self.subTest(label=label),
                patch.object(net, "_physical_interface", return_value=True),
                patch.object(net, "_kernel", side_effect=data),
                self.assertRaises(RuntimeError),
            ):
                net.route()
        for address in (
            "127.0.0.1",
            "192.168.25.0",
            "192.168.25.1",
            net.ORIN,
            "192.168.25.201",
            "192.168.25.255",
            "10.20.30.40",
            "192.168.24.5",
        ):
            with (
                self.subTest(address=address),
                patch.object(net, "_physical_interface", return_value=True),
                patch.object(net, "_kernel", side_effect=path_data(address=address)),
                self.assertRaises(RuntimeError),
            ):
                net.route()

    def test_auto_detects_any_physical_interface_and_optional_override(self):
        route_info, addresses, paths = path_data("enx001122334455")

        def kernel(*args):
            return {
                ("route", "get", net.ORIN): route_info,
                ("address", "show"): addresses,
                ("route", "show", "table", "main"): paths,
            }[args]

        with (
            patch.object(net, "_kernel", side_effect=kernel),
            patch.object(net, "_physical_interface", side_effect=lambda dev: dev == "enx001122334455"),
        ):
            self.assertEqual(net.route(), "192.168.25.88")
            with patch.dict(os.environ, {"XW5800_PANEL_IFACES": "enp0s31f6"}):
                with self.assertRaises(RuntimeError):
                    net.route()
            route_info, addresses, paths = path_data("tun0")
            with self.assertRaises(RuntimeError):
                net.route()

    def test_errors_and_conflicting_configuration(self):
        for bad in (subprocess.TimeoutExpired("ip", 0.5), OSError(), NS(stdout="null"), NS(stdout="not-json")):
            with patch.object(net.subprocess, "run", side_effect=[bad]), self.assertRaises(RuntimeError):
                net.route()
        create = Mock()
        with (
            patch.object(net, "_physical_interface", return_value=True),
            patch.object(net, "_wireless_interface", return_value=False),
            patch.object(net, "_kernel", side_effect=path_data(net.CABLE)),
            self.assertRaisesRegex(RuntimeError, "有线"),
        ):
            net.wifi_readonly(create)
        with (
            patch.object(net, "_physical_interface", return_value=True),
            patch.object(net, "_wireless_interface", return_value=True),
            patch.object(net, "_kernel", side_effect=path_data()),
            patch.dict(os.environ, ROS_STATIC_PEERS="fake"),
            self.assertRaisesRegex(RuntimeError, "冲突|混用"),
        ):
            net.wifi_readonly(create)
        create.assert_not_called()

    def test_panel_rejects_same_address_switch_around_dds_start(self):
        cable = (net.CABLE, "192.168.25.88")
        wifi = (net.WIFI, cable[1])
        for links in ([cable, wifi], [cable, cable, wifi], [cable] * 3):
            provider = ReadOnlyBridge()
            provider.start = Mock()
            provider.start_pair_clock = Mock()
            provider.close = Mock(wraps=provider.close)
            with (
                self.subTest(links=links),
                patch.dict(os.environ, {}, clear=True),
                patch.object(live_start, "dependencies"),
                patch.object(net, "station_link", side_effect=links),
            ):
                live_start.connect(provider)
                self.assertEqual(provider.start.called, len(links) == 3)
                self.assertEqual(provider.close.called, len(links) == 3 and links[-1] != cable)
                self.assertEqual(provider.start_pair_clock.called, len(links) == 3 and links[-1] == cable)
                if links[-1] == cable:
                    self.assertEqual(provider.link, cable)
                    path = Path(os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
                    self.assertEqual(path.resolve(strict=True), path)
                    self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                    self.assertEqual(ET.parse(path).find(".//{*}address").text, cable[1])
                    provider.close()
                    self.assertFalse(path.exists())
                else:
                    self.assertIn("直连网卡", provider.reason)
                    self.assertFalse(hasattr(provider, "link"))
                self.assertEqual(dict(os.environ), {})

    def test_no_silent_link_switch(self):
        feed = Mock()
        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(
                net,
                "station_link",
                side_effect=[(net.WIFI, "192.168.25.88"), (net.WIFI, "192.168.25.88"), (net.CABLE, "192.168.25.88")],
            ),
            patch.object(net, "_wireless_interface", side_effect=lambda dev: dev == net.WIFI),
            self.assertRaisesRegex(RuntimeError, "有线"),
        ):
            net.wifi_readonly(lambda: feed)
        feed.close.assert_called_once()
        feed.status.assert_not_called()

    def test_stale_single_frame_does_not_pass(self):
        feed = Mock()
        feed.status.return_value = {v: {"ready": True, "frames": 1} for v in ("head", "wrist")}
        timer = NS(monotonic=Mock(side_effect=[0, 0.1, 0.2, 0.3, 0.4, 0.5]), sleep=lambda _: None)
        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(net, "time", timer),
            patch.object(net, "wifi_address", return_value="192.168.25.88"),
            self.assertRaisesRegex(RuntimeError, "超时"),
        ):
            net.wifi_readonly(lambda: feed, 0.5)
        feed.close.assert_called_once()
        self.assertEqual(feed.status.call_count, 4)


class LiveFixture(fixtures.CameraTests):
    """Exercise freeze detection and publisher changes with the shared camera fixture."""

    def test_new_timestamps_do_not_refresh_frozen_frame(self):
        self.feed.start()
        for i in range(8):
            self.send(packet=self.key)
            self.send("wrist")
            status = self.feed.status()
            self.assertFalse(status["external"]["ready"])
            self.assertEqual(status["head"]["ready"], i <= 5)
            if i <= 5:
                self.assertEqual(status["head"]["age_ms"], 100 * i)
            self.assertEqual(status["head"]["frames"], 1)
            self.assertTrue(status["wrist"]["ready"])
            self.assertEqual(status["wrist"]["frames"], i + 1)
            self.advance(100)
        self.assertIsNone(self.feed.latest("head"))
        self.send(packet=self.mirror)
        self.assertEqual(self.feed.status()["head"]["frames"], 2)

    def test_same_key_picture_cannot_advance_after_invalid_packet(self):
        self.feed.start()
        self.send(packet=self.key)
        self.advance(100)
        self.send(packet=b"")
        self.assertIsNone(self.feed.latest("head"))
        self.advance(100)
        self.send(packet=self.key)
        state = self.feed.status()["head"]
        self.assertEqual((state["age_ms"], state["frames"]), (200, 1))
        self.advance(301)
        self.send(packet=self.key)
        self.assertIsNone(self.feed.latest("head"))
        self.advance(100)
        self.send(packet=self.mirror)
        self.assertEqual(self.feed.status()["head"]["frames"], 2)

    def test_black_and_flat_clear_image(self):
        self.feed.start()
        for color in ("black", "white", "#050505"):
            self.send()
            encoder = self.av.CodecContext.create("libx264", "w")
            encoder.width, encoder.height = 640, 480
            encoder.pix_fmt = "yuv420p"
            encoder.time_base = Fraction(1, 10)
            encoder.options = {"tune": "zerolatency", "preset": "ultrafast"}
            encoder.thread_count = 1
            (packet,) = encoder.encode(self.av.VideoFrame.from_image(Image.new("RGB", (640, 480), color)))
            self.advance(100)
            self.send(packet=bytes(packet))
            self.assertIsNone(self.feed.latest("head"))
            self.assertIn("黑帧", self.feed.status()["head"]["reason"])
            self.advance(100)

    def test_missing_duplicate_and_unknown_publisher(self):
        self.feed.start()
        self.send()
        self.send("wrist")
        for count in (0, 2):
            self.counts["head"] = count
            self.assertIsNone(self.feed.latest("head"))
            self.send()
            self.assertIn("不唯一", self.feed.status()["head"]["reason"])
            self.assertTrue(self.feed.status()["wrist"]["ready"])
            self.counts["head"] = 1
            self.assertIsNone(self.feed.latest("head"))
            self.advance(100)
            self.send(packet=self.delta)
            self.assertIsNone(self.feed.latest("head"))
            self.advance(100)
            self.send(packet=self.mirror if count == 0 else self.key)
            self.assertTrue(self.feed.status()["head"]["ready"])
        self.feed._sources["head"].get_publisher_count = Mock(side_effect=RuntimeError())
        self.assertIsNone(self.feed.latest("head"))

    def test_standalone_wifi_two_real_codec_streams(self):
        elapsed = [0.0]

        def tick(t):
            self.advance(100)
            elapsed[0] += t
            self.send()
            self.send("wrist")

        clock = NS(monotonic=lambda: elapsed[0], sleep=tick)

        def create():
            path = os.environ["FASTDDS_DEFAULT_PROFILES_FILE"]
            self.assertEqual(path, os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
            self.assertEqual(os.path.realpath(path, strict=True), path)
            xml = ET.parse(path)
            self.assertEqual([x.text for x in xml.findall(".//{*}address")], ["192.168.25.88"])
            self.assertEqual(xml.find(".//{*}useBuiltinTransports").text, "false")
            self.assertEqual(xml.find(".//{*}type").text, "UDPv4")
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "0")
            return self.feed

        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(net, "time", clock),
            patch.object(net, "_kernel", side_effect=list(path_data()) * 10),
        ):
            result = net.wifi_readonly(create, 1.0)
            self.assertEqual(dict(os.environ), {})
        self.assertEqual(self.lifecycle, ["executor", "node", "context"])
        self.assertEqual([v["frames"] for v in result.values()], [4, 4])
        self.assertEqual(set(result), {"head", "wrist"})
        self.assertNotIn("jpeg", json.dumps(result))
        self.assertIsNone(self.feed.latest("head"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
