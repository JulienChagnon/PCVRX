#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline test of esp32_net: no network, no `ip`, no serial, no USB.

Fakes the three things resolve() touches: _is_console (records the probe order and
answers only for a chosen set of hosts), the subprocess behind _neighbours (a canned
`ip -4 neigh` table), and CACHE (a temp file). Checks the BENCH-23 changes: lladdr is
parsed out of the ARP table, Espressif MAC prefixes are probed before other neighbours,
other neighbours are still reached when the Espressif one does not answer, and the
message names the chosen IP and whether its MAC is Espressif.

    test_esp32_net.py

Prints one line per case and exits non-zero on a failure.
"""
import contextlib
import io
import os
import shutil
import sys
import tempfile
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import esp32_net  # noqa: E402

URL = "socket://openvrx-bench.local:2323"

# A non-Espressif neighbour first in the table, then FAILED / INCOMPLETE / IPv6 lines that must
# be skipped, an Espressif neighbour with an upper-case lladdr, and a neighbour with no lladdr.
CANNED = (
    "192.168.68.1 dev wlan0 lladdr aa:bb:cc:dd:ee:ff STALE\n"
    "192.168.68.50 dev wlan0 FAILED\n"
    "192.168.68.51 dev wlan0 INCOMPLETE\n"
    "fe80::1 dev wlan0 router lladdr 11:22:33:44:55:66 REACHABLE\n"
    "192.168.68.120 dev wlan0 lladdr 3C:71:BF:11:22:33 REACHABLE\n"
    "192.168.68.199 dev wlan0 REACHABLE\n"
)


class FakeSubprocess:
    def __init__(self, text):
        self.text = text

    def run(self, cmd, **kw):
        assert cmd == ["ip", "-4", "neigh"], cmd
        return types.SimpleNamespace(stdout=self.text)


def run_resolve(answering, cached=None, after_wake=None):
    """Resolve URL with the fakes in place; return (result, probe_order, printed, tmp).
    after_wake: the ARP table once the LAN has been woken (default: unchanged)."""
    tmp = tempfile.mkdtemp(prefix="esp32net-")
    cache_path = os.path.join(tmp, "esp32-url")
    if cached is not None:
        with open(cache_path, "w") as f:
            f.write(cached)
    esp32_net.CACHE = cache_path
    esp32_net.subprocess = FakeSubprocess(CANNED)
    order = []

    def fake_console(host, port, timeout=1.0):
        order.append(host)
        return host in answering

    def fake_wake(ips, wait=1.5):
        order.append("wake")
        if after_wake is not None:
            esp32_net.subprocess = FakeSubprocess(after_wake)

    esp32_net._is_console = fake_console
    esp32_net._wake_lan = fake_wake
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        result = esp32_net.resolve(URL)
    return result, order, buf.getvalue(), tmp


def case_parser():
    got = esp32_net._parse_neighbours(CANNED)
    want = [("192.168.68.1", "aa:bb:cc:dd:ee:ff"),
            ("192.168.68.120", "3c:71:bf:11:22:33"),
            ("192.168.68.199", None)]
    if got != want:
        return f"parse mismatch: {got}"
    return None


def case_ouis():
    if not esp32_net.ESPRESSIF_OUI:
        return "OUI list empty"
    if not esp32_net._is_espressif("3c:71:bf:11:22:33"):
        return "3c:71:bf not recognised as Espressif"
    if esp32_net._is_espressif("aa:bb:cc:dd:ee:ff"):
        return "aa:bb:cc wrongly recognised as Espressif"
    if esp32_net._is_espressif(None):
        return "None mac wrongly recognised as Espressif"
    return None


def case_espressif_first():
    result, order, out, tmp = run_resolve({"192.168.68.120"})
    shutil.rmtree(tmp, ignore_errors=True)
    if result != "socket://192.168.68.120:2323":
        return f"expected the Espressif neighbour, got {result}"
    if order != ["openvrx-bench.local", "192.168.68.120"]:
        return f"probe order {order}"
    if "192.168.68.120" not in out or "not Espressif" in out:
        return f"message should name the IP and say Espressif: {out!r}"
    return None


def case_fallback():
    result, order, out, tmp = run_resolve({"192.168.68.1"})
    shutil.rmtree(tmp, ignore_errors=True)
    if result != "socket://192.168.68.1:2323":
        return f"expected fallback to the non-Espressif neighbour, got {result}"
    if order.index("192.168.68.120") >= order.index("192.168.68.1"):
        return f"Espressif neighbour not probed first: {order}"
    if "not Espressif" not in out:
        return f"message should say 'not Espressif': {out!r}"
    return None


def case_mac_unknown():
    result, order, out, tmp = run_resolve({"192.168.68.199"})
    shutil.rmtree(tmp, ignore_errors=True)
    if result != "socket://192.168.68.199:2323":
        return f"expected the no-lladdr neighbour, got {result}"
    if "MAC unknown" not in out:
        return f"message should say 'MAC unknown': {out!r}"
    return None


def case_cache_first():
    result, order, out, tmp = run_resolve({"192.168.68.9"},
                                          cached="socket://192.168.68.9:2323\n")
    shutil.rmtree(tmp, ignore_errors=True)
    if result != "socket://192.168.68.9:2323":
        return f"expected the cached address, got {result}"
    if order != ["openvrx-bench.local", "192.168.68.9"]:
        return f"cached address should be probed before neighbours: {order}"
    return None


def case_new_address():
    result, order, out, tmp = run_resolve(
        {"192.168.68.102"}, after_wake=CANNED + "192.168.68.102 dev wlan0 lladdr 7c:9e:bd:01:02:03 REACHABLE\n")
    shutil.rmtree(tmp, ignore_errors=True)
    if result != "socket://192.168.68.102:2323":
        return f"expected the address that showed up after waking the LAN, got {result}"
    if order[-2:] != ["wake", "192.168.68.102"] or len(order) != len(set(order)):
        return f"should wake once, then probe only the new address: {order}"
    return None


def case_absent():
    result, order, out, tmp = run_resolve(set())
    shutil.rmtree(tmp, ignore_errors=True)
    if result != URL or order.count("wake") != 1:
        return f"an absent ESP32 should give the URL back after one wake: {result} {order}"
    return None


def case_lan_hosts():
    got = esp32_net._lan_hosts(["192.168.68.9", "192.168.68.200", "8.8.8.8"])
    if len(got) != 254 or got[0] != "192.168.68.1" or got[-1] != "192.168.68.254":
        return f"one private /24 expected, got {len(got)} addresses"
    return None


def main():
    cases = [
        ("parse ip neigh output", case_parser),
        ("Espressif OUI check", case_ouis),
        ("Espressif neighbour probed first", case_espressif_first),
        ("fallback keeps other neighbours", case_fallback),
        ("neighbour without lladdr", case_mac_unknown),
        ("cached address probed first", case_cache_first),
        ("new address found by waking the LAN", case_new_address),
        ("absent ESP32 gives the URL back", case_absent),
        ("only private LANs are woken", case_lan_hosts),
    ]
    ok = True
    for name, fn in cases:
        err = fn()
        ok &= err is None
        print(f"{'FAIL' if err else 'ok  '} {name}" + (f"  <- {err}" if err else ""))
    print("all passed" if ok else "FAILURES")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()