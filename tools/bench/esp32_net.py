# SPDX-License-Identifier: GPL-3.0-or-later
"""Find the bench ESP32's network console when its mDNS name does not resolve.

    from esp32_net import resolve
    url = resolve("socket://openvrx-bench.local:2323")   # returns a working socket:// URL or the input

mDNS on the bench host drops out now and then (the name answers, then times out minutes later), while
the ESP32 stays on Wi-Fi. Order: the URL as given; the last address that worked (cached in
~/.cache/openvrx/esp32-url); every IPv4 neighbour in the ARP table that answers "get" with "OK get"
on the console port, Espressif MAC prefixes first; then the same once more after sending
an empty UDP datagram to every address of the LAN, which fills the ARP table (the router may have
given the ESP32 a new address). A found address is cached for next time. Only the network is used:
opening the ESP32's USB port would reset it.
"""
import ipaddress
import os
import re
import socket
import subprocess
import time
from urllib.parse import urlparse

CACHE = os.path.expanduser("~/.cache/openvrx/esp32-url")


# Espressif OUIs (first three octets, lowercase) from the IEEE registration authority
# (standards-oui.ieee.org/oui/oui.csv, downloaded 2026-12-17), covering the assignments of
# "Espressif Inc." and "Espressif Systems (Singapore) Pte. Ltd". NOT exhaustive: the registry
# grows and Espressif can be assigned new OUIs, so a neighbour whose MAC is not listed here is
# still probed after these (BENCH-23); the list only sets the probe order, never excludes one.
_ESPRESSIF_OUI_TEXT = """
00:4b:12 00:70:07 00:fb:4a 04:83:08 04:b2:47 08:3a:8d 08:3a:f2 08:92:72
08:a6:f7 08:ad:0a 08:b6:1f 08:d1:f9 08:f9:e0 0c:4e:a0 0c:8b:95 0c:b8:15
0c:dc:7e 10:00:3b 10:06:1c 10:20:ba 10:51:db 10:52:1c 10:91:a8 10:97:bd
10:a8:5b 10:b4:1d 10:bd:a3 14:08:08 14:2b:2f 14:33:5c 14:63:93 14:c1:9f
18:8b:0e 18:fe:34 1c:29:04 1c:64:65 1c:69:20 1c:8b:84 1c:8f:57 1c:9d:c2
1c:c3:ab 1c:db:d4 1c:e4:cb 20:25:65 20:43:a8 20:50:0d 20:6e:f1 20:9b:a9
20:d5:c2 20:e5:a4 20:e7:c8 24:0a:c4 24:4c:ab 24:58:7c 24:62:ab 24:6f:28
24:a1:60 24:b2:de 24:d7:eb 24:dc:c3 24:ec:4a 28:05:a5 28:37:2f 28:56:2f
28:84:85 2c:3a:e8 2c:bc:bb 2c:f4:32 30:30:f9 30:76:f5 30:83:98 30:ae:a4
30:c6:f7 30:c9:22 30:e8:b9 30:ed:a0 34:5f:45 34:85:18 34:86:5d 34:94:54
34:98:7a 34:ab:95 34:b4:72 34:b7:da 34:c9:34 34:cd:b0 38:18:2b 38:3e:51
38:44:be 3c:0d:0d 3c:0f:02 3c:61:05 3c:71:bf 3c:84:27 3c:8a:1f 3c:dc:75
3c:e2:55 3c:e9:0e 40:22:d8 40:2b:d6 40:4c:ca 40:91:51 40:f5:20 44:17:93
44:1b:f6 44:1d:64 44:7b:30 44:b1:76 44:bd:8d 48:27:e2 48:31:b7 48:3f:da
48:55:19 48:9d:31 48:af:f3 48:ca:43 48:e7:29 48:f6:ee 4c:11:ae 4c:75:25
4c:84:21 4c:c3:82 4c:eb:d6 50:02:91 50:78:7d 54:16:a5 54:2b:88 54:32:04
54:43:b2 54:5a:a6 54:9d:ea 58:2a:bd 58:2b:d3 58:8c:81 58:b1:45 58:bf:25
58:cf:79 58:e6:c5 5c:01:3b 5c:cf:7f 60:01:94 60:55:f9 64:89:14 64:b7:08
64:e8:33 68:09:47 68:25:dd 68:67:25 68:9d:d2 68:b6:b3 68:c6:3a 68:ee:8f
68:fe:71 6c:2f:a0 6c:3d:d8 6c:b4:56 6c:c4:af 6c:c8:40 6c:e2:10 70:03:9f
70:04:1d 70:4b:ca 70:af:09 70:b8:f6 74:4d:bd 74:89:27 78:1c:3c 78:21:84
78:42:1c 78:e3:6d 78:ee:4c 7c:0c:5f 7c:2c:67 7c:4f:ad 7c:73:98 7c:87:ce
7c:9e:bd 7c:d5:44 7c:df:a1 7c:e8:b1 80:45:6b 80:53:e0 80:64:6f 80:65:99
80:7d:3a 80:b5:4e 80:f1:b2 80:f3:da 84:0d:8e 84:1f:e8 84:c7:bb 84:cc:a8
84:f0:3b 84:f3:eb 84:f7:03 84:fc:e6 88:13:bf 88:56:a6 88:57:21 88:f1:55
8c:45:98 8c:4b:14 8c:4f:00 8c:8c:29 8c:94:df 8c:aa:b5 8c:bf:ea 8c:ce:4e
8c:fd:49 90:15:06 90:38:0c 90:64:9b 90:70:69 90:97:d5 90:b3:39 90:da:72
90:e5:b1 94:3c:c6 94:51:dc 94:54:c5 94:a9:90 94:b5:55 94:b9:7e 94:e6:86
98:3d:ae 98:88:e0 98:a3:16 98:c3:77 98:cd:ac 98:f4:ab 9c:13:9e 9c:96:d5
9c:9c:1f 9c:9e:6e 9c:cc:01 9c:e0:87 a0:20:a6 a0:60:25 a0:76:4e a0:85:e3
a0:a3:b3 a0:b7:65 a0:dd:6c a0:f2:62 a4:7b:9d a4:cb:8f a4:cf:12 a4:e5:7c
a4:e9:72 a4:f0:0f a8:03:2a a8:42:e3 a8:46:74 a8:48:fa a8:fd:07 ac:0b:fb
ac:0e:ab ac:15:18 ac:27:6e ac:67:b2 ac:a2:6a ac:a7:04 ac:d0:74 ac:eb:e6
b0:3f:d3 b0:81:84 b0:a6:04 b0:a7:32 b0:b2:1c b0:cb:d8 b4:3a:45 b4:41:16
b4:47:35 b4:8a:0a b4:a6:4a b4:bf:e9 b4:e6:2d b4:fe:b5 b8:1f:3f b8:7b:4d
b8:bb:11 b8:d6:1a b8:f0:09 b8:f8:62 bc:19:26 bc:dd:c2 bc:ff:4d c0:49:ef
c0:4e:30 c0:5d:89 c0:cd:d6 c4:4f:33 c4:5b:be c4:9a:90 c4:9e:7e c4:d8:d5
c4:dd:57 c4:de:e2 c8:2b:96 c8:2e:18 c8:85:41 c8:8a:7b c8:c9:a3 c8:da:29
c8:ea:71 c8:ed:8b c8:f0:9e cc:50:e3 cc:68:c7 cc:7b:5c cc:7e:1f cc:8d:a2
cc:ba:97 cc:db:a7 cc:e7:32 d0:9a:af d0:cf:13 d0:ef:76 d4:05:92 d4:8a:fc
d4:8c:49 d4:d4:da d4:e9:f4 d4:f9:8d d8:13:2a d8:23:32 d8:3b:da d8:85:ac
d8:a0:1d d8:bc:38 d8:bf:c0 d8:f1:5b dc:06:75 dc:0a:69 dc:1e:d5 dc:4f:22
dc:54:75 dc:55:b1 dc:b4:d9 dc:da:0c e0:5a:1b e0:72:a1 e0:8c:fe e0:98:06
e0:c7:db e0:e2:e6 e4:65:b8 e4:b0:63 e4:b3:23 e8:06:90 e8:31:cd e8:3d:c1
e8:68:e7 e8:6b:ea e8:9f:6d e8:db:84 e8:ed:bd e8:f6:0a e8:fb:99 ec:62:60
ec:64:c9 ec:94:cb ec:c9:ff ec:d6:1b ec:da:3b ec:e3:34 ec:fa:bc f0:08:d1
f0:16:1d f0:24:f9 f0:9e:9e f0:f5:bd f4:12:fa f4:2d:c9 f4:65:0b f4:cf:a2
f8:0c:4e f8:42:4a f8:43:ee f8:5b:1b f8:b3:b7 fc:01:2c fc:b4:67 fc:dc:55
fc:e8:c0 fc:f5:c4
"""
ESPRESSIF_OUI = frozenset(_ESPRESSIF_OUI_TEXT.split())


def _is_espressif(mac):
    """True when mac (lowercase 'aa:bb:cc:dd:ee:ff') starts with a known Espressif OUI."""
    return bool(mac) and mac[:8] in ESPRESSIF_OUI


def _is_console(host, port, timeout=1.0):
    """True when host:port answers 'get' like att_ctl ('OK get db=...')."""
    try:
        with socket.create_connection((host, port), timeout=timeout) as s:
            s.settimeout(timeout)
            s.sendall(b"get\n")
            buf = b""
            while b"\n" not in buf or b"OK get" not in buf:
                chunk = s.recv(1024)
                if not chunk:
                    break
                buf += chunk
                if len(buf) > 4096:
                    break
            return b"OK get" in buf
    except OSError:
        return False


def _cache(url):
    try:
        os.makedirs(os.path.dirname(CACHE), exist_ok=True)
        with open(CACHE, "w") as f:
            f.write(url + "\n")
    except OSError:
        pass


def _parse_neighbours(text):
    """[(ip, mac)] from `ip neigh` output. Skips FAILED/INCOMPLETE entries and lines that do not
    start with an IPv4 address (IPv6). mac is the lladdr lowercased, or None when the entry has no
    lladdr. Pure so a test can feed it canned text (BENCH-23)."""
    out = []
    for line in text.splitlines():
        if "FAILED" in line or "INCOMPLETE" in line:
            continue
        m = re.match(r"(\d+\.\d+\.\d+\.\d+) ", line)
        if not m:
            continue
        mac = re.search(r"lladdr ([0-9a-fA-F:]{17})", line)
        out.append((m.group(1), mac.group(1).lower() if mac else None))
    return out


def _neighbours():
    p = subprocess.run(["ip", "-4", "neigh"], capture_output=True, text=True)
    return _parse_neighbours(p.stdout)


def _espressif_first(nbrs):
    return [n for n in nbrs if _is_espressif(n[1])] + [n for n in nbrs if not _is_espressif(n[1])]


def _lan_hosts(ips):
    """Every host address of the private /24s that the given IPv4 addresses are in."""
    nets = {ipaddress.ip_network(f"{ip}/24", strict=False) for ip in ips}
    return [str(h) for n in sorted(nets) if n.is_private for h in n.hosts()]


def _wake_lan(ips, wait=1.5):
    """One empty UDP datagram (discard port) to every address of the LANs in `ips`: the kernel has to
    ask for each one's MAC first, so whoever is there lands in the ARP table."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for h in _lan_hosts(ips):
            try:
                s.sendto(b"", (h, 9))
            except OSError:
                pass
    time.sleep(wait)


def resolve(url, verbose=True):
    u = urlparse(url)
    if u.scheme != "socket" or not u.hostname:
        return url
    port = u.port or 2323
    if _is_console(u.hostname, port):
        try:  # remember the address behind the name for the next time mDNS drops out
            _cache(f"socket://{socket.gethostbyname(u.hostname)}:{port}")
        except OSError:
            pass
        return url
    tried = {u.hostname}
    nbrs = _neighbours()
    mac_of = dict(nbrs)
    cands = []
    try:
        with open(CACHE) as f:
            cached = urlparse(f.read().strip())
        if cached.hostname:
            cands.append((cached.hostname, mac_of.get(cached.hostname)))
    except OSError:
        pass
    # BENCH-23: probe the Espressif MAC prefixes first. The OUI list is not exhaustive (the IEEE
    # registry grows), so a neighbour whose MAC is not listed is still probed after these; the list
    # only sets the probe order, it never excludes a neighbour.
    cands += _espressif_first(nbrs)
    known = [ip for ip, _ in cands]
    for again in (False, True):
        if again:  # the ARP table only lists hosts this PC talked to lately: fill it, then look again
            _wake_lan(known)
            cands = _espressif_first(_neighbours())
        for host, mac in cands:
            if host in tried:
                continue
            tried.add(host)
            if _is_console(host, port, timeout=0.5):
                found = f"socket://{host}:{port}"
                _cache(found)
                if verbose:
                    if mac is None:
                        note = "MAC unknown"
                    elif _is_espressif(mac):
                        note = f"MAC {mac}, Espressif"
                    else:
                        note = f"MAC {mac}, not Espressif"
                    print(f"ESP32: {u.hostname} not reachable, using {found} ({note})")
                return found
    return url
