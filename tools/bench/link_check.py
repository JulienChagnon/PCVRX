#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""C5 -> FX2 link acceptance test: is this wiring (or adapter board) good enough to record on?

Stages, in order; the first hard failure stops the run, because a wedged FX2 only
recovers by power-off and every later stage would just say "no data":

  usb     the FX2 is on USB at high speed, no enumeration errors on its port in the kernel log
  c5      the C5 answers, phy=ok, clock on; lanes/clk read from its status
  walk    lane walk: `selftest const` one lane at a time, a short capture each; every lane
          must land on its own word bit, all lanes together on the bits the sample format uses
  quiet   N starts of a 2 s capture with the lanes held still (clock path alone)
  live    N starts with the real lanes switching
  stream  one long continuous capture with live lanes

Every capture is `openvrx-cli record`, the same path the app and fpvigil use. Captures for
the lane walk go to a scratch folder and are deleted; the soaks are drains (nothing written).

    link_check.py [--c5 /dev/ttyACM0] [--quiet 30] [--live 60] [--stream-s 60]
                  [--only usb,c5,walk,quiet,live,stream] [--out DIR]

Thresholds per 2 s start: hard FAIL on "no data", "stopping early" or more than 1 % short;
MARGINAL above 1 ms of FIFO-full (a healthy link loses about 0.1 ms). One JSON line per
capture goes to DIR/link-YYYYmmdd-HHMMSS.jsonl (default ~/openvrx-work/link-check).
Exit status 0 when every stage run passed, 1 otherwise. Needs pyserial.
"""
import argparse
import collections
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

import serial

CLI = Path.home() / "OpenVRX/host/target/release/openvrx-cli"
FX2_IDS = {("1209", "0001"): "OpenVRX FX2 (firmware loaded)", ("04b4", "8613"): "bare FX2 (boot loader)"}
DEAD = ("no data from the FX2", "stream slower than expected")
MARGINAL_MS = 1.0  # FIFO-full per start above this = marginal
SHORT_FAIL_PCT = 1.0


class FX2Dead(Exception):
    pass


class C5:
    """The C5 console, opened without resetting the chip (RTS dropped before DTR on Linux)."""

    def __init__(self, port):
        s = serial.Serial()
        s.port, s.baudrate, s.timeout, s.write_timeout = port, 115200, 0.05, 2
        s.open()
        s.rts = False
        s.dtr = False
        s.reset_input_buffer()
        self.s = s

    def cmd(self, text, timeout=3.0):
        word = text.split()[0]
        self.s.write((text + "\n").encode())
        deadline = time.monotonic() + timeout
        buf = ""
        while time.monotonic() < deadline:
            buf += self.s.read(4096).decode(errors="replace")
            *lines, buf = buf.split("\n")
            for line in lines:
                if line.strip().startswith(("OK " + word, "ERR " + word)):
                    return line.strip()
        raise TimeoutError(f"C5: no reply to {text!r}")

    def close(self):
        self.s.close()


def kv(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


class Run:
    def __init__(self, a):
        self.a = a
        out = Path(a.out).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        self.log_path = out / f"link-{datetime.now():%Y%m%d-%H%M%S}.jsonl"
        self.log = open(self.log_path, "w")
        self.results = {}  # stage -> (verdict, detail)

    def write(self, row):
        row["t"] = datetime.now().isoformat(timespec="seconds")
        self.log.write(json.dumps(row) + "\n")
        self.log.flush()

    def record(self, base, seconds, stage):
        """One `openvrx-cli record`; returns its --json summary. Raises FX2Dead on a dead stream."""
        with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as f:
            js = f.name
        try:
            r = subprocess.run([str(self.a.cli), "record", str(base), "--lanes", self.lanes, "--clk", self.clk,
                                "--seconds", str(seconds), "--json", js],
                               capture_output=True, text=True, timeout=seconds * 3 + 30)
            out = r.stdout + r.stderr
            try:
                summary = json.loads(Path(js).read_text())
            except (OSError, ValueError):
                summary = {}
        finally:
            Path(js).unlink(missing_ok=True)
        summary.update(stage=stage, rc=r.returncode)
        dead = next((m for m in DEAD if m in out), None)
        if dead:
            summary["dead"] = dead
        self.write(summary)
        if dead or r.returncode != 0:
            raise FX2Dead(dead or out.strip().splitlines()[-1] if out.strip() else f"rc {r.returncode}")
        return summary

    # ---- stages ----

    def usb(self):
        found = []
        for d in Path("/sys/bus/usb/devices").iterdir():
            try:
                ids = ((d / "idVendor").read_text().strip(), (d / "idProduct").read_text().strip())
            except OSError:
                continue
            if ids in FX2_IDS:
                found.append((d.name, FX2_IDS[ids], (d / "speed").read_text().strip()))
        if not found:
            return "FAIL", "no FX2 on USB (plugged in? rear port?)"
        if len(found) > 1:
            return "FAIL", f"more than one FX2: {found}"
        port, what, speed = found[0]
        self.fx2_port = port
        # Kernel lines about this port since the last time it enumerated cleanly started.
        k = subprocess.run(["journalctl", "-k", "--since", "-15min", "--no-pager", "-o", "cat"],
                           capture_output=True, text=True).stdout.splitlines()
        errs = [l for l in k if re.search(rf"usb {re.escape(port)}:.*(error|not accepting|disabled)", l)]
        detail = f"port {port}, {what}, {speed} Mbit/s"
        self.write({"stage": "usb", "port": port, "device": what, "speed": speed, "kernel_errors": errs})
        if speed != "480":
            return "FAIL", detail + " (needs 480: high speed)"
        if errs:
            return "MARGINAL", detail + f"; {len(errs)} kernel error(s) in 15 min, last: {errs[-1].strip()}"
        return "PASS", detail

    def c5(self):
        st = self.c5c.cmd("status")
        v = kv(st)
        self.lanes = self.a.lanes or v.get("lanes", "6x6")
        self.clk = self.a.clk or v.get("clk", "15")
        self.write({"stage": "c5", "status": st})
        bad = [f"{k}={v.get(k)}" for k, want in (("phy", "ok"), ("clk_on", "1"), ("boot", "ok")) if v.get(k) != want]
        if v.get("selftest", "off") != "off":
            self.c5c.cmd("selftest off")
            bad.append(f"selftest was {v.get('selftest')} (turned off)")
        detail = f"lanes {self.lanes}, clk {self.clk}, {float(v.get('hz', 0)) / 1e6:.2f} MS/s, up {int(v.get('up_ms', 0)) // 1000} s"
        return ("FAIL" if any(not b.startswith("selftest") for b in bad) else "PASS"), \
            detail + (f"; {', '.join(bad)}" if bad else "")

    def walk(self):
        rep = self.c5c.cmd("selftest const 0")
        n = int(kv(rep).get("lanes", 0))
        if not n:
            return "FAIL", f"selftest const not accepted: {rep}"
        tmp = Path(tempfile.mkdtemp(prefix="linkwalk-"))
        try:
            def word_of(value):
                self.c5c.cmd(f"selftest const {value:x}")
                time.sleep(0.05)
                base = tmp / f"c{value:x}"
                s = self.record(base, 0.05, "walk")
                side = json.loads(Path(str(base) + ".openvrx.json").read_text())
                rx = side["receivers"][0]
                wb = rx["sample_format"]["lanes"]["word_bytes"]
                raw = (tmp / rx["file"]).read_bytes()
                raw = raw[len(raw) // 10 // wb * wb:]  # skip the stream start
                words = memoryview(raw).cast("H" if wb == 2 else "B")
                (w, c), = collections.Counter(words).most_common(1)
                self.fmt = rx["sample_format"]["lanes"]
                return w, c / len(words), wb
            w0, share0, wb = word_of(0)
            lane_bit, problems = {}, []
            if w0 != 0:
                problems.append(f"all lanes low reads {w0:#06x}, not 0 (a bit stuck high)")
            for k in range(n):
                w, share, _ = word_of(1 << k)
                bits = [b for b in range(8 * wb) if w >> b & 1]
                if share < 0.999:
                    problems.append(f"lane {k}: only {share:.1%} of words steady (noise or a loose contact)")
                if len(bits) != 1:
                    problems.append(f"lane {k}: word {w:#06x} has {len(bits)} bits set (open or shorted lane)")
                else:
                    lane_bit[k] = bits[0]
            wall, share_all, _ = word_of((1 << n) - 1)
            dup = [b for b, c in collections.Counter(lane_bit.values()).items() if c > 1]
            if dup:
                problems.append(f"lanes share word bit(s) {dup} (shorted or swapped wires)")
            # The bits the sample format reads: each component's adc_bits sit from word_msb down.
            enc = self.fmt["encoding"]
            want = 0
            for comp in ("i", "q"):
                c = enc[comp]
                for j in range(len(c["adc_bits"])):
                    want |= 1 << (c["word_msb"] - j)
            if wall != want:
                problems.append(f"all lanes high reads {wall:#06x}, the format uses {want:#06x}")
            self.write({"stage": "walk", "lanes": n, "lane_bit": lane_bit, "all_high": wall, "want": want,
                        "problems": problems})
            mapping = " ".join(f"{k}>{b}" for k, b in sorted(lane_bit.items()))
            if problems:
                return "FAIL", "; ".join(problems) + f" (lane>bit {mapping})"
            return "PASS", f"{n} lanes, each on its own bit, all-high {wall:#06x} = format (lane>bit {mapping})"
        finally:
            try:
                self.c5c.cmd("selftest off")
            finally:
                for p in tmp.iterdir():
                    p.unlink()
                tmp.rmdir()

    def soak(self, stage, starts):
        quiet = stage == "quiet"
        self.c5c.cmd("selftest const 0" if quiet else "selftest off")
        lost, marginal = [], 0
        try:
            for i in range(1, starts + 1):
                try:
                    s = self.record("-", 2, stage)
                except FX2Dead as e:
                    print(f"  start {i}: {e}", flush=True)
                    return "FAIL", f"wedged at start {i}/{starts}: {e}" + self._lost_tail(lost)
                ms, short = s.get("fifo_lost_ms") or 0.0, s.get("short_pct") or 0.0
                lost.append(ms)
                flag = ""
                if short > SHORT_FAIL_PCT:
                    print(f"  start {i}: {short:.1f} % short", flush=True)
                    return "FAIL", f"start {i}/{starts} {short:.1f} % short" + self._lost_tail(lost)
                if ms > MARGINAL_MS:
                    marginal += 1
                    flag = "  <- marginal"
                print(f"  start {i:2d}/{starts}: {s.get('measured_bps', 0) / 1e6:7.3f} MB/s  fifo_full {ms:7.2f} ms{flag}",
                      flush=True)
        finally:
            if quiet:
                self.c5c.cmd("selftest off")
        detail = f"{starts}/{starts} starts" + self._lost_tail(lost)
        if marginal:
            return "MARGINAL", detail + f"; {marginal} start(s) over {MARGINAL_MS} ms FIFO-full"
        return "PASS", detail

    @staticmethod
    def _lost_tail(lost):
        if not lost:
            return ""
        return f", FIFO-full per start max {max(lost):.2f} ms, median {sorted(lost)[len(lost) // 2]:.2f} ms"

    def stream(self, seconds):
        self.c5c.cmd("selftest off")
        try:
            s = self.record("-", seconds, "stream")
        except FX2Dead as e:
            return "FAIL", f"{seconds} s stream: {e}"
        ms, short = s.get("fifo_lost_ms") or 0.0, s.get("short_pct") or 0.0
        detail = (f"{seconds} s at {s.get('measured_bps', 0) / 1e6:.3f} MB/s, short {short:.3f} %, "
                  f"FIFO-full {ms:.2f} ms, transfer errors {s.get('transfer_errors')}, restarts {s.get('restarts')}")
        if short > SHORT_FAIL_PCT or s.get("transfer_errors") or s.get("restarts"):
            return "FAIL", detail
        if ms > MARGINAL_MS * seconds / 2:
            return "MARGINAL", detail
        return "PASS", detail


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--c5", default="/dev/ttyACM0")
    p.add_argument("--cli", default=str(CLI))
    p.add_argument("--lanes", help="lane preset (default: the C5's current one)")
    p.add_argument("--clk", help="clock divider (default: the C5's current one)")
    p.add_argument("--quiet", type=int, default=30, help="starts with the lanes held still")
    p.add_argument("--live", type=int, default=60, help="starts with live lanes")
    p.add_argument("--stream-s", type=int, default=60, help="continuous capture length")
    p.add_argument("--only", help="comma-separated stages (usb,c5,walk,quiet,live,stream); c5 always runs")
    p.add_argument("--out", default="~/openvrx-work/link-check")
    a = p.parse_args()
    only = set(a.only.split(",")) | {"c5"} if a.only else None

    r = Run(a)
    r.c5c = C5(a.c5)
    stages = [("usb", r.usb), ("c5", r.c5), ("walk", r.walk), ("quiet", lambda: r.soak("quiet", a.quiet)),
              ("live", lambda: r.soak("live", a.live)), ("stream", lambda: r.stream(a.stream_s))]
    stopped = None
    try:
        for name, fn in stages:
            if only and name not in only:
                continue
            if stopped:
                r.results[name] = ("SKIP", f"after the {stopped} failure: power-cycle the C5 and the FX2 together first")
                continue
            print(f"== {name}", flush=True)
            try:
                verdict, detail = fn()
            except FX2Dead as e:  # a capture inside the stage died
                verdict, detail = "FAIL", f"FX2 stopped: {e}"
            except (TimeoutError, serial.SerialException, subprocess.TimeoutExpired) as e:
                verdict, detail = "FAIL", str(e)
            r.results[name] = (verdict, detail)
            print(f"   {verdict}: {detail}", flush=True)
            if verdict == "FAIL":
                stopped = name
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        try:
            r.c5c.cmd("selftest off")
        except Exception:
            pass
        r.c5c.close()
    r.write({"stage": "summary", "results": r.results})
    print("\n=== link check")
    for name, (verdict, detail) in r.results.items():
        print(f"{'!!!' if verdict == 'FAIL' else '   '} {name:6s} {verdict:8s} {detail}")
    ok = r.results and all(v in ("PASS",) for v, _ in r.results.values())
    print(f"\nlog: {r.log_path}")
    print("RESULT:", "PASS" if ok else "NOT PASSED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
