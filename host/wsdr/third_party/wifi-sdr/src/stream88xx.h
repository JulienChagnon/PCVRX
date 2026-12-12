// SPDX-License-Identifier: GPL-2.0-only
// Continuous LA streaming from the 8822B: stream8822b.S on the embedded CPU ships each completed
// 64 KiB ring bank (8192 samples) as four C2H data packets + one trailer; this side reassembles the
// banks in order and checks them. Rates are 80 MHz >> rate_sel; over USB 2 (~44 MB/s measured C2H)
// rate_sel 5 (2.5 MS/s, 20 MB/s) is the comfortable setting and 4 (5 MS/s, 40 MB/s) the ceiling.
//
// Integrity checks per bank:
//   framing   every packet is the expected C2H descriptor + length, in order; trailer seq matches (a packet
//             freed by an RX DMA pulse, StreamCfg::rxdma_pulse_us, is put back together first)
//   timing    the CPU's own stamps: each data packet must go out ahead of the ADC coming back to it
//   (a bank that fails framing or timing in a way that leaves the stream in step may be dropped instead of
//   ending the run: StreamCfg::drop_late)
//   staleness live data: the descriptors and the last-sample sentinel the CPU wrote last revolution
//             must have been overwritten by the ADC (if not, that part of the bank is old data);
//             synthetic data: exact pattern match outside those windows
#pragma once

#include <libusb.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "la88xx.h"
#include "session.h"

namespace wsdr {

// StreamCfg::marks: when each phase of Stream8822b::run ended.
struct Marks {
  using tp = std::chrono::steady_clock::time_point;
  tp entered, loaded, configured, posted, armed, first_pkt; // start: CPU program loaded, LA + SRAM set, URBs posted, CPU armed
  tp stopping, halted, cancelled, restored;                 // stop: loop left, CPU halted, URBs cancelled, registers restored
};
struct StreamCfg {
  LaRingCfg la;            // la.rate_sel picks the rate (80 MHz >> rate_sel; LaRingCfg default 2)
  bool synthetic = false;  // host-filled banks, LA left stopped: transport/framing self-test
  int depth = 32;          // bulk-IN transfers kept queued
  int guard_us = 20;       // ship a bank this long after the ADC is due to finish it (< 0: test only)
  bool gapped = false;     // capture one bank, stop, ship, re-arm (banks not contiguous)
  int clk_shift = 0;       // the narrowband widths divide the LA clock: 1 at 10 MHz, 2 at 5 MHz (measured)
  unsigned pkt_timeout_ms = 200;
  // 8822B, continuous, la.igi >= 0: the stream follows this IGI while it runs, no restart (FINDINGS
  // "Gain changes while streaming"). Stream8822c ignores it.
  const std::atomic<int> *live_igi = nullptr;
  std::atomic<unsigned> *gain_retries = nullptr; // counts live-gain transfers the chip refused (each sent again)
  // 8822B: bulk-IN is drained this long after the transfers are posted, before the CPU starts. 30 ms
  // after a bring-up or a re-open; the Receiver uses 10 after a fault (kFaultDrainMs, measured); a sweep
  // step after a clean one needs 2 (MEASURED, branch
  // fast-retune-probe, PR #37: 1000 steps at 40 MS/s with FastRetune and no gap, 0 faults, no stray or
  // stale banks). Stream8822c keeps 30.
  unsigned drain_ms = 30;
  // Drop a bank the host collected too late, instead of ending the run (which costs a restart, ~100 ms
  // without samples). Such a bank went out after the ADC was back in it ("deadline"), or the ADC overwrote a
  // part's descriptor before it went out, or the chip sent its trailer a part early ("framing"): its samples
  // are partly newer than the rest, and the stream is still in step after it (the trailer's seq checks).
  // Within the first kStartGraceBanks banks of a run always (behind a USB hub the first bank goes out late),
  // later unless more than a kDropShare-th of the last kDropWindowS's banks would then be dropped (a pause of up
  // to ~125 ms passes at any rate; a host that keeps falling behind still ends the run, as before). The banks after a drop keep their numbers (BankInfo::seq steps over it). Off: any such
  // bank ends the run (probes, and recordings, which must have no gap).
  bool drop_late = false; // (8822B; Stream8822c ignores it)
  // Called on the stream thread for each bank dropped, as it happens (StreamStats only comes back when the
  // run ends, and a run that drops a bank now and then may not end). seq: the bank's number; why: its fault.
  std::function<void(uint32_t seq, const std::string &why)> on_drop;
  // The on-chip program skips a bank that would start more than this many us after it is due: it could not
  // go out whole before the ADC is back at its start, and shipping it would leave the next ones late too (a
  // pause then costs ~5x its overrun at 40 MS/s: the link has ~20 % headroom). The next bank goes on time;
  // the skipped ones are dropped banks (on_drop, StreamStats::skipped) and count towards drop_late's limit.
  // About period - guard - the link's shipping time (set by the Receiver). 0: never; never in gapped mode, and
  // only with drop_late.
  double skip_late_us = 0;
  // 8822B: the onboard program switches the RX DMA enables off and on when the C2H engine has not taken a
  // request after this many us, which frees the RX-DMA stall inside the bank instead of a restart (SEND in
  // stream8822b.S; counted in StreamStats::rx_pulses). 0: it waits for ever. USB 3 only: a 16 KiB packet takes
  // ~350 us at high speed. The Receiver sets 100 once a run has met the stall (StreamStats::stalls).
  // Stream8822c ignores it.
  unsigned rxdma_pulse_us = 0;
  // Experiments only (fast-retune-probe, src/wsdr_hop.cpp); both off by default.
  Marks *marks = nullptr;         // 8822B: timestamps of the start and stop phases
  std::vector<uint32_t> tab_words; // 8822B: written after the live-gain table; while the stream runs register
                                   // kTabWordsReg + 4 k reads word k (the "table read, write, read back" method
                                   // for 32-bit writes)
};

constexpr uint16_t kTabWordsReg = 0x8900;
constexpr size_t kTabWordsMax = (0x9000 - kTabWordsReg) / 4;

struct BankInfo {
  uint32_t seq = 0;
  int bank = 0;            // 0 / 1 (seq & 1)
  double late_us = 0;      // shipping start - bank due time
  double ship_us = 0;      // data packets, start to end
  double end_us = 0;       // end - due time; past period - guard the bank two later may come stale (below)
  bool stale = false;      // live: a stale descriptor survived (bank not rewritten by the ADC)
  bool pattern_bad = false; // synthetic: payload differs from the fill pattern
  int igi = -1;            // fixed gain the bank was captured at, both paths (-1: chip AGC, or a live
                           // gain change may be part-way through the bank)
};

struct StreamStats {
  uint64_t banks = 0;
  unsigned strays = 0;     // packets skipped: non-C2H (MAC RX frames), and with drop_late pieces of cut packets
  unsigned stale = 0;
  unsigned pattern_bad = 0;
  unsigned start_retries = 0; // starts repeated because the first packet never came (issue #2)
  unsigned depth = 0;      // bulk-IN transfers posted: below StreamCfg::depth when usbfs memory ran short
  unsigned drops = 0;      // banks dropped instead of ending the run (StreamCfg::drop_late), skipped ones included
  unsigned skipped = 0;    // banks the on-chip program skipped (StreamCfg::skip_late_us)
  unsigned stalls = 0;     // timeouts with the C2H request still pending in 0x294: the RX-DMA stall
  unsigned rx_pulses = 0;  // RX DMA pulses the onboard program gave (StreamCfg::rxdma_pulse_us), as of the last trailer
  unsigned mended = 0;     // packets that came with their start twice after such a pulse, put back together
  double late_max_us = 0, ship_max_us = 0, end_max_us = 0;
  double wall_s = 0;
  std::string error;       // empty unless the stream stopped on a fault
};

// What the on-chip program writes behind the trailer's prefix (stream8822b.S, "Trailer payload"). Times are
// 5 x REG 0x568, fifths of a us. The layout is fpvDROID's (Play RX's fork).
struct TrailerStamps {
  uint32_t seq;         // the bank's number in the run
  uint32_t target5;     // when it was due
  uint32_t start5;      // when its first data packet started
  uint32_t end5;        // when its last one had gone
  uint32_t pulses;      // RX DMA pulses given so far this run (StreamCfg::rxdma_pulse_us)
  uint32_t taken5[4];   // when each data packet had been taken (packet k + 1 starts then)
  uint32_t skipped;     // +36: banks skipped so far this run (StreamCfg::skip_late_us)
};
static_assert(sizeof(TrailerStamps) == 40, "the trailer carries ten words");

class Stream8822b {
public:
  static constexpr size_t kBankBytes = 0x10000;
  static constexpr size_t kBankSamples = kBankBytes / 8;
  static constexpr size_t kPrefix = 128;
  static constexpr size_t kChunk = 16352;
  static constexpr size_t kTrailerPayload = kPrefix + sizeof(TrailerStamps);
  // StreamCfg::drop_late: the first banks of a run are always dropped when late; after them, a drop that would
  // make more than a kDropShare-th of the banks of the last kDropWindowS (64 banks at least) dropped ends the run.
  // In time, not banks: a bank is 205 us at 40 MS/s and 3.3 ms at 2.5 MS/s.
  static constexpr uint32_t kStartGraceBanks = 4, kDropShare = 4;
  static constexpr double kDropWindowS = 0.5;
  static constexpr unsigned kMaxStrays = 256; // drop_late: skipped transfers (MAC RX frames, pieces) in one bank: more end the run

  Stream8822b(Session &s, const StreamCfg &c) : _s(s), _c(c) {}
  double fs() const { return 80e6 / (1u << (_c.la.rate_sel + _c.clk_shift)); }
  double period_us() const { return kBankSamples / fs() * 1e6; }
  // Streams until on_bank returns false, stop is set, or a fault. bank points at kBankBytes bytes
  // (kBankSamples little-endian u64 LA words). Restores every register it touched.
  StreamStats run(const std::function<bool(const uint8_t *bank, const BankInfo &)> &on_bank,
                  const std::atomic<bool> *stop = nullptr);

private:
  Session &_s;
  StreamCfg _c;
};

// 8822B LA dma_type with both RX paths in one word: path A I/Q [11:0]/[23:12], path B [35:24]/[47:36],
// post-DFIR at every rate; B leads A by ~146 ns (FINDINGS "8822B dual-path tap"). dma_type 0 is A alone.
constexpr int kDmaBothPaths8822b = 4;

// LA word -> 12-bit I / Q (path A layout, dma_type 0/1).
inline int la_i(uint64_t w) { return static_cast<int>(static_cast<int32_t>(static_cast<uint32_t>(w & 0xFFF) << 20) >> 20); }
inline int la_q(uint64_t w) { return static_cast<int>(static_cast<int32_t>(static_cast<uint32_t>((w >> 12) & 0xFFF) << 20) >> 20); }

} // namespace wsdr
