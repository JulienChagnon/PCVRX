// SPDX-License-Identifier: GPL-2.0-only
#include "stream88xx.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <optional>
#include <span>
#include <stdexcept>

#include "bulkin88xx.h"
#include "c2h88xx.h"
#include "cpu88xx.h"
#include "stream8822b.h"

namespace wsdr {

namespace {
using clk = std::chrono::steady_clock;

constexpr uint32_t kStateOff = 0x1000;  // DMEM offset of the program's state block
constexpr uint32_t kRecOff = 0x1100;    // bank records (0x40 apart)
constexpr uint32_t kMagic = 0x57535431u;
constexpr uint32_t kTrailerOcp = 0x18701000u; // RX SRAM; C2H address 0x1000
// Live gain: byte i = i, in the trailer's page past the trailer. start() leaves the packet-buffer debug
// window on this page, so register kIgiTabReg + v reads v while the stream runs.
constexpr uint32_t kIgiTabOcp = kTrailerOcp + 0x800;
constexpr uint16_t kIgiTabReg = 0x8800;
constexpr uint32_t kBankCpu[2] = {0xB87A0000u, 0xB87B0000u};
constexpr uint32_t kBankC2h[2] = {0x16000u, 0x06000u}; // TXFF 0x20000 / 0x30000 aliases
constexpr uint8_t kSentinel[8] = {0xE1, 0xF1, 0x47, 0x5E, 0xA5, 0xA5, 0xA5, 0xA5}; // stream8822b.S

constexpr unsigned kStartRetries = 2;

size_t chunk_off(int k) { return Stream8822b::kPrefix + static_cast<size_t>(k) * Stream8822b::kChunk; }

void desc(uint8_t *d, size_t payload) {
  std::memset(d, 0, 24);
  d[0] = static_cast<uint8_t>(payload & 0xFF);
  d[1] = static_cast<uint8_t>((payload >> 8) & 0x3F);
  d[3] = 0x80;  // OWN
  d[11] = 0x10; // C2H
}

std::string hex12(const uint8_t *p) {
  char b[40];
  for (int i = 0; i < 12; i++)
    std::snprintf(b + 3 * i, 4, "%02x%s", p[i], i < 11 ? "." : "");
  return b;
}

uint8_t fill(int bank, size_t i) { // synthetic pattern
  uint32_t x = static_cast<uint32_t>(i) * 0x9E3779B1u ^ (bank ? 0x5bd1e995u : 0x1b873593u);
  x ^= x >> 15;
  x *= 0x2c1b3c6du;
  return static_cast<uint8_t>(x >> 24);
}

// Where the CPU program got to, for a missed first packet: its DMEM state block (magic, seq, state,
// t_arm), the chip clock, the C2H trigger and the LA engine.
std::string chip_state(Reg &r, Cpu8822b &cpu) {
  try {
    const uint32_t now = r.r32(0x0568);
    uint32_t s[5];
    cpu.dmem_read(kStateOff, s, sizeof s);
    char b[160];
    std::snprintf(b, sizeof b, "; magic %08x seq %u state %u t_arm %u now %u r294 %08x r7c0 %08x", s[0], s[1],
                  s[2], s[4], now, r.r32(0x0294), r.r32(0x07C0));
    return b;
  } catch (const std::exception &e) {
    return std::string("; state unreadable: ") + e.what();
  }
}

} // namespace

StreamStats Stream8822b::run(const std::function<bool(const uint8_t *, const BankInfo &)> &on_bank,
                             const std::atomic<bool> *stop) {
  StreamStats st;
  if (_c.gapped && _c.synthetic) {
    st.error = "gapped mode needs live data";
    return st;
  }
  Reg &r = _s.reg();
  std::optional<C2hRxPath> rx; // its constructor reads registers: built inside the try (unplug -> error)
  La8822b la(r);
  Cpu8822b cpu(r);
  InOrderReader rd(_s.handle(), _s.context(), _c.depth);
  const uint32_t period5 = 512u << _c.la.rate_sel;
  const int32_t guard5 = _c.guard_us * 5;

  uint8_t data_desc[24], trl_desc[24];
  desc(data_desc, kChunk);
  desc(trl_desc, kTrailerPayload);
  std::vector<uint8_t> bank(kBankBytes);
  bool seen[2] = {false, false};
  const auto t0 = clk::now();
  // Live gain. While the streamer runs the chip executes most register writes with the data of the last
  // control-IN transfer instead of the data sent (MEASURED: a blind write landed about 1 time in 5), so a
  // write is preceded by a read of the wanted byte from the table (it lands as that byte either way) and
  // followed by a read-back. One transfer per bank: five in one bank made a bank miss its deadline
  // (MEASURED, 1 change in 27). With both paths' bytes alike (bit 7 kept per register) one table read
  // serves both writes, as a control-OUT leaves the last IN data alone, so path B follows path A one
  // bank later instead of three.
  struct {
    uint16_t reg;
    uint8_t keep; // bit 7 of the byte, not IGI
  } igi_reg[2] = {{0x0C50, 0}, {0x0E50, 0}};
  enum class Op : uint8_t { Tab, Write, Check };
  struct Step {
    Op op;
    uint8_t reg; // igi_reg index
  };
  static constexpr Step kBoth[] = {{Op::Tab, 0}, {Op::Write, 0}, {Op::Write, 1}, {Op::Check, 0}, {Op::Check, 1}};
  static constexpr Step kEach[] = {{Op::Tab, 0}, {Op::Write, 0}, {Op::Check, 0},
                                   {Op::Tab, 1}, {Op::Write, 1}, {Op::Check, 1}};
  const bool live = _c.live_igi && _c.la.igi >= 0 && !_c.gapped && !_c.synthetic;
  std::span<const Step> prog = kBoth;
  int live_ph = -1, live_want = 0, live_applied = 0, live_fails = 0;
  // Which banks have the new gain. A write lands while the chip captures a bank past the one just
  // delivered: the next, or later by the banks already shipped and waiting in the ring (5 transfers
  // each), plus one shipping and one capturing. Banks from the first write up to that bound for the
  // last write may be mixed (BankInfo::igi -1).
  bool mixed = false;
  uint64_t write_bound = 0; // first bank captured after the latest write
  const auto live_gain = [&](uint64_t seq) {
    if (live_ph < 0) {
      const int w = _c.live_igi->load(std::memory_order_relaxed) & 0x7F;
      if (w == live_applied)
        return;
      live_want = w;
      live_ph = live_fails = 0;
    }
    const Step &op = prog[live_ph];
    const auto &g = igi_reg[op.reg];
    const uint8_t v = static_cast<uint8_t>(live_want | g.keep);
    switch (op.op) {
    case Op::Tab:
      r.r8(static_cast<uint16_t>(kIgiTabReg + v));
      live_ph++;
      break;
    case Op::Write:
      r.w8(g.reg, v);
      mixed = true;
      write_bound = seq + rd.ready() / 5 + 3;
      live_ph++;
      break;
    case Op::Check:
      if (r.r8(g.reg) == v) {
        if (++live_ph == static_cast<int>(prog.size())) {
          live_applied = live_want;
          live_ph = -1;
        }
        break;
      }
      if (++live_fails > 16)
        throw std::runtime_error("live gain: the IGI write does not hold"); // a restart sets it (la.igi)
      while (prog[live_ph].op != Op::Tab) // again from this register's table read
        live_ph--;
    }
  };
  // The gain of a bank just delivered, before live_gain() acts on it.
  const auto bank_gain = [&](uint64_t seq) {
    if (mixed && live_ph < 0 && seq >= write_bound)
      mixed = false;
    return mixed ? -1 : live_applied;
  };
  // The whole start sequence; repeatable (load() halts and platform-resets the CPU first).
  const auto start = [&](bool rxdma_cycle = false) {
    cpu.load(stream8822b_bin, stream8822b_bin_len);
    // MEASURED (2026-11-30, USB 3, ~1 per 25-90 s at any rate): the MAC RX DMA can wedge mid-transfer;
    // bulk-IN then gets nothing, and a CPU reload does not bring it back (a re-open did). Cycling
    // RXDMA_EN (REG_CR bit 3) with the CPU halted does: 6 of 6 (`wsdr_probe stallfix`); HCI_RXDMA_EN
    // (bit 1) or clearing the C2H request (0x294) did not. Only on a start retry (a wedged chip's
    // starts all miss the first packet): cycled on every start, 23-30 of 200 sweep starts needed a
    // retry against 0 of 200 without.
    if (rxdma_cycle) {
      const uint8_t cr = r.r8(0x0100);
      r.w8(0x0100, static_cast<uint8_t>(cr & ~0x08));
      r.w8(0x0100, cr);
    }
    rx->apply(true); // MAC RX on, no frames accepted: the LA writer needs it
    la.configure(_c.la);
    for (auto &g : igi_reg)
      g.keep = r.r8(g.reg) & 0x80;
    prog = igi_reg[0].keep == igi_reg[1].keep ? std::span<const Step>(kBoth) : std::span<const Step>(kEach);
    live_ph = -1;
    live_applied = _c.la.igi;
    mixed = false;
    if (_c.synthetic) {
      std::vector<uint8_t> pat(kBankBytes);
      for (int b = 0; b < 2; b++) {
        for (size_t i = 0; i < kBankBytes; i++)
          pat[i] = fill(b, i);
        r.sram_write(La8822b::kRingOcp + static_cast<uint32_t>(b) * kBankBytes, pat.data(), pat.size());
      }
    }
    uint8_t trl[24 + kTrailerPayload] = {};
    std::memcpy(trl, trl_desc, 24);
    r.sram_write(kTrailerOcp, trl, sizeof trl);

    uint32_t state[10] = {0, 0, 0, 0, 0, _c.synthetic ? 0u : 1u, period5, static_cast<uint32_t>(guard5), 0,
                          _c.gapped ? 1u : 0u};
    std::memcpy(&state[8], data_desc, 4);
    cpu.dmem_write(kStateOff, state, sizeof state);
    uint32_t rec[2][16] = {};
    for (int b = 0; b < 2; b++) {
      rec[b][0] = kBankCpu[b];
      for (int k = 0; k < 4; k++) {
        const uint32_t d = static_cast<uint32_t>(chunk_off(k) - 24);
        rec[b][1 + 2 * k] = kBankCpu[b] + d;
        rec[b][2 + 2 * k] = c2h_request(kBankC2h[b] + d);
      }
    }
    cpu.dmem_write(kRecOff, rec, sizeof rec);
    { // the last SRAM access before the CPU starts: it leaves the debug window on the table's page
      uint8_t tab[256];
      for (int i = 0; i < 256; i++)
        tab[i] = static_cast<uint8_t>(i);
      r.sram_write(kIgiTabOcp, tab, sizeof tab);
    }

    rd.start();
    st.depth = static_cast<unsigned>(rd.depth());
    rd.drain(30);
    cpu.start();
    // Now and then (~1 start in 30, issue #2) the CPU stalls at its first MAC-register access (the LA
    // arm) until the host itself reads the MAC block; a read of 0x0003 or 0x0080 does not release it.
    // MEASURED: a stalled CPU armed exactly at the host's next 0x0568 read, ~20 ms later; polling
    // 0x7C0 from here on, 0 stalls in ~3000 starts against 47 in 1088 without (armed by the 1st read
    // in 97 %, else the 2nd).
    // Bounded: a synthetic run never arms, and in gapped mode the CPU may stop the LA again.
    const auto p0 = clk::now();
    while (r.r8(0x07C0) != 0xCB && clk::now() - p0 < std::chrono::milliseconds(1)) {
    }
  };
  // rd.next in slices of at most 20 ms, so that a stop request ends a long wait early.
  const auto next = [&](InOrderReader::Done &d, unsigned ms) {
    for (unsigned waited = 0;; waited += 20) {
      if (rd.next(d, std::min(20u, ms - waited)))
        return true;
      if (waited + 20 >= ms || (stop && *stop))
        return false;
    }
  };
  // The first bank is due one period + guard after the start. If it does not come within a few
  // periods, start again (a stalled start used to cost the 200 ms pkt_timeout_ms and a Receiver
  // restart); the last attempt waits the full pkt_timeout_ms before calling it a fault.
  const unsigned first_ms =
      std::max(20u, static_cast<unsigned>((4 * period_us() + std::max(_c.guard_us, 0)) / 1000));
  try {
    rx.emplace(r);
    la.snapshot(); // before cpu.load(): its SRAM writes move the debug window (0x0106 / 0x0140)
    start();

    const double budget5 = static_cast<double>(period5) - guard5;
    for (uint32_t seq = 0;; seq++) {
      if (stop && *stop)
        break;
      const int b = _c.gapped ? 0 : static_cast<int>(seq & 1);
      int part = 0;
      BankInfo bi;
      bi.seq = seq;
      bi.bank = b;
      bool stopped = false;
      while (part < 5) {
        InOrderReader::Done d;
        const bool first = seq == 0 && part == 0;
        const bool retry = first && st.start_retries < kStartRetries;
        if (!next(d, retry ? first_ms : _c.pkt_timeout_ms)) {
          if (stop && *stop) {
            stopped = true;
            break;
          }
          const std::string why = first ? chip_state(r, cpu) : ""; // mid-stream the chip may not answer
          if (retry) {
            std::fprintf(stderr, "stream: no first packet in %u ms, starting again%s\n", first_ms, why.c_str());
            st.start_retries++;
            cpu.halt();
            rd.stop();
            start(true);
            continue;
          }
          throw std::runtime_error("no packet within timeout (bank " + std::to_string(seq) + " part " +
                                   std::to_string(part) + ")" + why);
        }
        if (d.status != LIBUSB_TRANSFER_COMPLETED)
          throw std::runtime_error("bulk-IN status " + std::to_string(d.status));
        const bool c2h = d.len >= 24 && (d.data[11] & 0x10);
        if (!c2h) {
          if (st.strays < 8) {
            std::fprintf(stderr, "stream: stray bank %u part %d len %d:", seq, part, d.len);
            for (int i = 0; i < std::min(d.len, 24); i++)
              std::fprintf(stderr, " %02x", d.data[i]);
            std::fprintf(stderr, "\n");
          }
          st.strays++;
          rd.release();
          continue;
        }
        const bool trailer = part == 4;
        const uint8_t *want = trailer ? trl_desc : data_desc;
        const size_t want_len = 24 + (trailer ? kTrailerPayload : kChunk);
        if (static_cast<size_t>(d.len) != want_len || std::memcmp(d.data, want, 12) != 0)
          throw std::runtime_error("framing: bank " + std::to_string(seq) + " part " + std::to_string(part) +
                                   " len " + std::to_string(d.len) + " desc " + hex12(d.data));
        if (!trailer) {
          std::memcpy(bank.data() + chunk_off(part), d.data + 24, kChunk);
        } else {
          std::memcpy(bank.data(), d.data + 24, kPrefix);
          uint32_t stamp[4];
          std::memcpy(stamp, d.data + 24 + kPrefix, sizeof stamp);
          if (stamp[0] != seq)
            throw std::runtime_error("trailer seq " + std::to_string(stamp[0]) + " != " + std::to_string(seq));
          bi.late_us = static_cast<int32_t>(stamp[2] - stamp[1]) / 5.0;
          bi.ship_us = static_cast<int32_t>(stamp[3] - stamp[2]) / 5.0;
          bi.end_us = static_cast<int32_t>(stamp[3] - stamp[1]) / 5.0;
          if (!_c.gapped && bi.end_us * 5 > budget5) // gapped: the LA is stopped while a bank ships
            throw std::runtime_error("deadline: bank " + std::to_string(seq) + " ended " +
                                     std::to_string(bi.end_us) + " us after due");
        }
        rd.release();
        part++;
      }
      if (stopped)
        break;
      // CPU-written windows: descriptors ([104,128) and the 24 bytes before chunks 1..3) and the
      // sentinel in the last sample. In live data the ADC must have overwritten all of them.
      uint8_t *tail = bank.data() + kBankBytes - 8;
      if (_c.synthetic) {
        for (size_t i = 0; i < kBankBytes - 8 && !bi.pattern_bad; i++) {
          bool win = false;
          for (int k = 0; k < 4; k++)
            win |= i >= chunk_off(k) - 24 && i < chunk_off(k);
          bi.pattern_bad = !win && bank[i] != fill(b, i);
        }
      } else if (seen[b]) {
        for (int k = 0; k < 4; k++)
          bi.stale |= std::memcmp(bank.data() + chunk_off(k) - 24, data_desc, 12) == 0;
        bi.stale |= std::memcmp(tail, kSentinel, 8) == 0;
      }
      seen[b] = true;
      st.banks++;
      st.stale += bi.stale;
      st.pattern_bad += bi.pattern_bad;
      st.late_max_us = std::max(st.late_max_us, bi.late_us);
      st.ship_max_us = std::max(st.ship_max_us, bi.ship_us);
      st.end_max_us = std::max(st.end_max_us, bi.end_us);
      bi.igi = bank_gain(seq);
      if (live)
        live_gain(seq);
      if (!on_bank(bank.data(), bi))
        break;
    }
  } catch (const std::exception &e) {
    st.error = e.what();
  }
  st.wall_s = std::chrono::duration<double>(clk::now() - t0).count();
  try {
    cpu.halt();
  } catch (...) {
  }
  rd.stop();
  la.restore();
  if (rx)
    rx->restore();
  return st;
}

} // namespace wsdr
