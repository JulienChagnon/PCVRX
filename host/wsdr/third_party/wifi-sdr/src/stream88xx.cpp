// SPDX-License-Identifier: GPL-2.0-only
#include "stream88xx.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <optional>
#include <span>
#include <stdexcept>
#include <thread>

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
constexpr int32_t kPartMargin5 = 100; // a data packet's deadline (late_part in run()): 20 us to spare
constexpr int kFull = 16384; // a whole bulk-IN transfer (the size run() gives its InOrderReader)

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

// The same at a stall mid-stream, from registers alone: cpu.dmem_read moves the SRAM window with host register
// writes, which while the CPU runs may take the data of the last control-IN transfer instead (live gain, below).
std::string reg_state(Reg &r) {
  try {
    char b[96];
    std::snprintf(b, sizeof b, "; now %u r294 %08x r7c0 %08x", r.r32(0x0568), r.r32(0x0294), r.r32(0x07C0));
    return b;
  } catch (const std::exception &e) {
    return std::string("; state unreadable: ") + e.what();
  }
}

// The RX-DMA stall (FINDINGS): no packet for a whole timeout, yet the request last written to 0x294 is still
// pending (BIT16), where a working engine takes one in ~40 us. Read twice, apart.
bool c2h_pending(Reg &r) {
  try {
    if (!(r.r32(0x0294) & 0x10000u))
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return (r.r32(0x0294) & 0x10000u) != 0;
  } catch (...) {
    return false; // the chip does not answer: not this (an unplug, which the Receiver reports as Lost)
  }
}

// A packet the onboard program freed with an RX DMA pulse (SEND in stream8822b.S) comes with K bytes before it,
// K a multiple of the 1024-byte USB packet: what had left the chip by then, the packet's own start. The transfer
// then fills up (16384 bytes, the packet's descriptor at K) and the rest of the packet comes as one of K - 8 bytes.
// MEASURED (fpvDROID, Pixel 8 Pro at 20 MS/s): K is 8192 for a stalled packet (97 % of the stalls are at a bank's
// first packet), and 5120..14336 where the pulse came on a packet that was only slow; in every case recorded the
// bytes before K were the packet's own start. K = 15360 is also what a packet the chip cut short of its last 1016
// bytes looks like, with no pulse: then the bytes before K are another packet's, and the check below refuses it.
// two: the full transfer with the rest (len2 bytes) right after it; desc12: the data descriptor's first 12 bytes.
// Returns K (the packet starts at two + K), or 0: not such a packet.
int pulsed_packet_at(const uint8_t *two, int len2, const uint8_t *desc12) {
  const int k = len2 + 8;
  if (k < 1024 || k > kFull - 1024 || k % 1024 != 0 || std::memcmp(two + k, desc12, 12) != 0)
    return 0;
  if (std::memcmp(two, two + k, static_cast<size_t>(std::min(k, kFull - k))) != 0)
    return 0; // the bytes before K are not this packet's start (at 15360: the packet before, cut short)
  return k;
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
  LaRingCfg la_cfg = _c.la;
  la_cfg.filter_rx = false; // rx->apply(true) sets the same MAC RX path just before each configure()
  Cpu8822b cpu(r);
  InOrderReader rd(_s.handle(), _s.context(), _c.depth, kFull); // (pulsed_packet_at: a transfer fills at kFull)
  const uint32_t period5 = 512u << (_c.la.rate_sel + _c.clk_shift);
  const int32_t guard5 = _c.guard_us * 5;
  // StreamCfg::skip_late_us in fifths (never in gapped mode, where every round starts afresh)
  // (only with drop_late: a skipped bank is a dropped one to the stream)
  const uint32_t skip5 = _c.drop_late && _c.skip_late_us > 0 && !_c.gapped && !_c.synthetic
                             ? static_cast<uint32_t>(std::max(1.0, _c.skip_late_us * 5))
                             : 0;

  uint8_t data_desc[24], trl_desc[24];
  desc(data_desc, kChunk);
  desc(trl_desc, kTrailerPayload);
  std::vector<uint8_t> bank(kBankBytes);
  std::vector<uint8_t> mend(2 * kFull); // a packet freed by an RX DMA pulse, as it came (pulsed_packet_at)
  bool seen[2] = {false, false};
  const auto t0 = clk::now();
  Marks *mk = _c.marks;
  const auto mark = [&](Marks::tp Marks::*m) {
    if (mk)
      mk->*m = clk::now();
  };
  mark(&Marks::entered);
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
    // Again from this register's table read: its write needs the table byte as the last control-IN data.
    const auto again = [&] {
      while (prog[live_ph].op != Op::Tab)
        live_ph--;
    };
    try {
      switch (op.op) {
      case Op::Tab:
        r.r8(static_cast<uint16_t>(kIgiTabReg + v));
        live_ph++;
        break;
      case Op::Write:
        mixed = true; // (before the write: a refused one may still have landed)
        write_bound = seq + rd.ready() / 5 + 3;
        r.w8(g.reg, v);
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
        again();
      }
    } catch (const UsbError &e) {
      if (e.code != LIBUSB_ERROR_PIPE) // (a timeout blocks for a second: that is no refusal, the run ends)
        throw;
      // MEASURED elsewhere (gilankpam/wifi-sdr 6b70d22, Quest 3S, USB 3, 40 MS/s: ~1 in 4-6 min): the chip now
      // and then refuses one of these EP0 transfers (LIBUSB_ERROR_PIPE) while bulk-IN goes on. Ending the run
      // for it cost a restart; the same step goes again with the next bank, within the same 16 tries. (An
      // adapter that is gone fails them all, and bulk-IN with them.) Only a refusal: anything else ends the run.
      if (++live_fails > 16)
        throw;
      if (_c.gain_retries)
        _c.gain_retries->fetch_add(1, std::memory_order_relaxed);
      again();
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
    mark(&Marks::loaded);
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
    la.configure(la_cfg);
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

    // +0x28 the RX DMA pulse limit (us), +0x2C its clock, +0x30 the pulses given, +0x34 skip5, +0x38 the banks skipped
    uint32_t state[15] = {0, 0, 0, 0, 0, _c.synthetic ? 0u : 1u, period5, static_cast<uint32_t>(guard5), 0,
                          _c.gapped ? 1u : 0u, _c.rxdma_pulse_us, 0, 0, skip5, 0};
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
      if (!_c.tab_words.empty()) { // (same page, before the table: the table stays the last access)
        if (_c.tab_words.size() > kTabWordsMax)
          throw std::invalid_argument("tab_words: too many");
        r.sram_write(kIgiTabOcp + (kTabWordsReg - kIgiTabReg), _c.tab_words.data(), _c.tab_words.size() * 4);
      }
      r.sram_write(kIgiTabOcp, tab, sizeof tab);
    }
    mark(&Marks::configured);

    rd.start();
    st.depth = static_cast<unsigned>(rd.depth());
    rd.drain(_c.drain_ms);
    mark(&Marks::posted);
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
    mark(&Marks::armed);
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

    // When the ADC is back at byte `at` of a bank, in fifths of a us after the bank is due.
    const auto adc_back5 = [&](size_t at) {
      return static_cast<double>(period5) - guard5 + static_cast<double>(at) * period5 / kBankBytes;
    };
    // The first data packet that was late (-1: none): the ADC was back at its start before it started, or at
    // its end before it had gone, less kPartMargin5. Ahead of the ADC at both ends, it was ahead throughout. (Not
    // "the bank ended after the ADC was back at its start": by then those bytes have long gone, and a host that
    // ships a little slower, fpvDROID's LG G7+, lost 14 % of its banks to that at 40 MS/s.)
    const auto late_part = [&](const TrailerStamps &ts) {
      for (int k = 0; k < 4; k++) {
        const auto from = static_cast<int32_t>((k ? ts.taken5[k - 1] : ts.start5) - ts.target5);
        const auto to = static_cast<int32_t>(ts.taken5[k] - ts.target5);
        if (from > adc_back5(chunk_off(k) - 24) - kPartMargin5 || to > adc_back5(chunk_off(k) + kChunk) - kPartMargin5)
          return k;
      }
      return -1;
    };
    // StreamCfg::drop_late: whether bank seq may be dropped. After the first banks, not when more than a
    // kDropShare-th of the banks of the last kDropWindowS (64 banks at least) would then be dropped.
    const uint32_t window = std::max<uint32_t>(64, static_cast<uint32_t>(kDropWindowS * 1e6 / period_us()));
    std::deque<uint32_t> recent; // the banks dropped within the window
    const auto may_drop = [&](uint32_t seq) {
      if (!_c.drop_late)
        return false;
      if (seq < kStartGraceBanks)
        return true;
      while (!recent.empty() && seq - recent.front() >= window)
        recent.pop_front();
      if ((recent.size() + 1) * kDropShare > window)
        return false;
      recent.push_back(seq);
      return true;
    };
    const auto count_drop = [&](uint32_t seq, const std::string &why) {
      st.drops++;
      if (st.drops <= 4 || st.drops % 100 == 0)
        std::fprintf(stderr, "stream: bank %u dropped (%u this run): %s\n", seq, st.drops, why.c_str());
      if (_c.on_drop)
        _c.on_drop(seq, why);
    };
    for (uint32_t seq = 0;; seq++) {
      if (stop && *stop)
        break;
      int b = _c.gapped ? 0 : static_cast<int>(seq & 1);
      int part = 0;
      BankInfo bi;
      bi.seq = seq;
      bi.bank = b;
      bool stopped = false;
      std::string drop_why; // set: this bank is dropped once its packets are in (StreamCfg::drop_late)
      unsigned strays_here = 0;
      // A fault the stream stays in step after: the bank is dropped if it may be, else the run ends with it.
      const auto overrun = [&](const std::string &why) {
        if (!drop_why.empty())
          return;
        if (!may_drop(seq))
          throw std::runtime_error(why);
        drop_why = why;
      };
      while (part < 5) {
        InOrderReader::Done d;
        const bool first = seq == 0 && part == 0;
        const bool retry = first && st.start_retries < kStartRetries;
        if (!next(d, retry ? first_ms : _c.pkt_timeout_ms)) {
          if (stop && *stop) {
            stopped = true;
            break;
          }
          // counted, so that the Receiver has the onboard program free the stall itself from the next run on
          // (StreamCfg::rxdma_pulse_us)
          const bool stalled = c2h_pending(r);
          st.stalls += stalled;
          // mid-stream the chip may not answer (unless it just did), and its DMEM is not read while the CPU runs
          const std::string why = first ? chip_state(r, cpu) : stalled ? reg_state(r) : "";
          if (retry) {
            std::fprintf(stderr, "stream: no first packet in %u ms%s, starting again%s\n", first_ms,
                         stalled ? " (RX-DMA stall)" : "", why.c_str());
            st.start_retries++;
            cpu.halt();
            rd.stop();
            start(true);
            continue;
          }
          throw std::runtime_error(std::string(stalled ? "RX-DMA stall: " : "") + "no packet within timeout (bank " +
                                   std::to_string(seq) + " part " + std::to_string(part) + ")" + why);
        }
        if (seq == 0 && part == 0)
          mark(&Marks::first_pkt);
        if (d.status != LIBUSB_TRANSFER_COMPLETED)
          throw std::runtime_error("bulk-IN status " + std::to_string(d.status));
        const uint8_t *pd = d.data; // the packet in hand: this transfer, or a pulse-freed one put back together
        int pl = d.len;
        const auto framing = [&] {
          return "framing: bank " + std::to_string(seq) + " part " + std::to_string(part) + " len " +
                 std::to_string(pl) + " desc " + hex12(pd);
        };
        // A packet freed by an RX DMA pulse, with its start twice: put back together before anything else
        // here, which would take its first transfer for a piece of a cut packet. (With the pulse off there are none.)
        if (_c.rxdma_pulse_us && part < 4 && d.len == kFull) {
          std::memcpy(mend.data(), d.data, kFull);
          rd.release();
          if (!next(d, _c.pkt_timeout_ms)) {
            if (stop && *stop) {
              stopped = true;
              break;
            }
            throw std::runtime_error("framing: bank " + std::to_string(seq) + " part " + std::to_string(part) +
                                     " len 16384 and no transfer after it");
          }
          if (d.status != LIBUSB_TRANSFER_COMPLETED)
            throw std::runtime_error("bulk-IN status " + std::to_string(d.status));
          const int k = d.len <= kFull ? pulsed_packet_at(mend.data(), d.len, data_desc) : 0;
          if (k) {
            std::memcpy(mend.data() + kFull, d.data, static_cast<size_t>(d.len));
            st.mended++;
            pd = mend.data() + k;
            pl = static_cast<int>(24 + kChunk);
          } else {
            // Not that: the 16384 bytes are a piece of a cut packet (pieces, below); the transfer after them is
            // looked at afresh.
            pd = mend.data();
            pl = kFull;
            const std::string why = framing() + " + " + std::to_string(d.len) + " (not a pulse-freed packet)";
            if (!_c.drop_late)
              throw std::runtime_error(why);
            overrun(why);
            st.strays++;
            if (++strays_here > kMaxStrays)
              throw std::runtime_error("framing: bank " + std::to_string(seq) + ": more than " +
                                       std::to_string(kMaxStrays) + " strays");
            pd = d.data;
            pl = d.len;
          }
        }
        const bool c2h = pl >= 24 && (pd[11] & 0x10);
        // With drop_late, a transfer of no length the stream sends is a piece of a packet that an overrun cut
        // or ran into the next (MEASURED, a sink stalled past the posted transfers: ~130-byte pieces, and
        // 16384-byte transfers). Skipped like a stray (half of such pieces already were: their bit 4 of byte 11
        // is clear), its bank comes a part short and is dropped; the trailer's seq still says whether the
        // stream is in step.
        const bool piece = c2h && _c.drop_late && static_cast<size_t>(pl) != 24 + kChunk &&
                           static_cast<size_t>(pl) != 24 + kTrailerPayload;
        if (!c2h || piece) {
          if (piece)
            overrun(framing() + " (a piece of a packet)");
          if (_c.drop_late && ++strays_here > kMaxStrays)
            throw std::runtime_error("framing: bank " + std::to_string(seq) + ": more than " +
                                     std::to_string(kMaxStrays) + " strays");
          if (st.strays < 8) {
            std::fprintf(stderr, "stream: stray bank %u part %d len %d:", seq, part, pl);
            for (int i = 0; i < std::min(pl, 24); i++)
              std::fprintf(stderr, " %02x", pd[i]);
            std::fprintf(stderr, "\n");
          }
          st.strays++;
          rd.release();
          continue;
        }
        bool trailer = part == 4;
        // The trailer a part early: an overrun made the chip end the bank short (the trailer still says
        // which bank it ends). The bank is incomplete.
        if (!trailer && static_cast<size_t>(pl) == 24 + kTrailerPayload && std::memcmp(pd, trl_desc, 12) == 0) {
          overrun(framing() + " (the trailer after " + std::to_string(part) + " of 4 data parts)");
          trailer = true;
        }
        // A data part where the trailer belongs: an overrun lost the trailer (and maybe more). Which bank and
        // part this is cannot be told, so data parts are skipped up to the next trailer, whose bank is dropped
        // too (below: the bank in hand is already dropped, so a seq jump drops up to the trailer's bank).
        if (trailer && _c.drop_late && static_cast<size_t>(pl) == 24 + kChunk) {
          overrun(framing() + " (a data part where the trailer belongs)");
          if (++strays_here > kMaxStrays)
            throw std::runtime_error("framing: bank " + std::to_string(seq) + ": no trailer in " +
                                     std::to_string(kMaxStrays) + " packets");
          rd.release();
          continue;
        }
        const uint8_t *want = trailer ? trl_desc : data_desc;
        const size_t want_len = 24 + (trailer ? kTrailerPayload : kChunk);
        if (static_cast<size_t>(pl) != want_len)
          throw std::runtime_error(framing());
        if (std::memcmp(pd, want, 12) != 0) {
          // A data part of the right length whose descriptor the ADC overwrote before it went out (an
          // overrun). The trailer's descriptor is not in the ring: a wrong one means the stream is out of step.
          if (trailer)
            throw std::runtime_error(framing());
          overrun(framing());
        }
        if (!trailer) {
          std::memcpy(bank.data() + chunk_off(part), pd + 24, kChunk);
        } else {
          std::memcpy(bank.data(), pd + 24, kPrefix);
          TrailerStamps ts;
          std::memcpy(&ts, pd + 24 + kPrefix, sizeof ts);
          if (ts.pulses != st.rx_pulses) { // the onboard program freed a stalled request (see TAKEN)
            if (ts.pulses <= 3 || ts.pulses % 200 == 0)
              std::fprintf(stderr, "stream: bank %u: the chip pulsed its RX DMA to free a stalled packet (%u this run, "
                                   "%u packets put back together)\n", ts.seq, ts.pulses, st.mended);
            st.rx_pulses = ts.pulses;
          }
          if (ts.seq != seq) {
            // A trailer from further on. The program skipped banks it would have started too late
            // (StreamCfg::skip_late_us) and counts them; an overrun can also lose whole packets, trailers
            // included (the chip's RX FIFO overflowed while the host was not reading). If the count explains
            // the whole jump and nothing was wrong with the bank in hand, this is the bank after the skipped
            // ones, whole and on time. Otherwise the packets read since the last trailer may be several banks'
            // and every bank up to this one is dropped. A jump back, or past the drop window, ends the run.
            const uint32_t jump = ts.seq - seq, chip = ts.skipped - st.skipped;
            if (!_c.drop_late || chip > jump || jump > window)
              throw std::runtime_error("trailer seq " + std::to_string(ts.seq) + " != " + std::to_string(seq));
            const bool whole = drop_why.empty() && chip == jump;
            for (uint32_t i = seq; i != ts.seq; i++) {
              const bool counted = i == seq && !drop_why.empty(); // (the bank in hand, already through may_drop)
              if (!counted && !may_drop(i))
                throw std::runtime_error("trailer seq " + std::to_string(ts.seq) + " != " + std::to_string(seq) +
                                         ": too many banks dropped");
              count_drop(i, counted ? drop_why : whole ? "skipped by the chip (it would have started too late)"
                                                       : "lost in an overrun");
            }
            if (chip && (st.skipped < 8 || (st.skipped + chip) / 500 != st.skipped / 500))
              std::fprintf(stderr, "stream: the chip skipped %u bank(s) before bank %u, too late for them (%u this run)\n",
                           chip, ts.seq, st.skipped + chip);
            st.skipped = ts.skipped;
            seq = ts.seq;
            b = static_cast<int>(seq & 1);
            bi.seq = seq;
            bi.bank = b;
            drop_why.clear();
            if (!whole)
              overrun("bank " + std::to_string(seq) + ": after lost banks (its packets may be another bank's)");
          } else if (ts.skipped != st.skipped) {
            // The count moved with no seq jump: banks were skipped and as many lost; what was read is not
            // this bank alone
            st.skipped = ts.skipped;
            overrun("bank " + std::to_string(seq) + ": the chip's skip count moved without a seq jump");
          }
          bi.late_us = static_cast<int32_t>(ts.start5 - ts.target5) / 5.0;
          bi.ship_us = static_cast<int32_t>(ts.end5 - ts.start5) / 5.0;
          bi.end_us = static_cast<int32_t>(ts.end5 - ts.target5) / 5.0;
          if (const int k = _c.gapped ? -1 : late_part(ts); k >= 0) // gapped: the LA is stopped while a bank ships
            overrun("deadline: bank " + std::to_string(seq) + " part " + std::to_string(k) + " late, ended " +
                    std::to_string(bi.end_us) + " us after due");
        }
        rd.release();
        part = trailer ? 5 : part + 1;
      }
      if (stopped)
        break;
      if (!drop_why.empty()) {
        seen[b] = true; // (the CPU shipped it: its descriptors and sentinel are in the ring as for any bank)
        count_drop(seq, drop_why);
        continue;
      }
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
  mark(&Marks::stopping);
  try {
    cpu.halt();
  } catch (...) {
  }
  mark(&Marks::halted);
  rd.stop();
  mark(&Marks::cancelled);
  la.restore();
  if (rx)
    rx->restore();
  mark(&Marks::restored);
  return st;
}

} // namespace wsdr
