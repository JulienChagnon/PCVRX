// SPDX-License-Identifier: GPL-2.0-only
#include "receiver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <tuple>

#include "ChannelFreq.h"
#include "stream88xx.h"
#include "stream_cu.h"

namespace wsdr {

using clk = std::chrono::steady_clock;

// How long the onboard program lets a C2H request stay pending before it frees the RX-DMA stall with an RX DMA
// pulse (StreamCfg::rxdma_pulse_us): the engine takes a 16 KiB packet in 38..49 us at USB 3.
constexpr unsigned kRxdmaPulseUs = 100;

double utc_now() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

const char *rx_state_name(RxState s) {
  switch (s) {
  case RxState::Closed: return "closed";
  case RxState::Opening: return "opening";
  case RxState::Starting: return "starting";
  case RxState::Streaming: return "streaming";
  case RxState::Lost: return "lost";
  case RxState::Error: return "error";
  }
  return "?";
}

// The RF is tuned to the centre channel. devourer takes the primary 20 MHz channel and where the
// centre sits from it (ChannelOffset): at 40 MHz 1 = +2 channels (+10 MHz) and 2 = -2; at 80 MHz
// 1..4 = +6/+2/-2/-6 (+30 MHz measured from primaries 1, 3, 36, 98, 100; wide-tap.md). Centres above
// the primary are used wherever the primary stays a channel; at the bottom of 2.4 GHz a wide span still
// centres on channel 1 (primary above it), so 40/80 MHz spans reach 2392/2372 MHz there, and 2504/2524
// MHz centred on channel 14. 5 GHz centres keep the primaries 16..233 (5080-6165 MHz).
int Receiver::channel_for(double freq, int width) {
  const double mhz = freq / 1e6;
  if (mhz < 3700) {
    const int g = std::clamp(static_cast<int>(std::lround((mhz - 2407) / 5)), 1, 13);
    return std::abs(mhz - 2484) < std::abs(mhz - devourer::chan_to_freq(g)) ? 14 : g;
  }
  const int lo = width == 80 ? 22 : width == 40 ? 18 : 16, hi = width == 80 ? 227 : width == 40 ? 231 : 233;
  return std::clamp(static_cast<int>(std::lround((mhz - 5000) / 5)), lo, hi);
}

// StreamCfg::guard_us of a continuous 8812BU run: 4 us at 40 MS/s, else 20. At 40 MS/s a 64 KiB bank ships in
// ~180 us of the 204.8 before the ADC is back at it, so 20 us left this host 4 us to spare and a host that
// ships ~19 us slower (fpvDROID's LG G7) a stale start in 46 % of the banks (1.9 % of the samples); 4 us left
// 0.04 % there, and here 0 stale banks in 293k at 20, 8 and 4 us alike (evidence/guard/). 2 us broke a run on
// a Pixel 8 Pro (fpvDROID PR 58). The 8812CU and gapped runs keep 20 (a gapped bank ships with the LA stopped).
static int continuous_guard_us(int rate_sel, bool cu) { return !cu && rate_sel == 1 ? 4 : StreamCfg{}.guard_us; }

// A run's stream settings (the worker adds its own).
static StreamCfg stream_cfg(const RxSettings &cur, int width, const RxCaps &caps) {
  StreamCfg c;
  c.clk_shift = Receiver::clk_shift(width);
  c.la.rate_sel = cur.rate_sel - c.clk_shift;
  // >= 20 MS/s needs ~13 ms of posted URBs; the 8812CU wants ~100 ms (FINDINGS §4). Over WebUSB (src/bulkin_js.h)
  // a completion reaches the reader later, through the browser: 512 at every rate there (Chrome on Linux, 40 MS/s:
  // 256 dropped 2.0-2.7 % of the banks, 512 0.003-0.14 %; 10 MS/s: 64 dropped 0.4 %, 256 and 512 none). 8 MiB of the kernel's
  // 16 MiB usbfs budget: 1024 is the whole of it (the reader then keeps what it got). web/README.md
#ifdef WSDR_JS_BULKIN
  c.depth = cur.depth > 0 ? std::min(cur.depth, 1024) : caps.cu ? 256 : 512;
#else
  c.depth = cur.depth > 0 ? std::min(cur.depth, 1024) : caps.cu || cur.rate_sel <= 2 ? 256 : 64;
#endif
  c.la.igi = cur.agc ? -1 : Receiver::igi_for(cur.gain_db, caps.cu);
  c.la.no_cca = !cur.agc;
  c.la.dfir = caps.cu ? 0 : Receiver::dfir_for(width, cur.rate_sel, cur.agc); // (8822C: 0, devourer's follows the width)
  if (!caps.cu)
    c.la.dma_type = kDmaBothPaths8822b;
  c.gapped = cur.rate_sel < caps.min_rate_sel;
  if (!c.gapped)
    c.guard_us = continuous_guard_us(cur.rate_sel, caps.cu);
  return c;
}

static StreamStats run_stream(Session &s, bool cu, const StreamCfg &c, const std::function<bool(const uint8_t *, const BankInfo &)> &on_bank,
                              const std::atomic<bool> *stop = nullptr) {
  return cu ? Stream8822c(s, c).run(on_bank, stop) : Stream8822b(s, c).run(on_bank, stop);
}

// The bank period at this rate less the guard: when a continuous bank must have shipped (BankInfo::end_us).
static double budget_us(int rate_sel, bool cu) {
  return Stream8822b::kBankSamples / Receiver::rate_of(rate_sel) * 1e6 - continuous_guard_us(rate_sel, cu);
}
// A continuous run's slowest bank, over a short gapped run's: +4.7 % measured on the Cardputer Zero (1827 us
// over minutes vs 1745 us in 32 banks; the LA runs meanwhile, and a longer run meets a slower bank).
static constexpr double kShipMargin = 1.08;
// USB 3: the slowest a 64 KiB bank shipped (StreamStats::ship_max_us), 8812BU on xHCI 67:00.4, 20 and 40 MS/s,
// 30-60 s runs (2026-12-09): the C2H engine's ceiling, so about the same on any good USB 3 port.
static constexpr double kShipUsb3Us = 180;
// After a stream fault: the pause before the next start and its bulk-IN drain (StreamCfg::drain_ms; 30 after
// open or a re-open). MEASURED (8812BU, USB 3, 40 MS/s, 97 faults injected on a healthy stream and 17 overrun
// ones, evidence/restart-hole/): 100 + 30 ms left a 151 ms hole, 10 + 10 a 38 ms one, every start the first
// time, no stray or extra fault after a dirty restart either (0 + 2 the same, on fewer runs). 10 + 10 is also
// what fpvDROID / Play RX ship with. The 100 ms pause had no measurement behind it.
// Only for the first fault in a row (later ones, and the 8812CU's, which is not measured, keep 100 ms: a
// passing condition gets time to pass before the re-opens and StreamFailing), and the short drain only for a
// start with the faulted run's settings (8822B; Stream8822c keeps its own 30 ms).
static constexpr int kFaultPauseMs = 10, kFaultPauseLongMs = 100;
static constexpr unsigned kFaultDrainMs = 10;

// The latest of a short gapped run's banks to finish shipping (BankInfo::end_us: from its due time, as a
// continuous run's deadline counts), at the fastest rate of the width open() tuned (the shortest
// captures; a bank ships as long at any rate). 0: it did not run (the first stream run will say why).
// Another adapter streaming on the same USB 2 bus or hub meanwhile makes it read slow (and is slowed by
// it): a host that runs several there can set Receiver::limit_continuous() instead.
static double probe_ship_us(Session &s, const RxCaps &caps, RxSettings v, int width) {
  constexpr uint64_t kBanks = 64;
  for (v.rate_sel = caps.cu ? 1 : 0; v.rate_sel < 5 && Receiver::width_of(v, caps.cu) != width;)
    v.rate_sel++;
  StreamCfg c = stream_cfg(v, width, caps);
  c.gapped = true;
  c.guard_us = StreamCfg{}.guard_us; // (a gapped bank's wait, not the continuous one stream_cfg chose)
  uint64_t n = 0;
  std::string why;
  try {
    const StreamStats ss = run_stream(s, caps.cu, c, [&](const uint8_t *, const BankInfo &) { return ++n < kBanks; });
    if (ss.banks >= kBanks)
      return ss.end_max_us;
    why = ss.error;
  } catch (const std::exception &e) {
    why = e.what();
  }
  std::fprintf(stderr, "receiver: could not measure the USB 2 link (%s): assuming 5 MS/s\n", why.c_str());
  return 0;
}

// Stream runs: each Receiver counts its own up by one (a consumer that keeps only the low byte, as
// wsdr-studio's rows do, always sees the next run change it), starting above every number any Receiver
// of the process has used, so a close and reopen never repeats the last run's number (a consumer that
// resets on a new gen, like a spectrum, would keep the old run's frequency range).
static std::atomic<uint32_t> g_gen_max{0};
static void note_gen(uint32_t g) {
  uint32_t m = g_gen_max.load();
  while (m < g && !g_gen_max.compare_exchange_weak(m, g)) {
  }
}

double Receiver::centre_of(int centre) { return devourer::chan_to_freq(centre) * 1e6; }

Receiver::Primary Receiver::primary_for(int centre, int width) {
  if (width <= 20)
    return {centre, 0};
  const bool g2 = centre <= 14;
  if (width == 40)
    return !g2 || centre >= 3 ? Primary{centre - 2, 1} : Primary{centre + 2, 2};
  // (80 MHz: the 8822B only; devourer's 8822C/E path ignores the offset there, always +6, and
  // width_of keeps those at 40 MHz)
  if (!g2 || centre >= 7)
    return {centre - 6, 1};
  return centre >= 3 ? Primary{centre - 2, 2} : Primary{centre + 2, 3};
}

int Receiver::centre_of_primary(int channel, int width, int offset) {
  if (width <= 20)
    return channel;
  if (width == 40)
    return offset == 2 ? channel - 2 : channel + 2;
  return offset == 3 ? channel - 2 : offset == 2 ? channel + 2 : channel + 6;
}

int Receiver::igi_for(double db, bool cu) {
  return std::clamp(0x50 - static_cast<int>(std::lround(db / gain_step(cu))), 0x1C, 0x50);
}

const char *rx_gave_up_name(RxGaveUp g) {
  switch (g) {
  case RxGaveUp::None: return "none";
  case RxGaveUp::AdapterLost: return "adapter_lost";
  case RxGaveUp::StreamFailing: return "stream_failing";
  case RxGaveUp::RetuneFailing: return "retune_failing";
  case RxGaveUp::ReopenFailed: return "reopen_failed";
  }
  return "?";
}

Receiver::Receiver(Logger_t log) : _log(std::move(log)) {}

Receiver::~Receiver() { close(); }

void Receiver::set_state(RxState s, const std::string &err, RxGaveUp g) {
  std::lock_guard<std::mutex> l(_m);
  _st.state = s;
  if (!err.empty())
    _st.error = err;
  if (g != RxGaveUp::None)
    _st.gave_up = g;
}

void Receiver::open(uint16_t pid, const RxSettings &initial, int bus, const std::string &port, int sys_fd) {
  close();
  if (initial.rate_sel < 0 || initial.rate_sel > 5)
    throw std::invalid_argument("rate_sel must be 0..5");
  {
    std::lock_guard<std::mutex> l(_m);
    _set = initial;
    _st = {};
    _st.state = RxState::Opening;
    _gain_retries = 0;
  }
  const bool cu = jaguar3_pid(pid); // 8812CU and 8812EU: the 8822C path throughout
  OpenOpts o;
  o.pid = pid;
  o.bus = bus;
  o.port = port;
  o.sys_fd = sys_fd; // (Session::open then skips the USB reset)
  o.bw = cu && !initial.allow_gapped ? 20 : width_of(initial, cu); // 8812CU at 40 MS/s only gapped
  const int centre = channel_for(initial.freq, o.bw);
  const Primary p = primary_for(centre, o.bw);
  o.channel = p.channel;
  o.offset = p.offset;
  o.thermal_track = false; // no host register traffic while streaming
  auto s = std::make_unique<Session>(_log);
  try {
    s->open(o);
  } catch (...) {
    set_state(RxState::Closed);
    throw;
  }
  if (cu)
    s->reg().set_cap(4); // the 8822C hangs on >= 4 KiB EP0 block transfers (notes/cu-custom-code.md)
  _oo = o;
  if (o.sys_fd < 0) { // reopen() finds this very device again, whatever bus/port (or none) was asked for
    libusb_device *dev = libusb_get_device(s->handle());
    uint8_t ports[8];
    const int np = libusb_get_port_numbers(dev, ports, sizeof ports);
    _oo.bus = libusb_get_bus_number(dev);
    _oo.port.clear();
    for (int k = 0; k < np; k++)
      _oo.port += (k ? "." : "") + std::to_string(ports[k]);
  }
  _caps = {};
  _caps.pid = pid;
  _caps.cu = cu;
  _caps.superspeed = s->superspeed();
  _caps.chip = s->chip();
  _caps.mac = s->mac();
  // USB 3 carries 40 MS/s. USB 2 carries ~44 MB/s of C2H (5 MS/s) at best, less behind a slow host or a
  // hub: measured below. The 8812CU and 8812EU are USB 2 only.
  _caps.min_rate_sel = s->superspeed() && !cu ? 1 : 4;
  // Both streamers can also capture one bank at any rate, stop, ship and re-arm (gapped mode; on the
  // 8812CU measured at 10/20/40 MS/s: zero stale banks, ~36/22/12 % of the time sampled). An 8812BU on
  // USB 3 streams every rate up to 40 MS/s and runs 80 MS/s gapped (33 % sampled), on USB 2 too (6 %;
  // both measured, evidence/gapped-80msps.txt).
  _caps.gapped_min_rate_sel = cu ? 1 : 0;
  _caps.paths = 2; // the 8822B streams kDmaBothPaths8822b (path B costs no extra USB bandwidth)
  _caps.gain_step = gain_step(cu);
  _caps.gain_max = gain_max(cu);
  _hw_channel = centre;
  _hw_width = o.bw;
  _gen = g_gen_max.load(); // (the first run is numbered above every earlier one)
  _s = std::move(s);
  // USB 2: the fastest rate whose bank period holds the time a bank takes to ship on this link, as a short
  // gapped run measures it (FINDINGS "Measuring the link at open"; USB 3 is not measured: a 40 MS/s bank has
  // ~20 us to spare with its 4 us guard, continuous_guard_us), and no faster than a limit set
  if (_caps.min_rate_sel == 4)
    _caps.ship_us = probe_ship_us(*_s, _caps, _set, _hw_width);
  while (_caps.min_rate_sel < 5 && (rate_of(_caps.min_rate_sel) > (_limit_fs > 0 ? _limit_fs : 80e6) ||
                                    _caps.ship_us * kShipMargin > budget_us(_caps.min_rate_sel, _caps.cu)))
    _caps.min_rate_sel++;
  _open = true;
  std::lock_guard<std::mutex> l(_m);
  _sweep.clear();
  _sweep_step = 0;
  _sweep_pass = 0;
  _set = normalized(_set);
  _live_igi = igi_for(_set.gain_db, cu);
  _st.state = RxState::Closed;
  _st.channel = _hw_channel;
  _st.width = _hw_width;
}

void Receiver::close() {
  stop();
  _open = false;
  _s.reset();
  std::lock_guard<std::mutex> l(_m);
  _st.state = RxState::Closed;
}

void Receiver::start(BankSink sink) {
  if (!_s)
    throw std::logic_error("Receiver::start before open");
  if (_worker.joinable()) {
    {
      std::lock_guard<std::mutex> l(_m);
      if (_st.running)
        return;
    }
    _worker.join(); // it ended itself (Lost / Error)
  }
  _sink = std::move(sink);
  {
    std::lock_guard<std::mutex> l(_m);
    _st.running = true;
    _st.gave_up = RxGaveUp::None; // (a worker that ended itself left its reason)
  }
  _active = true;
  _restart = false;
  _worker = std::thread([this] { worker(); });
}

void Receiver::stop() {
  _active = false;
  _restart = true;
  if (_worker.joinable())
    _worker.join();
  std::lock_guard<std::mutex> l(_m);
  if (_st.state != RxState::Lost) {
    _st.state = RxState::Closed;
    _st.gave_up = RxGaveUp::None; // (Lost keeps AdapterLost: the adapter is still gone)
  }
}

void Receiver::set(const RxSettings &s) {
  {
    std::lock_guard<std::mutex> l(_m);
    const RxSettings n = normalized(s);
    const auto hw = [&](const RxSettings &x) {
      const int w = width_of(x, _caps.cu);
      // (a gain the running stream follows by itself is no hardware change)
      return std::make_tuple(channel_for(x.freq, w), w, x.rate_sel, x.agc,
                             x.agc || live_gain(x, !_sweep.empty()) ? 0 : igi_for(x.gain_db, _caps.cu),
                             x.depth);
    };
    const bool same_hw = hw(n) == hw(_set);
    _set = n;
    _live_igi = igi_for(n.gain_db, _caps.cu);
    if (same_hw)
      return; // nothing for the chip to do: keep streaming
    _last_change = clk::now();
    _cfg++;
  }
  _restart = true;
}

RxSettings Receiver::settings() const {
  std::lock_guard<std::mutex> l(_m);
  return _set;
}

RxStatus Receiver::status() const {
  std::lock_guard<std::mutex> l(_m);
  RxStatus s = _st;
  s.settling = _cfg != _st.cfg && _st.state != RxState::Closed;
  s.gain_retries = _gain_retries.load(std::memory_order_relaxed);
  return s;
}

int64_t SweepGrid::slot_at(double utc, double gap_s, double min_listen_s, double *start_utc) const {
  if (utc < t0_utc) {
    *start_utc = t0_utc;
    return 0;
  }
  int64_t n = static_cast<int64_t>(std::floor((utc - t0_utc) / period_s));
  const double end = t0_utc + static_cast<double>(n + 1) * period_s;
  if (end - utc > gap_s + min_listen_s) {
    *start_utc = utc;
    return n;
  }
  *start_utc = end;
  return n + 1;
}

// A grid step needs at least this much of its slot to listen (else it waits for the next slot).
static constexpr double kGridMinListen = 0.05;

void Receiver::sweep(const std::vector<double> &centres, double dwell_s, double gap_s, SweepGrid grid) {
  if (gap_s < 0)
    throw std::invalid_argument("sweep: the gap must be >= 0");
  if (grid.period_s > 0 && grid.period_s <= gap_s + kGridMinListen)
    throw std::invalid_argument("sweep grid: the period must be longer than the gap + 50 ms");
  {
    std::lock_guard<std::mutex> l(_m);
    if (centres.empty() && _sweep.empty())
      return; // not sweeping: nothing to stop
    _sweep = centres;
    _dwell_s = dwell_s;
    _gap_s = gap_s;
    _grid = grid.period_s > 0 ? grid : SweepGrid{};
    _sweep_step = 0;
    _sweep_pass = 0;
    _sweep_id++;
    _last_change = clk::now();
    _cfg++;
  }
  _restart = true;
}

bool Receiver::sweeping() const {
  std::lock_guard<std::mutex> l(_m);
  return !_sweep.empty();
}

void Receiver::reopen() {
  OpenOpts o = _oo;
  o.bw = _hw_width;
  const Primary p = primary_for(_hw_channel, _hw_width);
  o.channel = p.channel;
  o.offset = p.offset;
  _s.reset(); // the interface can be claimed once: release it before the new bring-up claims it
  auto s = std::make_unique<Session>(_log);
  s->open(o);
  if (_caps.cu)
    s->reg().set_cap(4);
  if (s->superspeed() != _caps.superspeed) // its rates would no longer be the ones the caller was given
    throw std::runtime_error(std::string("the adapter came back at USB ") + (s->superspeed() ? "3" : "2"));
  _s = std::move(s);
}

void Receiver::worker() {
  struct Done { // the worker ends (stop, Lost, Error): say so in the status
    Receiver *r;
    ~Done() {
      std::lock_guard<std::mutex> l(r->_m);
      r->_st.running = false;
    }
  } done{this};
  uint64_t seq = 0;
  int consecutive_faults = 0;
  // the last run ended a sweep step cleanly: the next step may drain for 2 ms (StreamCfg::drain_ms);
  // after a start, a re-open, a fault or a settings change it drains the full 30
  bool warm = false;
  bool after_fault = false; // the last run ended on a fault and was not followed by a re-open or a failed retune
  uint32_t fault_cfg = 0;    // the settings generation of the run that faulted
  unsigned short_depth = 0; // the last shortfall of posted transfers reported
  bool stall_seen = false;  // a run of this worker met the RX-DMA stall (StreamCfg::rxdma_pulse_us, below)
  while (_active) {
    // Let a burst of setter calls settle before restarting.
    for (;;) {
      clk::time_point last;
      {
        std::lock_guard<std::mutex> l(_m);
        last = _last_change;
      }
      if (!_active || clk::now() - last >= std::chrono::milliseconds(30))
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (!_active)
      break;
    _restart = false;
    RxSettings cur;
    uint32_t gen, cfg;
    int step = -1; // sweep step of this run
    uint32_t pass = 0, sweep_id = 0;
    double dwell_s = 0, gap_s = 0;
    bool grid = false;
    double slot_start = 0, slot_end = 0; // grid: when this step starts streaming, and stops listening (UTC)
    {
      std::lock_guard<std::mutex> l(_m);
      cur = _set;
      if (!_sweep.empty()) {
        if (_grid.period_s > 0) {
          grid = true;
          const int64_t n = _grid.slot_at(utc_now(), _gap_s, kGridMinListen, &slot_start);
          const auto len = static_cast<int64_t>(_sweep.size());
          _sweep_step = static_cast<size_t>(n % len);
          _sweep_pass = static_cast<uint32_t>(n / len);
          slot_end = _grid.t0_utc + static_cast<double>(n + 1) * _grid.period_s - _gap_s;
        }
        step = static_cast<int>(_sweep_step % _sweep.size());
        cur.freq = _sweep[step];
        pass = _sweep_pass;
        sweep_id = _sweep_id;
        dwell_s = _dwell_s;
        gap_s = _gap_s;
      }
      gen = ++_gen;
      note_gen(gen);
      cfg = _cfg;
      _st.state = RxState::Starting;
      _st.step = step;
      _st.pass = pass;
    }
    const int width = width_of(cur, _caps.cu);
    const int ch = channel_for(cur.freq, width);
    const double fs = rate_of(cur.rate_sel);
    const double centre = centre_of(ch);
    try {
      if (ch != _hw_channel || width != _hw_width) {
        const Primary p = primary_for(ch, width);
        if (step >= 0 && !_caps.cu) // a sweep step on the 8822B: FastRetune where it applies
          _s->hop(p.channel, width, p.offset);
        else
          _s->tune(p.channel, width, p.offset);
        _hw_channel = ch;
        _hw_width = width;
      }
    } catch (const std::exception &e) {
      _hw_channel = 0; // devourer may have half-programmed the new channel: tune again next time
      if (!_s->reg().alive()) {
        set_state(RxState::Lost, std::string("adapter lost during retune: ") + e.what(), RxGaveUp::AdapterLost);
        break;
      }
      if (++consecutive_faults >= 5) { // a retune that never succeeds is fatal, like a stream that never runs
        set_state(RxState::Error, std::string("retune to channel ") + std::to_string(ch) + " keeps failing: " + e.what(),
                  RxGaveUp::RetuneFailing);
        break;
      }
      set_state(RxState::Error, std::string("retune to channel ") + std::to_string(ch) + " failed: " + e.what());
      after_fault = false;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      continue;
    }
    if (grid) { // grid: tuned in the idle time before the slot; stream from its start
      bool waited = true;
      for (double left; (left = slot_start - utc_now()) > 0;) {
        if (!_active || _restart) {
          waited = false;
          break;
        }
        std::this_thread::sleep_for(std::chrono::duration<double>(std::min(left, 0.005)));
      }
      if (!waited)
        continue; // stopped or changed while waiting: take the slot again from the top
    }
    StreamCfg c = stream_cfg(cur, width, _caps);
    if (step >= 0 && warm) // a sweep step's restart after a clean one (8822B; StreamCfg::drain_ms)
      c.drain_ms = 2;
    else if (after_fault && cfg == fault_cfg)
      c.drain_ms = kFaultDrainMs;
    after_fault = false;
    c.live_igi = live_gain(cur, step >= 0) ? &_live_igi : nullptr;
    c.gain_retries = &_gain_retries;
    c.drop_late = true; // a bank the host collected too late is dropped, not a restart (BankMeta::gap)
    // The chip skips a bank it would start too late to ship whole before the ADC is back at it: period - guard
    // - the link's shipping time (USB 2: what open() measured, + kShipMargin for a continuous run; USB 3:
    // kShipUsb3Us, already the slowest of continuous runs), at least 5 us. Without the
    // link's time (an unmeasured USB 2 link) it ships every bank, as before.
    if (const double ship = _caps.superspeed ? kShipUsb3Us : _caps.ship_us * kShipMargin; ship > 0)
      c.skip_late_us = std::max(5.0, Stream8822b::kBankSamples / fs * 1e6 - c.guard_us - ship);
    // The onboard program frees the RX-DMA stall inside the bank, with no restart, once this host has shown it.
    // Not from the start: on a host that does not stall, the pulse can only fall on a packet that is merely slow,
    // which then comes out in pieces (MEASURED by fpvDROID on an LG G7+ at 20 MS/s: with the pulse from the start
    // 3 runs of 4 had restarts, one failing start after start; with the pulse once a run had met the stall, it ran
    // again 0.3 and 1.8 s after its two). The first stall costs the restart it costs now. It stays on across sweep
    // steps and in-place re-opens.
    c.rxdma_pulse_us = stall_seen && !_caps.cu && _caps.superspeed ? kRxdmaPulseUs : 0;
    c.on_drop = [&](uint32_t, const std::string &) {
      std::lock_guard<std::mutex> l(_m);
      _st.drops++;
    };
    BankMeta meta;
    meta.gen = gen;
    meta.cfg = cfg;
    meta.fs = fs;
    meta.centre_hz = centre;
    meta.shift_hz = cur.freq - centre;
    meta.paths = _caps.paths;
    meta.cu = _caps.cu;
    meta.gapped = c.gapped;
    meta.step = step;
    meta.pass = pass;
    {
      std::lock_guard<std::mutex> l(_m);
      _st.channel = ch;
      _st.width = width;
      _st.centre_hz = centre;
      _st.fs = fs;
      _st.gen = gen;
      _st.cfg = cfg;
      _st.gapped = c.gapped;
      _st.ship_max_us = 0;
      _st.state = RxState::Streaming;
    }
    bool clean_start = false;
    // A sweep step ends once dwell_s of samples has been delivered (gapped: of wall time, as its banks
    // are separate captures).
    const double bank_s = Stream8822b::kBankSamples / fs;
    const double dwell_banks = std::ceil(dwell_s / bank_s);
    CaptureClock cclock(bank_s, c.gapped);
    uint64_t run_banks = 0;
    int64_t last_seq = -1; // the run's last delivered bank (BankInfo::seq), -1: none yet
    clk::time_point run_t0{};
    bool step_done = false;
    const auto on_bank = [&](const uint8_t *bank, const BankInfo &bi) {
      if (!clean_start) {
        clean_start = true;
        consecutive_faults = 0;
        std::lock_guard<std::mutex> l(_m);
        _st.error.clear();
      }
      // banks dropped just before this one (none counted before the run's first: a new gen anyway)
      const uint32_t gap = last_seq < 0 ? 0 : static_cast<uint32_t>(bi.seq - last_seq - 1);
      last_seq = bi.seq;
      meta.t_utc = cclock.stamp(utc_now(), bi.end_us, c.guard_us, gap);
      if (grid && meta.t_utc >= slot_end) { // captured after the step's slot: not this step's
        step_done = true;
        if (run_banks == 0) { // a late start (not banks dropped across the slot's end)
          std::lock_guard<std::mutex> l(_m);
          _st.late_steps++;
        }
        return false;
      }
      seq += gap;
      meta.seq = seq++;
      meta.gap = gap;
      meta.gain_db = bi.igi < 0 ? -1 : gain_of(bi.igi, _caps.cu);
      meta.stale = bi.stale;
      {
        std::lock_guard<std::mutex> l(_m);
        _st.banks++;
        _st.stale += bi.stale;
        _st.ship_max_us = std::max(_st.ship_max_us, bi.ship_us);
        // A frequency change inside the same step needs no restart (set() leaves _cfg alone), so the
        // shift follows _set; after a hardware change (_cfg moved on) this run keeps its own frequency.
        meta.shift_hz = (step < 0 && _cfg == cfg ? _set.freq : cur.freq) - centre;
      }
      _sink(bank, Stream8822b::kBankBytes, meta);
      if (step >= 0) {
        if (run_banks++ == 0)
          run_t0 = clk::now();
        if (grid) // until the slot's listening time is over (the bank's last sample)
          step_done = meta.t_utc + bank_s >= slot_end;
        else
          step_done = c.gapped ? clk::now() - run_t0 >= std::chrono::duration<double>(dwell_s)
                               : static_cast<double>(run_banks) >= dwell_banks;
        if (step_done)
          return false; // next step
      }
      return _active.load();
    };
    StreamStats ss;
    try {
      ss = run_stream(*_s, _caps.cu, c, on_bank, &_restart);
    } catch (const std::exception &e) {
      ss.error = e.what();
    }
    warm = step_done && ss.error.empty() && !_restart;
    if (ss.depth && ss.depth < static_cast<unsigned>(c.depth) && ss.depth != short_depth) {
      short_depth = ss.depth;
      std::fprintf(stderr, "receiver: usbfs memory ran short, %u of %d bulk-IN transfers posted (usbcore.usbfs_memory_mb)\n",
                   ss.depth, c.depth);
    }
    if (ss.stalls && !stall_seen && !_caps.cu && _caps.superspeed) {
      stall_seen = true;
      std::fprintf(stderr, "receiver: RX-DMA stall; from the next start the chip frees it itself (an RX DMA pulse "
                           "after %u us)\n", kRxdmaPulseUs);
    }
    {
      std::lock_guard<std::mutex> l(_m);
      _st.start_retries += ss.start_retries;
      _st.rxdma_stalls += ss.stalls;
      _st.rxdma_pulses += ss.rx_pulses;
      if (step_done && !grid && _sweep_id == sweep_id && !_sweep.empty() && ++_sweep_step >= _sweep.size()) {
        _sweep_step = 0;
        _sweep_pass++;
      }
    }
    if (step_done && !grid && gap_s > 0 && !_restart && _active) // (grid: the gap is before the slot's end)
      std::this_thread::sleep_for(std::chrono::duration<double>(gap_s));
    if (step_done || ss.error.empty() || _restart || !_active)
      continue; // next sweep step, settings change or stop
    // The count and the reason change together: a status() read between them would show a new
    // restart with the old (or no) text, and the reason is the only record of why.
    RxState next = RxState::Starting;
    RxGaveUp gave_up = RxGaveUp::None;
    std::string why = "stream fault (restarting): " + ss.error;
    if (!_s->reg().alive()) {
      next = RxState::Lost;
      gave_up = RxGaveUp::AdapterLost;
      why = "adapter lost: " + ss.error;
    } else if (++consecutive_faults >= 5) {
      next = RxState::Error;
      gave_up = RxGaveUp::StreamFailing;
      why = "stream keeps failing: " + ss.error;
    }
    {
      std::lock_guard<std::mutex> l(_m);
      _st.restarts++;
      _st.state = next;
      _st.gave_up = gave_up;
      _st.error = why;
      _st.last_fault = why;
    }
    if (next != RxState::Starting)
      break;
    // MEASURED (now-studio's 5 GHz sweep, 8812BU at 40 MS/s, 2026-11-22): now and then the RX DMA
    // locks mid-stream. The CPU program still arms and the LA runs, but no packet reaches bulk-IN; a CPU
    // reload + LA configure alone never brought it back. The stream's start retry cycles RXDMA_EN, which
    // does (0 re-opens in 5 min at 40 MS/s, 13 stalls); a full bring-up stays the fallback: the 2nd and
    // 4th consecutive fault re-open the adapter in place (not with a granted fd: it cannot be re-opened).
    if ((consecutive_faults == 2 || consecutive_faults == 4) && _oo.sys_fd < 0) {
      std::fprintf(stderr, "receiver: %d stream faults in a row, re-opening the adapter (%s)\n",
                   consecutive_faults, ss.error.c_str());
      set_state(RxState::Opening);
      try {
        reopen();
        _hw_channel = 0; // (reopen() tuned it; tune again anyway, with the run's own settings)
        std::lock_guard<std::mutex> l(_m);
        _st.reopens++;
      } catch (const OpenError &e) {
        const bool lost = e.kind == OpenError::NotFound;
        set_state(lost ? RxState::Lost : RxState::Error, std::string("re-open after stream faults failed: ") + e.what(),
                  lost ? RxGaveUp::AdapterLost : RxGaveUp::ReopenFailed);
        break;
      } catch (const std::exception &e) {
        set_state(RxState::Error, std::string("re-open after stream faults failed: ") + e.what(), RxGaveUp::ReopenFailed);
        break;
      }
      continue;
    }
    after_fault = true;
    fault_cfg = cfg;
    std::this_thread::sleep_for(
        std::chrono::milliseconds(consecutive_faults <= 1 && !_caps.cu ? kFaultPauseMs : kFaultPauseLongMs));
  }
}

} // namespace wsdr
