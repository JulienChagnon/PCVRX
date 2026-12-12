// SPDX-License-Identifier: GPL-2.0-only
// Receiver: one adapter (RTL8812BU / RTL8812CU) as a tunable receiver, for applications.
//
// Owns the Session and a worker thread that applies settings between stream runs (the chip is never
// touched while it streams), tunes (5 MHz synthesizer grid; the residual is reported for a digital
// shift), runs the chip's streamer and hands every completed 64 KiB LA bank to a sink.
//
// The sink runs on the stream thread, which is also the libusb event thread: it must only copy (a
// stall there becomes a chip-side deadline fault). Unpacking (la_i/la_q, path_b_i/path_b_q), DC removal and
// the residual shift belong on the consumer's thread; BankMeta carries what they need.
//
// Faults restart the stream; an unplugged or dead adapter moves the state to Lost and the worker ends.
// Restarts that keep failing re-open the adapter in place, a full bring-up, before the state goes to
// Error (the 8812BU's RX-DMA stall: the stream's start retry clears it, the re-open is the fallback).
//
// A sweep (sweep()) steps the hardware through a list of centres: one stream run of dwell_s per step,
// each run tagged with its step in BankMeta.
// Logic follows src/soapy/SoapyWsdr.cpp (measured behaviour: FINDINGS §4).
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "logger.h"
#include "session.h"

namespace wsdr {

// kPid8812bu/cu/eu, jaguar3_pid() and the OEM alias table: session.h

struct RxSettings {
  double freq = 5180e6; // requested centre
  int rate_sel = 5;     // fs = 80 MHz >> rate_sel: 5 = 2.5, 4 = 5, 3 = 10, 2 = 20, 1 = 40 MS/s; 0 = 80 MS/s
                        // (8812BU, gapped only: 80 MHz width + vendor BW80 RX DFIR, ~77 MHz at -6 dB)
  bool wide = true;     // at 40 MS/s: 40 MHz channel width (8812BU: + vendor BW40 RX DFIR; 8822C: devourer's
                        // BW40 set opens its filter, flat to +-17 MHz, measured). 8812BU at 20 MS/s: also a
                        // 40 MHz channel, with the BW20 DFIR (+-10 MHz; dfir_for) at fixed gain: with CCA on
                        // the OFDM CCA/AGC freezes the LA in 120-sample runs wherever the BW20 DFIR's 0xc20/0xe20
                        // [31] bit is set (~7000/s at 20 MHz width with a strong analog FPV signal; ~9000/s at
                        // 40 MHz width with BW20 and a cabled OFDM signal; 0 with BW40 or with CCA off, measured:
                        // FINDINGS §4). So with agc the 40 MHz channel keeps the BW40 DFIR and ±10..20 MHz folds.
  bool narrow = true;   // 8812BU below 20 MS/s: a 10 MHz channel at 10 MS/s and a 5 MHz one at 5 and 2.5 MS/s
                        // (devourer's narrowband re-clock divides the baseband and the LA clock by 2 / 4: the
                        // width is the anti-alias filter). false: a 20 MHz channel, folded 2 / 4 / 8 times
  bool agc = false;     // true: chip AGC; false: fixed gain (OFDM CCA off, IGI pinned)
  double gain_db = 30;
  bool allow_gapped = false; // rate_sel below min_rate_sel streams gapped (see BankMeta::gapped)
  int depth = 0;        // bulk-IN transfers kept queued (~16 kB each); 0: 256 at >= 20 MS/s and on the 8812CU,
                        // else 64; at most 1024. More rides out longer stalls of the stream thread on a busy
                        // host (a Quest 3S with every core loaded: 768, 31 ms at 40 MS/s, 12 MB). All adapters
                        // share the kernel's usbfs limit (usbcore.usbfs_memory_mb, 16 MiB by default): past it
                        // a run posts what fits (64 at least) and says so on stderr
};

struct RxCaps {
  uint16_t pid = 0;
  bool cu = false;          // Jaguar3 (RTL8822C / RTL8822E: path B elsewhere in the LA word), USB 2 rates only
  bool superspeed = false;
  std::string chip;
  std::string mac;          // efuse MAC (Session::mac): the adapter's identity across ports and hosts; "" if unread
  int min_rate_sel = 5;     // fastest rate streamed continuously (on USB 2: as the link measured at open)
  double ship_us = 0;       // USB 2: the latest a bank of open()'s short gapped run finished shipping, from
                            // its due time (BankInfo::end_us; 0: not measured)
  int gapped_min_rate_sel = 6; // fastest rate in gapped mode (8812BU: 0; 8812CU: 1); 6 = none
  int paths = 1;            // 2: path A and path B (both chips; the 8812BU via kDmaBothPaths8822b)
  double gain_max = 0, gain_step = 1;
};

enum class RxState { Closed, Opening, Starting, Streaming, Lost, Error };
const char *rx_state_name(RxState s);
// Why the Receiver stopped for good (RxStatus::gave_up; None while it keeps trying):
//   AdapterLost    the adapter went away (unplugged, or it stopped answering): open it again once it is back
//   StreamFailing  five stream runs in a row failed (with the in-place re-opens between them)
//   RetuneFailing  five retunes in a row failed
//   ReopenFailed   an in-place re-open after stream faults failed
enum class RxGaveUp { None, AdapterLost, StreamFailing, RetuneFailing, ReopenFailed };
const char *rx_gave_up_name(RxGaveUp g);

struct BankMeta {
  uint64_t seq = 0;      // the bank's number since start(): steps over the banks of gap (a restart's own hole is
                         // not counted: see gen)
  uint32_t gap = 0;      // banks the stream dropped just before this one in the same run (collected too late by the
                         // host: StreamCfg::drop_late): gap * 8192 samples are missing here, and seq and t_utc
                         // step over them. Keep DSP state or not as for a short glitch; a recording has a hole.
  uint32_t gen = 0;      // stream run (changes on every restart: reset DSP state when it does)
  uint32_t cfg = 0;      // settings generation (changes only when the caller changed settings)
  double fs = 0;         // sample rate
  double centre_hz = 0;  // hardware centre frequency
  double shift_hz = 0;   // requested freq - hardware centre; Nco::set(shift_hz, fs) brings the requested
                         // frequency to 0 Hz (as the Soapy module does)
  int paths = 1;
  bool cu = false;
  bool gapped = false;   // each bank is a complete capture, but banks are not contiguous (a ~1.5 ms gap
                         // between them): FFT within a bank only, no continuous recording
  int step = -1;         // sweep step of this run (index into the centres; -1: not sweeping)
  uint32_t pass = 0;     // sweep pass (counts up each time the sweep wraps to step 0)
  bool stale = false;    // the chip sent this bank before the ADC had rewritten all of it (a host that collects
                         // slowly; StreamCfg::guard_us): parts of it still hold the ring's previous contents, the
                         // bank two before (16384 samples earlier), and words the on-chip program wrote there (its
                         // descriptors and last-sample sentinel), which are not IQ. Blank or drop the bank, as for
                         // a glitch. A run's first two banks are not checked (the ring has no previous contents
                         // the stream knows), so they come with false.
  double gain_db = -1;   // fixed gain this bank was captured at, as the chip has it (gain_step steps); < 0:
                         // chip AGC, or a gain change was under way (the 8812BU applies a gain change while
                         // it streams: see Receiver::set)
  // When the bank's first sample was captured (system clock, s since the Unix epoch: comparable between
  // hosts as far as their clocks are synchronised, e.g. chrony). See CaptureClock.
  double t_utc = 0;
};

// The system clock (s since the Unix epoch): what BankMeta::t_utc and SweepGrid are on.
double utc_now();

// BankMeta::t_utc of a run's banks. A bank's raw stamp is its host arrival time minus the chip's own
// measure of how long after the bank was complete it finished shipping (BankInfo::end_us, from the
// streamer's due time, which includes StreamCfg::guard_us), minus the bank's length. What is left in it is
// the host's delay: USB completion, and any backlog of banks the host has not read yet (up to the posted
// transfers, ~13 ms at 40 MS/s), which only ever makes a stamp late. In a continuous run the banks are
// back to back, so bank k is stamped anchor + k * bank_s, the anchor being the least delayed bank's raw
// stamp so far (allowed to rise 100 ppm a bank, for the chip's crystal running slow against the host's
// clock). A stamp never goes back: while the anchor settles (a run's first banks may be read late, so
// it drops), each is at least half a bank after the one before, so the stamps catch up within a few
// banks. A gapped run's banks are separate captures: each keeps its raw stamp.
class CaptureClock {
public:
  CaptureClock(double bank_s, bool gapped) : _bank_s(bank_s), _gapped(gapped) {}
  // The next bank's capture time; arrival: utc_now() when it was read. end_us outside [0, 1 s]: untrusted, 0.
  // skipped: banks of the run dropped just before this one (BankMeta::gap), not delivered.
  double stamp(double arrival, double end_us, double guard_us, uint64_t skipped = 0) {
    const double raw = arrival - ((end_us >= 0 && end_us <= 1e6 ? end_us : 0) + std::max(guard_us, 0.0)) * 1e-6 - _bank_s;
    if (_gapped)
      return raw;
    if (_k > 0)
      _k += skipped;
    if (_k == 0)
      _base = raw; // (the anchor is kept relative to it: a 100 ppm rise of a bank is ~20 ns, below what a
                   // double holds at 1.7e9 s)
    const double off = raw - _base - static_cast<double>(_k) * _bank_s;
    _anchor = _k == 0 ? 0 : std::min(_anchor + _bank_s * 1e-4, off);
    double t = _anchor + static_cast<double>(_k) * _bank_s;
    if (_k++ > 0)
      t = std::max(t, _prev + _bank_s / 2);
    _prev = t;
    return _base + t;
  }

private:
  double _bank_s;
  bool _gapped;
  uint64_t _k = 0;
  double _base = 0, _anchor = 0, _prev = 0; // (_prev: the last stamp, relative to _base)
};

// A sweep on a shared clock (Receiver::sweep): slot n of the grid is [t0_utc + n*period_s, + period_s)
// on the system clock, and slot n is step n mod (centres) of pass n / (centres). Receivers given the same
// grid change step together, on any host whose clock is synchronised (chrony), so pass p of all of them
// covers the same seconds. pass is n / (centres) modulo 2^32 (a grid anchored at the epoch wraps it).
// A system clock step moves the steps with it. period_s 0: no grid (each step lasts its dwell, then the next one starts).
struct SweepGrid {
  double t0_utc = 0;  // s since the Unix epoch: slot 0 starts here
  double period_s = 0;
  // A grid start that leaves time to hand it out: the second after next.
  static double default_t0() { return std::floor(utc_now()) + 2; }
  // Pure: the slot a step started at utc should take. Slot n is taken if enough of it is left to listen
  // (more than gap_s + min_listen_s); else the next one, from its start. start_utc: when it starts (later
  // than utc only when it is the next slot). Before t0_utc: slot 0.
  int64_t slot_at(double utc, double gap_s, double min_listen_s, double *start_utc) const;
};

using BankSink = std::function<void(const uint8_t *bank, size_t bytes, const BankMeta &)>;

struct RxStatus {
  RxState state = RxState::Closed;
  uint64_t banks = 0, restarts = 0;
  int channel = 0, width = 20; // channel: the RF's centre channel (Receiver::channel_for), not the primary
  double centre_hz = 0, fs = 0;
  std::string error;     // last fault (cleared on a clean run start)
  std::string last_fault; // why the stream last restarted; kept until the next open (error is cleared
                          // ~100 ms later by the first clean bank, before a poll can read it)
  uint32_t gen = 0, cfg = 0; // run / settings generation of the current stream (as in BankMeta)
  bool running = false;  // the worker is alive (false after Lost/Error ended it, or stop())
  bool settling = false; // a settings change is waiting to be applied (the run above is about to end)
  bool gapped = false;   // the current run is gapped (BankMeta::gapped)
  double ship_max_us = 0; // the current run's slowest bank to ship (BankInfo::ship_us)
  unsigned start_retries = 0; // stream starts repeated because the first packet never came (issue #2)
  uint64_t reopens = 0;  // in-place re-opens after restarts kept failing
  // grid sweep steps whose first bank came after their slot had ended (restart slower than the slot's
  // listening time): dropped, the next slot taken; a count that keeps rising means a period too short
  uint64_t late_steps = 0;
  uint64_t drops = 0;    // banks dropped within runs instead of a restart (BankMeta::gap), as they happen
  uint64_t stale = 0;    // banks delivered stale (BankMeta::stale; a run's first two are not checked), since open()
  unsigned gain_retries = 0; // live-gain transfers the chip refused and the stream sent again (since open())
  unsigned rxdma_stalls = 0; // stream timeouts that found the RX-DMA stall (the C2H request left pending)
  uint64_t rxdma_pulses = 0; // RX DMA pulses the onboard program gave to free it, without a restart (StreamCfg::
                             // rxdma_pulse_us; added as each run ends)
  RxGaveUp gave_up = RxGaveUp::None; // why the worker ended for good (with state Lost / Error), else None
  int step = -1;         // sweep step of the current run (-1: not sweeping)
  uint32_t pass = 0;     // its sweep pass
};

class Receiver {
public:
  explicit Receiver(Logger_t log);
  ~Receiver();
  Receiver(const Receiver &) = delete;
  Receiver &operator=(const Receiver &) = delete;

  // Blocking (~5 s bring-up). Throws OpenError (not found / permission / busy) or runtime_error.
  // bus/port pick one of several identical adapters (port path as "1" or "1.2"; -1/"" = any).
  // sys_fd >= 0: open the adapter behind this usbfs fd (Android) instead of scanning (OpenOpts::sys_fd).
  void open(uint16_t pid, const RxSettings &initial = {}, int bus = -1, const std::string &port = {},
            int sys_fd = -1);
  void close(); // stop + release the adapter
  // The fastest rate the next opens may stream continuously (e.g. 2.5e6 for a host known to carry no more),
  // over what the link measures: faster ones are gapped. 0 (the default): what the link measures.
  void limit_continuous(double fs) { _limit_fs = fs; }
  bool is_open() const { return _open; }
  RxCaps caps() const { return _caps; }

  void start(BankSink sink); // worker thread; no-op if running (after Lost/Error: a new worker)
  void stop();               // joins the worker
  // Takes effect between stream runs. A change that leaves the hardware as it is (e.g. a frequency
  // inside the same 5 MHz synthesizer step) is recorded without restarting the stream. So is a change
  // of gain_db alone on an 8812BU that streams continuously at fixed gain, not sweeping: the stream
  // applies it while it runs, about 6 banks later (1.2 ms at 40 MS/s), and gen / cfg stay as they are
  // (BankMeta::igi tells which banks have it).
  void set(const RxSettings &s);
  RxSettings settings() const;
  RxStatus status() const;
  // Sweep: step through the hardware centres (Hz), one stream run of dwell_s per step, wrapping
  // around; the other settings (rate, width, gain) stay those of set(). Every run is a new gen and its
  // banks carry step/pass. An empty list stops the sweep (the stream returns to settings().freq). A new
  // list starts again at step 0, pass 0. A set() that changes the hardware restarts the current step.
  // On the 8812BU a step retunes with FastRetune where the width stays (Session::hop) and restarts with a
  // 2 ms drain (StreamCfg::drain_ms): about 21 ms without listening per step at 40 MS/s instead of ~86
  // (MEASURED, USB 3 on a good port, no gap: evidence/fast-retune/ on branch fast-retune-probe, PR #37).
  // gap_s: a pause with the chip idle between steps, on top of that. Back-to-back runs stalled the
  // 8812BU's RX DMA more often on one host port (LOG 2026-11-22: 5 stalls in 5 min without a gap, 2 with
  // 30 ms; that port is a known bad one); on a good port 1000 steps without a gap ran without a fault.
  // grid (period_s > 0): steps follow the shared clock instead of their dwell (dwell_s unused). A step is
  // tuned during the idle time before its slot, starts streaming at the slot's start and stops gap_s
  // before its end, so the gap stays; a step that cannot start in time (a fault, a settings change)
  // takes the rest of its slot if more than gap_s + 50 ms are left, else waits for the next slot. Slots
  // missed meanwhile are skipped: the step always follows the clock. Throws std::invalid_argument when
  // period_s is not longer than gap_s + 50 ms.
  void sweep(const std::vector<double> &centres, double dwell_s, double gap_s = 0, SweepGrid grid = {});
  bool sweeping() const;

  // Pure helpers (also used by tests and UIs).
  static double rate_of(int rate_sel) { return 80e6 / (1 << rate_sel); }
  // How many times a channel width divides the LA clock (FINDINGS "USB 2 bandwidth"; 8822B): 1 at 10 MHz,
  // 2 at 5 MHz. The LA's own rate_sel is then rate_sel - this.
  static int clk_shift(int width) { return width == 5 ? 2 : width == 10 ? 1 : 0; }
  static int width_of(const RxSettings &s, bool cu) {
    if (s.rate_sel == 0 && !cu)
      return 80;
    if (s.rate_sel > 2)
      return cu || !s.narrow ? 20 : s.rate_sel == 3 ? 10 : 5;
    if (!s.wide)
      return 20;
    // 8812BU at 20 MS/s: 40 MHz too, but not at the ends of 5 GHz, where the 40 MHz centres stop 10 MHz
    // short (18/231 against 16/233) and would leave the frequency at or past fs/2
    return s.rate_sel == 1 || (!cu && channel_for(s.freq, 40) == channel_for(s.freq, 20)) ? 40 : 20;
  }
  int lowest_rate_sel(const RxSettings &s) const {
    return s.allow_gapped ? std::min(_caps.min_rate_sel, _caps.gapped_min_rate_sel) : _caps.min_rate_sel;
  }
  // The settings as the hardware takes them (open() and set() apply this; check reach on the result).
  RxSettings normalized(RxSettings s) const {
    s.rate_sel = std::clamp(s.rate_sel, lowest_rate_sel(s), 5);
    s.gain_db = std::clamp(s.gain_db, 0.0, _caps.gain_max);
    return s;
  }
  // The hardware centre (Hz) for these settings; freq - centre_for is BankMeta::shift_hz.
  static double centre_for(const RxSettings &s, bool cu) { return centre_of(channel_for(s.freq, width_of(s, cu))); }
  // freq lies inside the captured band, centre_for +- fs/2 (outside: another frequency's signal, shifted).
  static bool in_reach(const RxSettings &s, bool cu) {
    return std::abs(s.freq - centre_for(s, cu)) <= rate_of(s.rate_sel) / 2 + 1;
  }
  // The band is the whole channel width (8812BU: the vendor BW40/80 RX DFIR) only where the rate carries
  // it; a 40 MHz channel at 20 MS/s gets the BW20 DFIR (+-10 MHz, dfir_for) at fixed gain so nothing aliases
  // into the band.
  static bool full_width(int width, int rate_sel) { return width >= 40 && rate_of(rate_sel) >= width * 1e6; }
  static bool full_width(const RxSettings &s, bool cu) { return full_width(width_of(s, cu), s.rate_sel); }
  // The 8812BU's RX DFIR (LaRingCfg::dfir): the channel's own set where the rate carries the whole width,
  // else BW20 (the vendor's set for 20 / 10 / 5 MHz too). Except with the chip AGC (CCA on) on a 40 MHz
  // channel: there the BW20 set freezes the LA (RxSettings::wide), so it keeps the channel's own set and
  // the band folds. Always written, never left to devourer, whose choice has changed under us before
  // (FINDINGS §4, OpenIPC/devourer#497).
  static int dfir_for(int width, int rate_sel, bool agc) {
    return full_width(width, rate_sel) || (agc && width >= 40) ? width : 20;
  }
  // The hardware centre channel (the RF's channel; 5 MHz grid) for a requested centre at a width, and
  // the primary 20 MHz channel + devourer ChannelOffset that put the centre there.
  struct Primary {
    int channel, offset;
  };
  static int channel_for(double freq, int width);
  static Primary primary_for(int centre, int width);
  static int centre_of_primary(int channel, int width, int offset); // primary_for's inverse
  static double centre_of(int centre); // Hz
  static int igi_for(double db, bool cu);
  static double gain_step(bool cu) { return cu ? 1.0 : 0.95; }
  static double gain_of(int igi, bool cu) { return (0x50 - igi) * gain_step(cu); } // the gain an IGI gives
  static double gain_max(bool cu) { return gain_of(0x1C, cu); }

private:
  void worker();
  void set_state(RxState s, const std::string &err = {}, RxGaveUp g = RxGaveUp::None);
  void reopen(); // worker thread only: a full re-open of the same adapter at the current channel

  OpenOpts _oo; // as opened (bus/port of the device that came up), for reopen()
  // The stream run for these settings follows _live_igi (StreamCfg::live_igi).
  // Not in a sweep: a step's banks keep one gain, as a set() restarts the step.
  bool live_gain(const RxSettings &x, bool sweeping) const {
    return !_caps.cu && !x.agc && x.rate_sel >= _caps.min_rate_sel && !sweeping;
  }

  Logger_t _log;
  std::unique_ptr<Session> _s;
  RxCaps _caps;
  mutable std::mutex _m; // settings, status strings
  RxSettings _set;
  uint32_t _gen = 0, _cfg = 0;
  std::chrono::steady_clock::time_point _last_change{};
  RxStatus _st;
  int _hw_channel = 0, _hw_width = 20;
  double _limit_fs = 0;
  std::vector<double> _sweep; // under _m: the sweep's centres (empty: none)
  double _dwell_s = 0, _gap_s = 0;
  SweepGrid _grid;
  size_t _sweep_step = 0;
  uint32_t _sweep_pass = 0, _sweep_id = 0; // _sweep_id: bumped by every sweep() call
  BankSink _sink;
  std::atomic<bool> _active{false}, _restart{false}, _open{false};
  std::atomic<int> _live_igi{0}; // IGI of _set.gain_db, for the running stream
  std::atomic<unsigned> _gain_retries{0}; // StreamCfg::gain_retries (RxStatus::gain_retries)
  std::thread _worker;
};

} // namespace wsdr
