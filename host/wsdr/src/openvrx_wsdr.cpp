// SPDX-License-Identifier: GPL-2.0-only
//
// openvrx-wsdr: an RTL8812BU / CU / EU Wi-Fi adapter as a raw I/Q receiver
// for OpenVRX, through wifi-sdr's Receiver (which uses devourer for the chip
// bring-up). OpenVRX starts this program and talks to it over pipes:
//
//   stdin   text commands, one per line:
//             tune MHZ          retune (MHz, may be fractional)
//             gain auto|DB      chip AGC, or a fixed gain in dB
//             quit              stop and exit (end of stdin does the same)
//   stdout  binary frames (below): sample banks and status
//   stderr  human-readable log lines
//
// An RTL8812BU is switched to USB 3 for the stream (20 and 40 MS/s need it)
// and parked back at USB 2 on exit (quit, end of stdin, SIGINT, SIGTERM;
// --keep-usb3 skips it). An idle SuperSpeed link radiates broadband noise
// around 2.4 GHz that can swamp a 2.4 GHz mouse or keyboard receiver nearby.
// A SIGKILL or crash leaves the adapter at USB 3: `openvrx-wsdr --park`
// parks every idle RTL8812BU found at USB 3.
//
// Frame: a 64-byte little-endian header, then `payload` bytes.
//    0 u32 magic   0x5357564f ("OVWS")
//    4 u16 version 1
//    6 u16 kind    1 = sample bank, 2 = status (JSON text)
//    8 u32 payload bytes
//   12 u32 gen     stream run (changes on every restart: reset DSP state)
//   16 u64 seq     bank number within the run (gaps = banks dropped here,
//                  by the bridge, by wifi-sdr when the host read them too
//                  late, or not sent because the chip shipped them stale)
//   24 f64 fs      sample rate, Hz
//   32 f64 centre  hardware centre frequency, Hz
//   40 f64 shift   requested frequency minus centre, Hz (shift the samples
//                  by -shift to bring the requested frequency to 0 Hz)
//   48 f32 gain_db fixed gain of this bank; < 0: chip AGC or changing
//   52 u32 flags   bit 0: gapped banks (not continuous), bit 1: 8822C/E
//                  word layout, bit 2: path B present
//   56 u64 dropped banks dropped so far because the reader was too slow
// A bank's payload is the adapter's own logic-analyser words, 8 bytes per
// sample, unchanged: path A I and Q are 12-bit two's complement fields at
// bits 0 and 12; path B at bits 24 and 36 (8822B), or Q at 32 and I at 44
// (8822C/E).
//
// The bank callback runs on libusb's event thread, which must never wait:
// it copies into a queue and a writer thread does the (blocking) pipe writes.
// When the queue is full the bank is dropped and counted.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <iostream>
#include <libusb.h>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "receiver.h"
#include "usbmode.h"

namespace {

constexpr uint32_t kMagic = 0x5357564f;
constexpr uint16_t kVersion = 1;
constexpr uint16_t kKindBank = 1, kKindStatus = 2;
constexpr size_t kHeader = 64;
// Banks held for the writer: 256 x 64 KiB = 16 MiB, 0.4 s at 40 MS/s.
constexpr size_t kQueueBanks = 256;

int g_out = -1; // the real stdout (fd 1 is pointed at stderr)
std::atomic<bool> g_quit{false};
static_assert(std::atomic<bool>::is_always_lock_free, "g_quit is set from a signal handler");

void on_signal(int) { g_quit = true; }

void log(const std::string &s) {
  std::fprintf(stderr, "openvrx-wsdr: %s\n", s.c_str());
  std::fflush(stderr);
}

template <class T> void put(uint8_t *h, size_t at, T v) { std::memcpy(h + at, &v, sizeof v); }

bool write_all(const uint8_t *p, size_t n) {
  while (n > 0) {
    const ssize_t w = ::write(g_out, p, n);
    if (w < 0) {
      if (errno == EINTR)
        continue;
      return false;
    }
    p += w;
    n -= static_cast<size_t>(w);
  }
  return true;
}

struct Bank {
  std::vector<uint8_t> data;
  wsdr::BankMeta meta;
};

// Bank queue between the libusb thread and the writer.
class Queue {
public:
  // Called from the libusb event thread: never blocks for long.
  void push(const uint8_t *b, size_t n, const wsdr::BankMeta &m) {
    std::unique_lock<std::mutex> l(_m);
    // A stale bank still holds part of the ring's previous contents (and
    // the on-chip program's own words): not sent, so its seq is a gap and
    // OpenVRX treats it as a lost bank (counted in the receiver's status).
    if (m.stale)
      return;
    if (_q.size() >= kQueueBanks) {
      _dropped++;
      return;
    }
    Bank bank;
    if (!_free.empty()) {
      bank.data = std::move(_free.back());
      _free.pop_back();
    }
    bank.data.assign(b, b + n);
    bank.meta = m;
    _q.push_back(std::move(bank));
    l.unlock();
    _cv.notify_one();
  }
  // Waits up to `ms` for a bank.
  std::optional<Bank> pop(int ms) {
    std::unique_lock<std::mutex> l(_m);
    if (!_cv.wait_for(l, std::chrono::milliseconds(ms), [&] { return !_q.empty(); }))
      return std::nullopt;
    Bank b = std::move(_q.front());
    _q.pop_front();
    return b;
  }
  void recycle(std::vector<uint8_t> &&v) {
    std::lock_guard<std::mutex> l(_m);
    if (_free.size() < 16)
      _free.push_back(std::move(v));
  }
  uint64_t dropped() const {
    std::lock_guard<std::mutex> l(_m);
    return _dropped;
  }

private:
  mutable std::mutex _m;
  std::condition_variable _cv;
  std::deque<Bank> _q;
  std::vector<std::vector<uint8_t>> _free;
  uint64_t _dropped = 0;
};

bool write_bank(const Bank &b, uint64_t dropped) {
  uint8_t h[kHeader] = {};
  const wsdr::BankMeta &m = b.meta;
  put<uint32_t>(h, 0, kMagic);
  put<uint16_t>(h, 4, kVersion);
  put<uint16_t>(h, 6, kKindBank);
  put<uint32_t>(h, 8, static_cast<uint32_t>(b.data.size()));
  put<uint32_t>(h, 12, m.gen);
  put<uint64_t>(h, 16, m.seq);
  put<double>(h, 24, m.fs);
  put<double>(h, 32, m.centre_hz);
  put<double>(h, 40, m.shift_hz);
  put<float>(h, 48, static_cast<float>(m.gain_db));
  const uint32_t flags = (m.gapped ? 1u : 0u) | (m.cu ? 2u : 0u) | (m.paths >= 2 ? 4u : 0u);
  put<uint32_t>(h, 52, flags);
  put<uint64_t>(h, 56, dropped);
  return write_all(h, kHeader) && write_all(b.data.data(), b.data.size());
}

std::string json_escape(const std::string &s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
      o += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      o += ' ';
    } else {
      o += c;
    }
  }
  return o;
}

bool write_status(const std::string &json) {
  uint8_t h[kHeader] = {};
  put<uint32_t>(h, 0, kMagic);
  put<uint16_t>(h, 4, kVersion);
  put<uint16_t>(h, 6, kKindStatus);
  put<uint32_t>(h, 8, static_cast<uint32_t>(json.size()));
  return write_all(h, kHeader) && write_all(reinterpret_cast<const uint8_t *>(json.data()), json.size());
}

struct Found {
  uint16_t vid, pid, rtl_pid;
  int bus;
  std::string port;
  int speed; // libusb_speed
};

// Supported adapters on the bus (Realtek ids and the OEM aliases).
std::vector<Found> scan() {
  std::vector<Found> out;
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) != 0)
    return out;
  libusb_device **list = nullptr;
  const ssize_t n = libusb_get_device_list(ctx, &list);
  for (ssize_t i = 0; i < n; i++) {
    libusb_device_descriptor d{};
    if (libusb_get_device_descriptor(list[i], &d) != 0)
      continue;
    const uint16_t rtl = wsdr::realtek_pid(d.idVendor, d.idProduct);
    if (rtl != wsdr::kPid8812bu && !wsdr::jaguar3_pid(rtl))
      continue;
    uint8_t ports[8];
    const int np = libusb_get_port_numbers(list[i], ports, sizeof ports);
    std::string path;
    for (int k = 0; k < np; k++)
      path += (k ? "." : "") + std::to_string(ports[k]);
    out.push_back({d.idVendor, d.idProduct, rtl, libusb_get_bus_number(list[i]), path,
                   libusb_get_device_speed(list[i])});
  }
  if (list)
    libusb_free_device_list(list, 1);
  libusb_exit(ctx);
  return out;
}

std::string found_json(const Found &f) {
  char b[200];
  std::snprintf(b, sizeof b, "{\"vid\":\"%04x\",\"pid\":\"%04x\",\"chip_pid\":\"%04x\",\"bus\":%d,\"port\":\"%s\",\"usb3\":%s}",
                f.vid, f.pid, f.rtl_pid, f.bus, f.port.c_str(), f.speed >= LIBUSB_SPEED_SUPER ? "true" : "false");
  return b;
}

struct Options {
  double mhz = 5800;
  int rate_msps = 20;
  double gain_db = -1; // < 0: chip AGC
  bool usb3 = true;
  bool keep_usb3 = false; // leave the adapter at USB 3 on exit (back-to-back starts)
  int depth = 0;
  bool list = false;
  bool park = false;
};

int rate_sel_of(int msps) {
  switch (msps) {
  case 40: return 1;
  case 20: return 2;
  case 10: return 3;
  case 5: return 4;
  default: return 2;
  }
}

void usage() {
  std::fprintf(stderr,
               "usage: openvrx-wsdr [--mhz F] [--rate 20|40] [--gain auto|DB] [--no-usb3] [--keep-usb3] [--depth N]\n"
               "       openvrx-wsdr --list\n"
               "       openvrx-wsdr --park   (switch idle RTL8812BU adapters back to USB 2)\n"
               "Streams frames on stdout (see the source header); commands on stdin: tune MHZ, gain auto|DB, quit.\n");
}

bool parse(int argc, char **argv, Options &o) {
  for (int i = 1; i < argc; i++) {
    const std::string a = argv[i];
    const auto next = [&]() -> std::string {
      if (i + 1 >= argc)
        throw std::runtime_error(a + " needs a value");
      return argv[++i];
    };
    if (a == "--mhz")
      o.mhz = std::stod(next());
    else if (a == "--rate")
      o.rate_msps = std::stoi(next());
    else if (a == "--gain") {
      const std::string g = next();
      o.gain_db = g == "auto" ? -1 : std::stod(g);
    } else if (a == "--no-usb3")
      o.usb3 = false;
    else if (a == "--keep-usb3")
      o.keep_usb3 = true;
    else if (a == "--park")
      o.park = true;
    else if (a == "--depth")
      o.depth = std::stoi(next());
    else if (a == "--list")
      o.list = true;
    else {
      usage();
      return false;
    }
  }
  return true;
}

// Switches an 8822B that came up at USB 2 to USB 3 and waits for it to come
// back. Returns the adapter to open.
Found ensure_usb3(Found f) {
  if (f.speed >= LIBUSB_SPEED_SUPER || f.rtl_pid != wsdr::kPid8812bu)
    return f;
  std::string detail;
  const auto r = wsdr::request_usb3(f.rtl_pid, f.bus, f.port, &detail);
  log(std::string("USB 3 switch: ") + wsdr::usb3_switch_name(r) + (detail.empty() ? "" : " (" + detail + ")"));
  if (r != wsdr::Usb3Switch::Requested)
    return f;
  // The chip re-enumerates on the SuperSpeed root hub (another bus number).
  for (int k = 0; k < 40 && !g_quit; k++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    for (const Found &g : scan())
      if (g.rtl_pid == f.rtl_pid && g.speed >= LIBUSB_SPEED_SUPER) {
        log("adapter back at USB 3 on bus " + std::to_string(g.bus) + " port " + g.port);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        return g;
      }
  }
  log("adapter did not come back at USB 3 (USB 2 port or cable?): staying at USB 2");
  for (const Found &g : scan())
    if (g.rtl_pid == f.rtl_pid)
      return g;
  return f;
}

// Switches an RTL8812BU at USB 3 back to USB 2 (it re-enumerates there, radio
// off, until the next start switches it up again). Leaves it alone when another
// program holds it: the switch claims interface 0 and gives up if that fails.
void park_usb2(const Found &f) {
  if (f.rtl_pid != wsdr::kPid8812bu || f.speed < LIBUSB_SPEED_SUPER)
    return;
  std::string detail;
  const auto r = wsdr::request_usb2(f.rtl_pid, f.bus, f.port, &detail);
  log("park at USB 2 (bus " + std::to_string(f.bus) + " port " + f.port + "): " + wsdr::usb3_switch_name(r) +
      (detail.empty() ? "" : " (" + detail + ")"));
}

} // namespace

int main(int argc, char **argv) {
  // The binary stream goes to a private copy of stdout; fd 1 now points at
  // stderr, so library output (devourer's event lines) cannot corrupt it.
  g_out = ::dup(STDOUT_FILENO);
  ::dup2(STDERR_FILENO, STDOUT_FILENO);
  std::signal(SIGPIPE, SIG_IGN);
  // Stop cleanly on Ctrl+C / kill, so the adapter is released and parked.
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  Options o;
  try {
    if (!parse(argc, argv, o))
      return 2;
  } catch (const std::exception &e) {
    log(e.what());
    usage();
    return 2;
  }

  auto adapters = scan();
  if (o.list) {
    for (const Found &f : adapters) {
      const std::string j = found_json(f) + "\n";
      write_all(reinterpret_cast<const uint8_t *>(j.data()), j.size());
    }
    return 0;
  }
  if (o.park) {
    for (const Found &f : adapters)
      park_usb2(f);
    return 0;
  }
  if (adapters.empty()) {
    write_status("{\"state\":\"Error\",\"error\":\"no supported Wi-Fi adapter on USB (RTL8812BU/CU/EU)\"}");
    log("no supported Wi-Fi adapter on USB");
    return 3;
  }
  Found f = adapters.front();
  log("adapter " + found_json(f));
  const int want_sel = rate_sel_of(o.rate_msps);
  if (o.usb3 && want_sel <= 2)
    f = ensure_usb3(f);

  auto logger = std::make_shared<Logger>();
  logger->set_level(Logger::Level::Info);
  logger->events().configure(stderr);
  wsdr::Receiver rx(logger);
  wsdr::RxSettings s;
  s.freq = o.mhz * 1e6;
  s.rate_sel = want_sel;
  s.wide = true;
  s.agc = o.gain_db < 0;
  s.gain_db = o.gain_db < 0 ? 30 : o.gain_db;
  s.depth = o.depth;
  try {
    rx.open(f.rtl_pid, s, f.bus, f.port);
  } catch (const wsdr::OpenError &e) {
    const char *hint = e.kind == wsdr::OpenError::Permission ? " (install the udev rule: host/wsdr/setup-linux.sh)"
                       : e.kind == wsdr::OpenError::Busy     ? " (the kernel rtw88 driver or another program holds it)"
                                                             : "";
    write_status(std::string("{\"state\":\"Error\",\"error\":\"") + json_escape(e.what()) + json_escape(hint) + "\"}");
    log(std::string("open: ") + e.what() + hint);
    return 4;
  } catch (const std::exception &e) {
    write_status(std::string("{\"state\":\"Error\",\"error\":\"") + json_escape(e.what()) + "\"}");
    log(std::string("open: ") + e.what());
    return 4;
  }
  const wsdr::RxCaps caps = rx.caps();
  std::string note;
  if (want_sel < caps.min_rate_sel) {
    note = "USB 2 link: only " + std::to_string(static_cast<int>(wsdr::Receiver::rate_of(caps.min_rate_sel) / 1e6)) +
           " MS/s, too narrow for analog video; use a USB 3 port and cable";
    log(note);
    s.rate_sel = caps.min_rate_sel;
    rx.set(s);
  }
  log("opened " + caps.chip + (caps.superspeed ? " at USB 3" : " at USB 2") + ", " + std::to_string(caps.paths) +
      " paths, gain 0.." + std::to_string(caps.gain_max) + " dB");

  Queue queue;
  rx.start([&queue](const uint8_t *b, size_t n, const wsdr::BankMeta &m) { queue.push(b, n, m); });

  // Writer: banks as they come, status once a second.
  std::thread writer([&] {
    auto last = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    while (!g_quit) {
      if (auto b = queue.pop(50)) {
        if (!write_bank(*b, queue.dropped())) {
          g_quit = true; // the reader went away
          break;
        }
        queue.recycle(std::move(b->data));
      }
      const auto now = std::chrono::steady_clock::now();
      if (now - last >= std::chrono::seconds(1)) {
        last = now;
        const wsdr::RxStatus st = rx.status();
        const wsdr::RxSettings cur = rx.settings();
        std::ostringstream j;
        j << "{\"state\":\"" << wsdr::rx_state_name(st.state) << "\",\"chip\":\"" << json_escape(caps.chip)
          << "\",\"usb3\":" << (caps.superspeed ? "true" : "false") << ",\"paths\":" << caps.paths
          << ",\"fs\":" << st.fs << ",\"centre_hz\":" << st.centre_hz << ",\"freq_hz\":" << cur.freq
          << ",\"agc\":" << (cur.agc ? "true" : "false") << ",\"gain_db\":" << cur.gain_db
          << ",\"gain_max\":" << caps.gain_max << ",\"banks\":" << st.banks << ",\"restarts\":" << st.restarts
          << ",\"reopens\":" << st.reopens << ",\"dropped\":" << queue.dropped()
          << ",\"late_drops\":" << st.drops << ",\"stale\":" << st.stale
          << ",\"rxdma_pulses\":" << st.rxdma_pulses << ",\"gain_retries\":" << st.gain_retries
          << ",\"gave_up\":\"" << wsdr::rx_gave_up_name(st.gave_up) << "\",\"error\":\""
          << json_escape(st.error) << "\",\"last_fault\":\"" << json_escape(st.last_fault) << "\",\"note\":\""
          << json_escape(note) << "\"}";
        if (!write_status(j.str())) {
          g_quit = true;
          break;
        }
        if (st.state == wsdr::RxState::Lost || st.state == wsdr::RxState::Error) {
          log(std::string("receiver ") + wsdr::rx_state_name(st.state) + ": " + st.error);
          g_quit = true;
        }
      }
    }
  });

  // Commands. End of stdin (OpenVRX closed or died) stops everything.
  std::thread reader([&] {
    std::string line;
    while (!g_quit && std::getline(std::cin, line)) {
      std::istringstream in(line);
      std::string cmd;
      in >> cmd;
      try {
        if (cmd == "tune") {
          double mhz = 0;
          in >> mhz;
          if (mhz < 2300 || mhz > 6100)
            throw std::runtime_error("frequency out of range");
          wsdr::RxSettings n = rx.settings();
          n.freq = mhz * 1e6;
          rx.set(n);
          log("tune " + std::to_string(mhz) + " MHz");
        } else if (cmd == "gain") {
          std::string g;
          in >> g;
          wsdr::RxSettings n = rx.settings();
          n.agc = g == "auto";
          if (!n.agc)
            n.gain_db = std::stod(g);
          rx.set(n);
          log("gain " + g);
        } else if (cmd == "quit") {
          break;
        } else if (!cmd.empty()) {
          log("unknown command: " + line);
        }
      } catch (const std::exception &e) {
        log("command '" + line + "': " + e.what());
      }
    }
    g_quit = true;
  });

  writer.join();
  g_quit = true;
  rx.stop();
  rx.close();
  if (!o.keep_usb3)
    park_usb2(Found{f.vid, f.pid, f.rtl_pid, f.bus, f.port, caps.superspeed ? LIBUSB_SPEED_SUPER : f.speed});
  // The reader may sit in getline: stdin is the parent's, nothing to clean up.
  reader.detach();
  log("stopped");
  std::_Exit(0);
}
