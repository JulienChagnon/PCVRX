// SPDX-License-Identifier: GPL-2.0-only
#include "session.h"

#include <cstdio>
#include <stdexcept>

#include "UsbOpen.h"
#include "WiFiDriver.h"

namespace wsdr {

// Whether the link is SuperSpeed. libusb asks the kernel, and for a device opened from an fd (Android) it can only
// do so with USBDEVFS_GET_SPEED, which older kernels lack (an LG G7+ ThinQ on Android 10, kernel 4.9): the speed
// comes back unknown. Taken as USB 2, a SuperSpeed link got 4096-byte EP0 block writes (Reg's USB 2 size), which the
// chip stalls: LIBUSB_ERROR_PIPE at the streamer's first block, at every start. The descriptors tell it then: a bulk
// endpoint's packets are 1024 bytes only at SuperSpeed (512 at high speed), and a USB 3 device reports bcdUSB 0x0300
// or above only while it runs at SuperSpeed (0x0210 at high speed). (request_usb3_fd is not affected: the USB 3
// switch asks the chip itself, register 0xff.)
static bool superspeed_link(libusb_device_handle *h) {
  libusb_device *d = libusb_get_device(h);
  const int sp = libusb_get_device_speed(d);
  if (sp != LIBUSB_SPEED_UNKNOWN)
    return sp >= LIBUSB_SPEED_SUPER;
  const int mps = libusb_get_max_packet_size(d, 0x84); // the bulk-IN the streams read
  libusb_device_descriptor dd{};
  const bool ss = mps > 0 ? mps >= 1024 : libusb_get_device_descriptor(d, &dd) == 0 && dd.bcdUSB >= 0x0300;
  std::fprintf(stderr, "session: the kernel does not give the link speed; USB %d from the descriptors "
                       "(bulk-IN packets %d)\n", ss ? 3 : 2, mps);
  return ss;
}

static ChannelWidth_t width_of(int bw) {
  switch (bw) {
  case 40: return CHANNEL_WIDTH_40;
  case 80: return CHANNEL_WIDTH_80;
  case 5: return CHANNEL_WIDTH_5;   // devourer's narrowband re-clock; was silently 20 MHz
  case 10: return CHANNEL_WIDTH_10;
  default: return CHANNEL_WIDTH_20;
  }
}

// offset: devourer ChannelOffset at 40/80 MHz (1: the centre above the primary, +2 / +6 channels)
static SelectedChannel selected(int channel, int bw, int offset) {
  return SelectedChannel{.Channel = static_cast<uint8_t>(channel),
                         .ChannelOffset = static_cast<uint8_t>(bw <= 20 ? 0 : offset),
                         .ChannelWidth = width_of(bw)};
}

// The 5 / 10 MHz widths divide the LA clock; only the 8822B streamer follows that (StreamCfg::clk_shift).
static void check_width(bool j3, int bw) {
  if (j3 && (bw == 5 || bw == 10))
    throw std::invalid_argument("5 / 10 MHz widths: RTL8822B only");
}

Session::Session(Logger_t logger) : _log(std::move(logger)), _s(_log) {}

Session::~Session() {
  _reg.reset();
  _s.close();
}

void Session::open(const OpenOpts &o) {
  if (!o.pid)
    throw std::invalid_argument("pid required");
  _j3 = jaguar3_pid(o.pid);
  check_width(_j3, o.bw);
  libusb_context *ctx = nullptr;
#ifdef __ANDROID__
  // no bus scan (the app may only touch the device it was granted). Process-wide in libusb: fine in an
  // Android app, which opens by fd only; a desktop build keeps discovery (wrapping an fd works with it).
  // It reaches a context made by libusb_init(&ctx) from libusb 1.0.27 on (kepyur builds libusb's own tree).
  if (o.sys_fd >= 0)
    libusb_set_option(nullptr, LIBUSB_OPTION_NO_DEVICE_DISCOVERY);
#endif
  if (libusb_init(&ctx) < 0)
    throw std::runtime_error("libusb_init failed");
  _s.adopt_context(ctx);
  libusb_device_handle *h = nullptr;
  if (o.sys_fd >= 0) {
    const int rc = libusb_wrap_sys_device(ctx, static_cast<intptr_t>(o.sys_fd), &h);
    if (rc != 0)
      throw OpenError(OpenError::Other, std::string("libusb_wrap_sys_device: ") + libusb_error_name(rc));
    libusb_device_descriptor d{};
    if (libusb_get_device_descriptor(libusb_get_device(h), &d) != 0 ||
        !usb_id_matches(o.vid, o.pid, d.idVendor, d.idProduct)) {
      libusb_close(h);
      throw OpenError(OpenError::NotFound, "the fd is not the requested adapter");
    }
  } else {
    libusb_device **list = nullptr;
    const ssize_t n = libusb_get_device_list(ctx, &list);
    int rc = LIBUSB_ERROR_NOT_FOUND;
    for (ssize_t i = 0; i < n && rc == LIBUSB_ERROR_NOT_FOUND; i++) {
      libusb_device_descriptor d{};
      if (libusb_get_device_descriptor(list[i], &d) != 0 || !usb_id_matches(o.vid, o.pid, d.idVendor, d.idProduct))
        continue;
      if (o.bus >= 0 && libusb_get_bus_number(list[i]) != o.bus)
        continue;
      if (!o.port.empty()) {
        uint8_t ports[8];
        const int np = libusb_get_port_numbers(list[i], ports, sizeof ports);
        std::string p;
        for (int k = 0; k < np; k++)
          p += (k ? "." : "") + std::to_string(ports[k]);
        if (p != o.port)
          continue;
      }
      rc = libusb_open(list[i], &h);
    }
    if (list)
      libusb_free_device_list(list, 1);
    if (rc == LIBUSB_ERROR_NOT_FOUND)
      throw OpenError(OpenError::NotFound, "adapter not found");
    if (rc == LIBUSB_ERROR_ACCESS)
      throw OpenError(OpenError::Permission, "permission denied opening the adapter (udev rule missing?)");
    if (rc != 0)
      throw OpenError(OpenError::Other, std::string("libusb_open: ") + libusb_error_name(rc));
  }
  std::shared_ptr<devourer::UsbDeviceLock> lock;
  // (never a USB reset on a granted fd: it can re-enumerate the device and invalidate the fd)
  if (devourer::claim_interface_then_reset(h, devourer::find_wifi_interface(h), _log, o.reset && o.sys_fd < 0,
                                           lock) != 0) {
    _s.adopt_handle(h);
    throw OpenError(OpenError::Busy, "claim failed (adapter busy?)");
  }
  _s.adopt_handle(h);
  _s.adopt_lock(lock);
  _ss = superspeed_link(h);

  devourer::DeviceConfig cfg;
  cfg.tuning.thermal_track = o.thermal_track;
  _thermal = o.thermal_track;
  // Jaguar3 (8822C/E): devourer starts a coex/phydm runtime thread after bring-up that keeps a bulk-IN
  // read posted (it steals C2H packets from our reader) and rewrites DIG/IGI every ~2 s. All wifi-sdr
  // users own bulk-IN and want fixed gain. The switch (tuning.j3_runtime_thread, OpenIPC/devourer#498)
  // is required: the pinned devourer (external/devourer) has it, and a build without it must fail.
  cfg.tuning.j3_runtime_thread = false;
  WiFiDriver driver(_log);
  auto dev = driver.CreateRadio(h, ctx, lock, cfg);
  if (!dev)
    throw std::runtime_error("CreateRadio failed");
  _s.adopt_device(std::move(dev));
  _chip = radio()->GetAdapterCaps().chip_name;
  radio()->InitWrite(selected(o.channel, o.bw, o.offset));
  _bw = o.bw;
  _offset = o.offset;
  // Before any streamer runs (host register traffic is only safe then). The 8822C reads it with an efuse
  // walk; devourer folds a failed walk into false.
  uint8_t m[6];
  _mac.clear();
  if (radio()->GetPermanentMacAddress(m)) {
    char t[18];
    std::snprintf(t, sizeof t, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
    _mac = t;
  }
  _reg = std::make_unique<Reg>(h, _ss);
}

void Session::tune(int channel, int bw, int offset) {
  check_width(_j3, bw);
  _bw = _offset = -1; // (until it has gone through)
  radio()->SetMonitorChannel(selected(channel, bw, offset)); // (devourer re-latches the 8822B's RF18 on a width change: OpenIPC/devourer#582)
  _bw = bw;
  _offset = offset;
}

void Session::hop(int channel, int bw, int offset) {
  if (bw != _bw || offset != _offset || !radio()->GetAdapterCaps().fastretune_ok)
    return tune(channel, bw, offset);
  _bw = _offset = -1;
  radio()->FastRetune(static_cast<uint8_t>(channel), true);
  _bw = bw;
  _offset = offset;
}

} // namespace wsdr
