# openvrx-wsdr: the Wi-Fi adapter source

OpenVRX's main receiver is a Realtek RTL8812BU USB Wi-Fi adapter (the
ESP32-C5 and FX2 pair is the backup): the TP-Link Archer T3U Plus
(`2357:0138`), T3U (`2357:012d`), T4U v3 (`2357:0115`) or any `0bda:b812` board. The
RTL8812CU / EU (`0bda:c812`, `0bda:a81a`) run the same code. The chip's
logic-analyser tap streams its raw 12-bit ADC samples of both antennas
(paths A and B) over USB, so one adapter is a two-antenna receiver with a
shared clock and LO. OpenVRX combines the two antennas before the FM
discriminator (maximal ratio) and decodes the result like a C5 receiver.

Pick it in the Esc menu (Signal source: Wi-Fi adapter) or in the settings
panel (Tab), which also has the sample rate, antennas, gain and polarity.

## Why a separate program

The adapter is driven by [wifi-sdr](https://github.com/snokvist/wifi-sdr)
and [devourer](https://github.com/OpenIPC/devourer), both GPL-2.0-only.
GPL-2.0-only code cannot be linked into OpenVRX, which is GPL-3.0-or-later.
So this folder builds `openvrx-wsdr`, a separate program (GPL-2.0-only, see
LICENSE), and the app runs it as a child process: commands on its stdin,
sample banks and status on its stdout (format at the top of
`src/openvrx_wsdr.cpp`), log lines on its stderr. When the app closes the
pipe, the bridge stops and frees the adapter.

Everything it builds from is in this folder; nothing is downloaded:

| Folder | What | License | Upstream commit |
|---|---|---|---|
| `third_party/wifi-sdr` | receive core (`src/`) and the streamer sources (`src/fw/*.S`) | GPL-2.0-only | `75aeff6c2ee4be40a54f2cd72a0d53f5dfd49943` |
| `third_party/devourer` | userspace driver: only the files the RTL8822B/C/E build uses | GPL-2.0-only | `aa669e87aee57629516e8daf8a09a2035e2151e2` |
| `third_party/libusb` | libusb core and Linux backend | LGPL-2.1-or-later | `v1.0.29` (`15a7ebb4d426c5ce196684347d2b7cafad862626`) |
| `fw/stream8822b.h`, `stream8822c.h` | the streamers, assembled (`fw/regen.sh`) | GPL-2.0-only | from the wifi-sdr sources above |

The vendored files are unmodified copies. `cmake/devourer-sources.cmake`
is devourer's own source list for this chip set, and `cmake/libusb-config.h`
replaces libusb's autotools configuration.

## Build

Needs CMake 3.21+ and a C++20 compiler (Linux only for now):

```sh
cmake -S host/wsdr -B host/wsdr/build
cmake --build host/wsdr/build -j 4
```

The app finds `host/wsdr/build/openvrx-wsdr` by itself (also next to the app
binary, on PATH, or wherever `OPENVRX_WSDR` points).

## One-time system setup (Linux)

```sh
sudo host/wsdr/setup-linux.sh          # undo: sudo host/wsdr/setup-linux.sh --remove
```

It installs a udev rule so your user can open the adapter, and blacklists
the kernel's `rtw88_8822bu` / `rtw88_8822cu` drivers, which would otherwise
claim the adapter at every plug (it is then not usable as a Wi-Fi card).
Other Wi-Fi hardware is not affected.

## Checks

```sh
host/wsdr/build/openvrx-wsdr --list    # adapters found, with "usb3": true/false
```

- **USB 3 is required.** 20 and 40 MS/s stream only over USB 3 (5 MS/s on
  USB 2, too narrow for video). The 8812BU comes up at USB 2 after a cold
  plug; the bridge switches it to USB 3 by itself (it re-enumerates, a few
  seconds) as the kernel driver does. If it stays at USB 2, the port or
  cable has no USB 3 lines, and the OSD says so.
- **20 or 40 MS/s.** 20 MS/s covers about 18 MHz and costs half the CPU;
  40 MS/s (the default) covers about 34 MHz and gives the cleaner picture
  (see "Tuning off the channel").
- **Polarity:** normal gives a correct picture on the T3U. If another
  adapter shows a negative, tick Polarity: Inverted.

## Tuning off the channel

The 8822B is a zero-IF receiver: whatever sits at its centre frequency
meets a DC-cancellation loop (a notch about 40 kHz wide) and some LO
leakage. Tuned straight onto an analog video channel, the FM carrier
crosses 0 Hz whenever the picture swings it there (saturated colours do),
the loop takes part of it, and its error beats against the carrier for a
few microseconds. On screen: herringbone stripes beside strong colours,
and fainter stripes on flat areas whose pitch changes with the shading.
An analog FPV receiver has no such notch, so its picture is clean.

So OpenVRX tunes the adapter below the channel, 5 MHz at 20 MS/s and
10 MHz at 40 MS/s (the hardware tunes in 5 MHz steps), and shifts the
samples back in software (`openvrx_hw::wsdr::lo_offset_hz`). The carrier
then never comes near the notch; at 40 MS/s the notch and the leakage end
up outside the DSP's channel filter altogether. At 20 MS/s the channel
sits 5 MHz from the edge of the captured band: the FM sidebands above
that are cut, the envelope C/N reading breaks down (it reads the cut as
noise), the adaptive video low-pass narrows and the picture loses some
detail; 40 MS/s has room on both sides. The bridge's log shows the
hardware centre, not the channel.

## Gain

The chip's own AGC is Wi-Fi's: it acts on Wi-Fi packets and leaves an
analog FPV signal at its starting gain. Then a VTX within a metre or two
overloads the analog stages before the ADC (FM clicks, seen as speckles all
over the picture) while a far one sits a few ADC steps above zero. So the
bridge always runs at a fixed gain, and with AGC ticked OpenVRX moves it
itself (`apps/openvrx/src/backend/wifi_gain.rs`): once per field or two it
looks at the stronger antenna's level and changes the gain when that leaves
a wide band, set below the level where the analog stages compress. The
8812BU applies a new gain without restarting its stream. The OSD shows the
gain in use ("AGC 18dB"). Untick AGC to set a fixed gain by hand.

## Combining the two antennas

Both antennas are sampled by one clock and one LO, so they differ only by
a fixed skew and by each antenna's gain, phase and noise. The combiner
(`host/crates/openvrx-dsp/src/twopath.rs`) measures the skew itself, to a
fraction of a sample (wifi-sdr saw path B early by about 146 ns on an
8812BU, 2.9 samples at 20 MS/s; summing without lining that up is worse
than either antenna alone), then weights the antennas by maximal ratio
before the FM discriminator. The OSD shows each antenna's C/N, the weights
and the skew.

## Raw recording

Record (R) keeps both antennas: antenna A as receiver 0 and B as
receiver 1 of the recording, each in the 8x8 word format (8 bits per I and
Q, after the DC removal, before combining). That is 80 MB/s at 20 MS/s and
160 MB/s at 40 MS/s, about 290 GB an hour at 20 MS/s. Each antenna is scaled
by a power of two so its level fills the 8 bits; the changes of that scale
and the adapter's tuning offset are events in the recording, and
`openvrx-cli` (`decode`, `score`, `timeline`, `lines`) undoes them and
combines the antennas again, so a replay matches the live picture. Changes
of the adapter's own gain are logged too (`wifi_gain`). The format is
described in `openvrx_hw::wsdr::rec`.
