# PCVRX

PCVRX is an analog 5.8 GHz FPV video receiver where the PC does the
decoding. A radio on USB tunes the channel and streams raw I/Q samples. The PC
demodulates the FM video, recovers sync, decodes colour, combines several
antennas or receivers when you have them, cleans up the picture and shows it
on the laptop screen or on Fat Shark HD3 goggles over HDMI.

## Receivers

| | Radio | Notes |
|---|---|---|
| **Main** | TP-Link Archer T3U Plus, or another RTL8812BU USB Wi-Fi adapter | One USB device, nothing to wire, two antennas combined before demodulation. Linux only for now. Setup: [host/wsdr/README.md](host/wsdr/README.md) |
| Backup | ESP32-C5 wired to an FX2LP (CY7C68013A) USB board | The C5 streams its I/Q and a sample clock over GPIO lanes into the FX2. Still supported, and the one to use on Windows. Wiring: [docs/HARDWARE.md](docs/HARDWARE.md) |

PCVRX is based on [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and
the C5VRX contributors, which showed that the C5's modem diagnostic bus can
carry receiver I/Q and turned that into a working receiver. See
[CREDITS.md](CREDITS.md) for what was adapted. The C5VRX site,
<https://twotoz.github.io/C5VRX/>, has the project write-up and the
community Discord invite.

## Status

Early but working on real hardware: both receivers decode NTSC colour video
from a real VTX. The Wi-Fi adapter is the main receiver and gets the new
work; the C5 and FX2 pair is kept working as the backup. Diversity between
several receivers and the HD3 path still need testing.

## Layout

| Path | What |
|---|---|
| `firmware/c5` | ESP32-C5 radio head (ESP-IDF 6.0.2): tuning, gain, lane routing, sample clock, serial console |
| `firmware/fx2` | FX2LP slave FIFO firmware (SDCC, libfx2), loaded into RAM by the host |
| `host/wsdr` | the Wi-Fi adapter bridge, a separate GPL-2.0-only program (Linux) |
| `host/crates/openvrx-core` | shared types: lane formats, video standards, line and frame records |
| `host/crates/openvrx-hw` | Wi-Fi adapter bridge, FX2 and C5 control, streaming, calibration, pairing |
| `host/crates/openvrx-dsp` | front end, FM demodulators, sync and time base correction, quality marks |
| `host/crates/openvrx-video` | diversity combiner, colour decoding, repair, deinterlacing, denoise |
| `host/crates/openvrx-format` | recording format, reader, replay, rolling buffer |
| `host/crates/openvrx-sim` | transmitter and channel simulator that writes recordings |
| `host/apps/openvrx` | the live receiver app (wgpu/egui) |
| `host/apps/openvrx-cli` | offline tools: inspect and decode recordings |
| `lab` | Python reference decoder and experiments |
| `tools` | flashing and console helpers |
| `docs` | protocol, hardware wiring, pinouts, recording format, usage |

## Getting started

With the Wi-Fi adapter (Linux), build the bridge and run its one-time setup
as described in [host/wsdr/README.md](host/wsdr/README.md), build the app
([docs/USAGE.md](docs/USAGE.md)), start it and pick Signal source: Wi-Fi
adapter in the Esc menu. The app starts on the C5 and FX2 until you do.

With the C5 and FX2: wiring for each lane layout is in [docs/HARDWARE.md](docs/HARDWARE.md) and
board pinouts in [docs/PINOUTS.md](docs/PINOUTS.md). Every command, for the
boards and the app, is in [docs/USAGE.md](docs/USAGE.md). The short version:

    # host (Windows, Rust GNU toolchain)
    cd host; . ..\tools\env.ps1
    cargo build --release -p openvrx

    # C5: build with ESP-IDF, flash with the helper (never plain idf.py flash on a running board)
    python tools\flash.py COM9
    python tools\c5cmd.py COM9 "tune 5880" "lanes 4x4top" "clk 9" save

    # run with only the FX2 on USB
    host\target\release\pcvrx.exe --lanes 4x4top --clk 9 --mhz 5880

## License

GPL-3.0-or-later, the same as C5VRX. See [LICENSE](LICENSE).
