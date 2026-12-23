# Using OpenVRX: commands for every board and the app

The app is `pcvrx`; the offline and bench tool is `openvrx-cli`. Build first
(once, and after code changes).

Linux, from the repo root (`bash tools/bench/setup-fedora.sh` installs the
build tools and udev rules on Fedora):

    cd host
    cargo build --release -p openvrx -p openvrx-cli
    cargo build --release -p openvrx-hw --examples

Windows, in PowerShell, with the repo at `D:\SOFTWARE DEV\OpenVRX`:

    cd "D:\SOFTWARE DEV\OpenVRX\host"; . ..\tools\env.ps1
    cargo build --release -p openvrx -p openvrx-cli; cargo build --release -p openvrx-hw --examples

Built programs land in `host/target/release/` (the app and `openvrx-cli`)
and `host/target/release/examples/` (the FX2 tools). If `CARGO_TARGET_DIR`
is set, they land there instead.

The board commands below are written for Windows. On Linux drop `.exe`, use
`/` in paths, `python3` for `& $py`, and `/dev/ttyACM0` for `COM9`.

## The receiver app

With the Wi-Fi adapter, the main receiver (Linux only; bridge build and
one-time setup in `host/wsdr/README.md`):

    host/target/release/pcvrx --mhz 5880

Then pick Signal source: Wi-Fi adapter in the Esc menu. Here `--mhz` tunes
the adapter; `--lanes`, `--clk` and `--control` are for the C5 and FX2 only.

On weak NTSC signals the T3U path reads the colour straight from the I/Q,
because the filters that keep the picture watchable remove it from the
video. This is on by default at 40 MS/s and does nothing on strong signals.
Set `OPENVRX_WEAK_COLOUR=0` before launch to compare without it (for CLI
replay, `"weak_colour": false` in `OPENVRX_DSP_JSON`). PAL and the C5 are not
covered.

For the T3U at 40 MS/s, set `OPENVRX_SPLIT_CHROMA=1` in the environment
before launch to try separate colour recovery. It is experimental and off
by default. Unset it to return to normal operation. For CLI replay, add
`"split_chroma": true` to the `OPENVRX_DSP_JSON` object. This requires
adaptive video filtering and a past-only deinterlacer. The line export
continues to report the primary composite signal.

With the C5 and FX2, the backup, on Linux and on Windows:

    host/target/release/pcvrx --lanes 4x4top --clk 9 --mhz 5880
    & "D:\SOFTWARE DEV\OpenVRX\host\target\release\pcvrx.exe" --lanes 4x4top --clk 9 --mhz 5880

Only the FX2 goes on the PC's USB (FX2-only, the default). The C5 runs on
its own power with the settings it saved, so tell the app what those are:

| Option | Meaning |
|---|---|
| `--lanes PRESET` | lane layout the C5 saved: 8x8, 7x7, 6x6, 5x5, 4x4top, 4x4fine, 4x4ultra |
| `--clk DIV` | sample clock divider the C5 saved: 6 (40 MS/s), 9 (26.67), 12 (20), 18 (13.33) |
| `--mhz MHZ` | channel: tunes the Wi-Fi adapter, or the C5 with `--control c5`; in FX2-only mode it is the C5's saved channel, for the OSD and recordings only (the app cannot read it) |
| `--control c5` | the C5 console is on USB too: the app tunes, sets gain, calibrates the sampling phase |
| `--hd3` | Fat Shark HD3 mode: fullscreen, 5:3 geometry, goggle-safe OSD |
| `--fullscreen` | start fullscreen |
| `--layout 1\|2\|4` | number of views |
| `--present immediate\|mailbox\|fifo` | swap chain mode (latency vs tearing) |
| `--source test` | built-in test patterns, no hardware |
| `--run-for SECONDS` | run, print latency statistics, exit |
| `--settings PATH` | settings file (default `$HOME/.config/openvrx/settings.json` on Linux, `%APPDATA%\OpenVRX\settings.json` on Windows) |

### Keys (F1 shows them in the app)

| Key | Action |
|---|---|
| F1 | help |
| Esc | the menu: channel, picture mode, every action with its key (closes help, panels and the recordings page first) |
| Tab | open/close the settings panel (receivers, video, recording, display) |
| O | OSD on/off |
| Left / Right | previous / next picture mode |
| R | start/stop recording (about 160 MB/s with the Wi-Fi adapter; warns at about 5 and 1 min of disk space left, and stops with 2 GB free) |
| M | start/stop video recording (MP4 of view 1, needs ffmpeg) |
| B | the recordings page: play videos, run tools on a recording |
| K | patches too broken to repair: solid dark, speckle or smooth grey |
| H | HD3 mode |
| V | 1, 2 or 4 views |
| A | aspect (fit, fill, stretch) |
| S | scaling filter |
| D | damage overlay |
| P / L | present mode / present trigger |
| C | calibrate sampling phase (needs `--control c5`) |
| X | side by side: the live picture and the bench ESP32 test card it should show (`--compare-pattern NAME`, default card; `--compare` starts in it) |
| [ and ] | channel down/up (needs `--control c5`) |
| F5 | reset latency statistics |
| F11 | fullscreen |
| Ctrl+Q | quit |

The menu (Esc) opens at once on the left side of the window. Up/Down move
through its rows and Enter runs one, so it works without a mouse; a click
outside it closes it, and the other keys keep working while it is open. In
FX2-only mode a channel picked there is set on the C5 over its console when
the C5's USB is plugged in; the settings panel's channel and gain controls do
nothing in that mode (change them on the C5, below).

The OSD shows the picture mode at the top left at all times (amber for raw,
teal for the cleaned modes, amber with a warning when the GPU model mode has no
plugin loaded). A mode change also shows a strip near the bottom of the
window with the mode's description for under two seconds.

The UI font is the system's regular sans (Adwaita Sans, Inter, Noto Sans,
DejaVu Sans or Liberation Sans on Linux, Segoe UI on Windows) when one is
found; `OPENVRX_UI_FONT=FILE` picks another file, `OPENVRX_UI_FONT=builtin`
keeps egui's own.

### Recordings page (B)

The recording folder as a list, newest first: each raw recording with its
size, length and channel, and every video whose name starts with the
recording's name (the app's `NAME.mp4`, a tool's `NAME-clean.mp4`). Videos
with no raw recording are listed on their own. The folder is read one level
deep on a background thread; the refresh button reads it again.

Selecting an entry plays its first video in the window (ffmpeg and ffprobe
must be on the PATH). Keys while the page is open: Space play/pause,
Left/Right 5 s back/forward, `,` and `.` one frame back/forward, Home to the
start, Up/Down previous/next recording, Enter play, Esc or B back to the live
picture. The live picture keeps running behind the page and a recording in
progress goes on. Nothing on the page deletes or moves a file.

Tools are other programs the page can run on the selected recording: each
one is described in a JSON file in `tools.d` next to the settings file
(`$HOME/.config/openvrx/tools.d/` on Linux, `%APPDATA%\OpenVRX\tools.d\` on
Windows; F1 shows the path):

```json
{ "tools": [ {
    "name": "Render video",
    "description": "One line shown on hover",
    "program": "~/bin/my-renderer",
    "args": ["{input}", "{output}", "--crf", "18"],
    "input": "raw",
    "output_suffix": "-render.mp4"
} ] }
```

`input` is `raw` (`{input}` is the recording's `NAME.openvrx.json`) or `video`
(the video in the player). `{output}` is the input's name without extension
plus `output_suffix`, in the same folder; when that file exists `-2`, `-3`...
is added, so a tool never overwrites a file. `{base}` (the input without
extension) and `{dir}` are also filled in. `program` may start with `~/`, and
a relative path with a slash is taken from the JSON file's real folder
(symlinks followed). Tools run at low priority (`nice -n 10`, below normal on
Windows; `"low_priority": false` turns it off). Their output shows in the
jobs strip at the bottom of the page, with a progress bar when the tool
prints a percentage; Stop ends one, a finished one's Play opens its output.
A tool may also write a folder (an `output_suffix` without an extension);
the button is then Open and shows it in the file manager.
Closing the app stops running tools.

Under the player a graph shows the signal over the recording: the line is
C/N (0 to 30 dB, the thin horizontal line is 10 dB, about where the picture
starts to break up) and the red bars are the share of lines whose sync pulse
was not found. Orange marks along the top are the PC's own trouble, whatever
the signal was: the video thread fell behind and started anew, lines or
samples were lost on the way, or blocks were missed by the recording. A black
bar under such a mark is the computer's, one over red bars the radio's.
Click or drag in the graph to go to a moment; hover for the numbers.
It comes from what the app logs once a second while it records, so a fade
shorter than that may not show, and recordings without that log (made by
`openvrx-cli record`, or before the app logged it) have no graph. A video
whose length does not match the recording has none either, except the app's
own `NAME.mp4`: where such a video begins is not known, and the graph would
point at the wrong moments.

Picture modes (the arrow keys, Esc menu or Tab, video):

- Raw (`raw`): demodulation, sync and bob only, the fastest. Nothing is
  repaired, so breakup shows as it is.
- Linear (`linear`, the default): a fitted linear denoise filter on whatever
  GPU draws the window. It reads only the current and the two previous
  fields, so it adds no delay; the app picks the filter that matches the
  steady OSD setting (I). On weak lines it first removes thin black and white
  streaks that are in neither the lines around them nor the previous picture;
  breakup that lasts longer than that stays visible.
- GPU model (`plugin`): a model loaded as a filter plugin library
  (`--plugin`, or `video.plugin_path` in the settings file).

Settings saved with one of the older modes (`low_latency`, `balanced`,
`quality`, `learned`) load as Linear.

In a deep fade some patches are too broken to repair. In the GPU model mode, K
(or Tab, video, "Broken patches") picks how the patches the plugin reports it
is not sure about are shown: solid dark (the default: calm, but a bright area
can turn dark), speckle (the breakup as black and white flecks) or smooth grey
(a soft patch without detail). A plugin that reports nothing looks the same in
all three. Raw and Linear do not repair, so K changes nothing there.

## The C5 radio head (`tools/c5cmd.py`, `tools/flash.py`)

Plug the C5's USB-C into the PC (it shows as a COM port, COM9 here). Use
the ESP-IDF Python, which has pyserial:

    $py = "C:\Espressif\tools\python\v6.0.2\venv\Scripts\python.exe"
    & $py tools\c5cmd.py COM9 ver status pins

| Task | Command |
|---|---|
| set channel, layout, clock and keep them | `& $py tools\c5cmd.py COM9 "tune 5880" "lanes 4x4top" "clk 9" save status` |
| fixed gain (index, default 64) | `& $py tools\c5cmd.py COM9 "gain 60" save` |
| reboot | `& $py tools\c5cmd.py COM9 reboot` |
| flash new firmware | `idf.py build` in `firmware\c5`, then `& $py tools\flash.py COM9` |
| flash a board already in the ROM loader | `& $py tools\flash.py COM9 --no-dl` |

Never use `idf.py flash` or a serial tool that toggles DTR/RTS on a running
C5: the line reset hangs it until it is unplugged. `status` ends with
`boot=ok`, or `boot=<step>` when the previous boot stalled and the C5
started in safe mode on default settings. Full command list:
`docs/PROTOCOL.md` section 1. Raceband: R1 5658, R2 5695, R3 5732,
R4 5769, R5 5806, R6 5843, R7 5880, R8 5917.

## The FX2 bridge (tools in `host\target\release\examples\`)

The FX2 keeps its firmware in RAM; the app and these tools load it after
every plug-in.

| Tool | What it does |
|---|---|
| `fx2_probe.exe` | loads the firmware, runs a 5 s USB throughput test with the FX2's own clock |
| `fx2_diag.exe` | wiring check: control ties, data lanes, FIFO tests with the internal and C5 clock |
| `fx2_diag.exe --c5` | only the C5-clock stream test (run on a freshly plugged FX2) |
| `fx2_diag.exe --live` | pin levels every 0.5 s for 60 s, for re-seating wires |
| `fx2_diag.exe --find-ifclk` | finds the IFCLK header pin (jumper it to PD1) |

Wiring tables: `docs/HARDWARE.md`. Board pinouts: `docs/PINOUTS.md`.

## Offline and bench tools (`openvrx-cli`)

    openvrx-cli inspect REC [OUT_DIR]            lane activity, I/Q histograms, FM strip image
    openvrx-cli decode  REC [OUT_DIR] [FRAMES]   decoded frames as PNG
    openvrx-cli record  OUT_BASE --lanes 4x4top --clk 9 [--seconds 5] [--mhz 5880] [--gain 56]
    openvrx-cli score   REC [--ref REC] [--frames 30] [--skip 10]
    openvrx-cli timeline REC [--window S] [--json PATH]   the whole recording in rows of S seconds
    openvrx-cli lines   REC OUT.csv [--demod polar|lut|ls|pll|ekf] [--burst]
    openvrx-cli phasecal --lanes P --clk D        cleanest C5 sample clock edge (needs the C5 console)
    openvrx-cli scan    --lanes P --clk D         band scan, names the transmitters (needs the C5 console)
    openvrx-cli completions SHELL                 shell completion script (bash, zsh, fish, powershell)

`openvrx-cli --help` lists the commands and `openvrx-cli COMMAND --help`
every option of one. An option that does not exist is an error (exit code
2), so a typing mistake never runs with the default instead.

For Tab completion in bash (once; start a new shell after it):

    mkdir -p ~/.local/share/bash-completion/completions
    openvrx-cli completions bash > ~/.local/share/bash-completion/completions/openvrx-cli

`record` captures FX2-only without the app window; `score` prints one JSON
line (lock, C/N, clipping, frames, PSNR against a reference recording).
Attenuation sweeps built on them: `docs/BENCH.md`. Decoded frames and
recordings stay local.

### Decoder settings for a Wi-Fi adapter recording

Every command decodes such a recording with the settings the live app uses
for the adapter (both take them from `openvrx_dsp::twopath`). Before
2026-12-23 the tools left them out, so their pictures and numbers differed
from the app's; `OPENVRX_ADAPTER_DSP=plain` gives the old behaviour, to
repeat an older result. `OPENVRX_DSP_JSON` is merged last and wins over both.
Recordings of the C5 receiver are not affected.

### Looking at one moment of a recording

`timeline` finds the moment and `decode --start` goes there:

    openvrx-cli timeline REC --window 1
    openvrx-cli decode REC OUT_DIR 8 --start 42.5

`--start` is in seconds, the same scale as the `t_s` column. Both count
recorded data: the position in the file over its data rate. Samples lost
before they reached the file do not count, so a time always leads back to
the same bytes, but it can run a little behind the clock of the flight.
Each saved field is printed with its own time (`t=42.513`).

Decoding begins one second before `--start` and those fields are not saved.
The decoder needs that time to find the sync and settle its levels and its
colour, and a filter plugin to fill its memory. A picture can still differ a
little from the same field in a decode of the whole file, whose decoder has
a longer history; for exact comparisons decode both from the same `--start`.
The field numbers printed also count from there.

### The timeline as JSON

`timeline REC --json PATH` prints the table and writes the same rows for
scripts:

```json
{ "format": "openvrx-timeline", "version": 1, "recording": "NAME",
  "duration_s": 60.2, "window_s": 0.5, "demod": "polar",
  "rows": [ { "t_s": 0.0, "lock": "locked", "cn_db": 21.4, "clip_pct": 0.0,
              "relocks": 0, "damaged_pct": 1.2, "frames": 30,
              "usb_gap_ms": 0.0, "fifo_lost_ms": 0.0 } ] }
```

| Key | Meaning |
|---|---|
| `t_s` | start of the row, in seconds of recorded data |
| `lock` | sync state at the end of the row: `searching`, `locked` or `coasting` |
| `cn_db`, `clip_pct` | C/N estimate and share of clipped samples at the end of the row |
| `relocks` | times the sync was found anew during the row |
| `damaged_pct` | share of picture samples the decoder marked as damaged, null when the row finished no field |
| `frames` | fields finished in the row |
| `usb_gap_ms` | recording time lost to USB gaps in the row |
| `fifo_lost_ms` | estimated time lost in the FX2's FIFO (C5 receiver only) |

A number the decoder has no value for is null.

### Measuring the colour burst

`lines` writes one row per decoded line to `OUT.csv`. Use `src_pos` to
compare the same part of a recording across demodulators. The default
demodulator is `polar`.

`--burst` appends `burst_i_ire` and `burst_q_ire` to the usual 16 columns.
These are the in-phase and quadrature components of the composite signal
at the NTSC or PAL colour subcarrier, measured before colour tracking.
The measurement removes the mean of the expected burst window and uses
its first sample as the phase reference.

For peak amplitude in IRE, use `hypot(burst_i_ire, burst_q_ire)`. For phase
in radians, use `atan2(burst_q_ire, burst_i_ire)`. Exclude vertical blanking
lines (`flags & 64`) when comparing picture lines. Noise can produce a
nonzero amplitude even when the colour decoder cannot lock.
