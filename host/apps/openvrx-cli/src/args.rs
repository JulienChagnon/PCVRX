// SPDX-License-Identifier: GPL-3.0-or-later
//! The command line: every command with its arguments, and the help text
//! (`openvrx-cli --help`, `openvrx-cli COMMAND --help`). This is the one
//! place an option is declared; clap refuses anything not listed here, so a
//! mistyped option is an error and not a silent run with the default.
//!
//! `parse` hands the commands a plain argument list again, in a fixed order:
//! the command, its positionals (defaults filled in), then the options as
//! `--name VALUE`. They read it with `opt` and `opt_num` (main.rs), so
//! `--name=VALUE` and options placed before the positionals work everywhere.
//!
//! Adding an option: declare it here, read it with `opt` in the command, and
//! add it to docs/USAGE.md when it is more than a tuning knob.

use clap::{value_parser, Arg, ArgAction, ArgMatches, Command};

const DEMODS: [&str; 5] = ["polar", "lut", "ls", "pll", "ekf"];

const ABOUT: &str = "Offline and bench tools for OpenVRX recordings";

const AFTER: &str = "\
REC is any file of a recording (NAME.openvrx.json, NAME.rx0.bin) or its base path.
A Wi-Fi adapter recording is decoded with its two antennas combined, as in the live app.

Times (--start, the t_s of timeline) are seconds of recorded data: position in the file
divided by the data rate. Samples lost before they reached the file do not count.

Environment:
  OPENVRX_ANTENNA=a|b       decode one antenna of a Wi-Fi adapter recording alone
  OPENVRX_COMBINER=mrc|null two-antenna weights: maximal ratio, or also null shared noise
  OPENVRX_ADAPTER_DSP=live|plain  decoder settings for a Wi-Fi adapter recording: the live
                            app's (default), or the plain ones from before 2026-12-23
  OPENVRX_DSP_JSON='{...}'  JSON merged into the decoder configuration last (it wins)";

/// `--name VALUE`.
fn val(name: &'static str, value: &'static str, help: &'static str) -> Arg {
    Arg::new(name).long(name).value_name(value).help(help)
}

/// `--name NUMBER`.
fn num(name: &'static str, value: &'static str, help: &'static str) -> Arg {
    val(name, value, help).value_parser(value_parser!(f64))
}

/// `--name N`, a whole number.
fn int(name: &'static str, value: &'static str, help: &'static str) -> Arg {
    val(name, value, help).value_parser(value_parser!(u64))
}

fn flag(name: &'static str, help: &'static str) -> Arg {
    Arg::new(name).long(name).action(ArgAction::SetTrue).help(help)
}

fn demod(name: &'static str, help: &'static str) -> Arg {
    val(name, "NAME", help).value_parser(DEMODS)
}

fn rec() -> Arg {
    Arg::new("REC").required(true).help("Recording: any of its files, or the base path")
}

fn out_dir() -> Arg {
    Arg::new("OUT_DIR").default_value("openvrx-out").help("Folder for the pictures")
}

/// `--lanes` and `--clk`, which must match what the C5 streams.
fn link(c: Command) -> Command {
    c.arg(val("lanes", "PRESET", "Lane layout the C5 streams (8x8, 7x7, 6x6, 4x4top...)").required(true))
        .arg(int("clk", "DIV", "Sample clock divider the C5 streams [default: 9]"))
}

pub fn command() -> Command {
    Command::new("openvrx-cli")
        .version(env!("CARGO_PKG_VERSION"))
        .about(ABOUT)
        .after_help(AFTER)
        .subcommand_required(true)
        .arg_required_else_help(true)
        .subcommand(
            Command::new("inspect")
                .about("Lane activity, I/Q histograms and a sync-free FM strip picture")
                .arg(rec())
                .arg(out_dir()),
        )
        .subcommand(
            Command::new("decode")
                .about("Decoded fields as PNG")
                .long_about(
                    "Decoded fields as PNG, through the live decoder and the raw picture mode. \
                     With --live, the app's live video path instead. With --filter-plugin, every \
                     field also goes through a filter plugin, as in the app's GPU model mode.",
                )
                .arg(rec())
                .arg(out_dir())
                .arg(
                    Arg::new("FRAMES")
                        .default_value("8")
                        .value_parser(value_parser!(usize))
                        .help("Fields to save (0 with --live: none, for timing)"),
                )
                .arg(num("start", "S", "First field to save, in seconds of recorded data").long_help(
                    "First field to save, in seconds of recorded data (the t_s of timeline). \
                     Decoding begins one second earlier, so sync, levels, colour and the filter's \
                     memory have settled by then. After a fade the picture can still differ a \
                     little from a decode of the whole file, which carries a longer history.",
                ))
                .arg(flag("steady-osd", "Line-doubled fields, as in the app's default view"))
                .arg(val("dump-lines", "PATH", "Every decoded line, binary").long_help(
                    "Every decoded line to PATH, little-endian: u32 sample count, u16 field line, \
                     u16 parity (0 top), u64 field number, then the samples as f32 IRE. With \
                     --start the second before it is included.",
                ))
                .arg(flag("live", "The app's live video path; prints the lines the display lost"))
                .arg(val("preset", "NAME", "Picture mode for --live [default: low_latency]").requires("live"))
                .arg(flag("no-steady-osd", "With --live: fields at their half-line position").requires("live"))
                .arg(val("filter-plugin", "LIB", "Filter plugin library to run on every field"))
                .arg(val("plugin-config", "TEXT", "Configuration text for the plugin").requires("filter-plugin"))
                .arg(num("plugin-deadline-ms", "MS", "Count fields slower than this [default: 6]").requires("filter-plugin"))
                .arg(val("plugin-json", "PATH", "Plugin timing summary as JSON").requires("filter-plugin"))
                .arg(
                    val("broken-patches", "LOOK", "Look where the plugin is not sure [default: dark]")
                        .value_parser(["dark", "speckle", "grey"])
                        .requires("filter-plugin"),
                ),
        )
        .subcommand(
            Command::new("timeline")
                .about("The whole recording in rows: lock, C/N, clipping, damage, losses")
                .arg(rec())
                .arg(num("window", "S", "Seconds per row [default: 0.5]"))
                .arg(demod("demod", "FM demodulator [default: polar]"))
                .arg(val("json", "PATH", "Also write the rows as JSON (see docs/USAGE.md)")),
        )
        .subcommand(
            Command::new("score")
                .about("One JSON line: lock, C/N, clipping, frames, PSNR against a reference")
                .arg(rec())
                .arg(val("ref", "REC", "Reference recording of the same still picture"))
                .arg(int("frames", "N", "Frames to score [default: 30]"))
                .arg(int("skip", "K", "Frames to skip first [default: 10]"))
                .arg(demod("demod", "FM demodulator [default: polar]"))
                .arg(demod("ref-demod", "Demodulator for the reference [default: as --demod]"))
                .arg(val("preset", "NAME", "Video cleanup [default: raw]")),
        )
        .subcommand(
            Command::new("lines")
                .about("One CSV row per decoded line: position, quality, damage, levels")
                .arg(rec())
                .arg(Arg::new("OUT.csv").required(true).help("CSV file to write"))
                .arg(demod("demod", "FM demodulator [default: polar]"))
                .arg(flag("burst", "Add the colour burst's I and Q in IRE"))
                .arg(val("profile", "F1,F2", "Mean line waveform of these fields, to OUT.csv.profile.csv")),
        )
        .subcommand(
            link(
                Command::new("record")
                    .about("Capture from the FX2 without the app window")
                    .arg(Arg::new("OUT_BASE").required(true).help("Base path, or - to count and write nothing")),
            )
            .arg(num("seconds", "S", "Length [default: 5]"))
            .arg(int("mhz", "MHZ", "Channel, only noted in the recording"))
            .arg(int("gain", "INDEX", "Gain, only noted in the recording"))
            .arg(val("json", "PATH", "Byte rate and losses as JSON")),
        )
        .subcommand(
            link(Command::new("phasecal").about("Set the cleanest C5 sample clock edge (needs the C5 console)"))
                .arg(val("c5", "PORT", "C5 console port [default: the first found]"))
                .arg(num("seconds", "S", "Measurement per position [default: 0.25]")),
        )
        .subcommand(
            link(Command::new("scan").about("Scan the bands and name the transmitters (needs the C5 console)"))
                .arg(val("c5", "PORT", "C5 console port [default: the first found]"))
                .arg(val("bands", "LETTERS", "Bands to scan [default: RABEFL]"))
                .arg(int("settle", "MS", "Wait after each retune [default: 30]"))
                .arg(int("dwell", "MS", "Measurement per channel [default: 60]"))
                .arg(val("json", "PATH", "The report as JSON"))
                .arg(flag("stay", "Stay on the best transmitter instead of going back")),
        )
        .subcommand(
            Command::new("completions")
                .about("Print a shell completion script (bash, zsh, fish, powershell, elvish)")
                .arg(Arg::new("SHELL").required(true).value_parser(value_parser!(clap_complete::Shell))),
        )
}

/// The process arguments as the commands read them. Prints help or the
/// error and exits when they are not valid.
pub fn parse() -> Vec<String> {
    let m = command().get_matches();
    if let Some(("completions", s)) = m.subcommand() {
        let shell = *s.get_one::<clap_complete::Shell>("SHELL").expect("required");
        clap_complete::generate(shell, &mut command(), "openvrx-cli", &mut std::io::stdout());
        std::process::exit(0);
    }
    plain(&m)
}

fn plain(m: &ArgMatches) -> Vec<String> {
    let (name, m) = m.subcommand().expect("subcommand_required");
    let cmd = command();
    let sub = cmd.find_subcommand(name).expect("a declared command");
    let mut out = vec![name.to_string()];
    let values = |a: &Arg| -> Vec<String> {
        m.get_raw(a.get_id().as_str())
            .map(|v| v.map(|s| s.to_string_lossy().into_owned()).collect())
            .unwrap_or_default()
    };
    for a in sub.get_positionals() {
        out.extend(values(a));
    }
    for a in sub.get_arguments().filter(|a| !a.is_positional()) {
        let long = format!("--{}", a.get_long().expect("options have long names"));
        if matches!(a.get_action(), ArgAction::SetTrue) {
            if m.get_flag(a.get_id().as_str()) {
                out.push(long);
            }
        } else if let Some(v) = values(a).into_iter().next() {
            out.extend([long, v]);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(line: &str) -> Result<String, clap::error::ErrorKind> {
        let argv = std::iter::once("openvrx-cli").chain(line.split_whitespace());
        command().try_get_matches_from(argv).map(|m| plain(&m).join(" ")).map_err(|e| e.kind())
    }

    #[test]
    fn declarations_are_consistent() {
        command().debug_assert();
    }

    #[test]
    fn plain_order_and_defaults() {
        assert_eq!(run("decode r").unwrap(), "decode r openvrx-out 8");
        // Options anywhere, `=`, and a missing folder no longer read as "--live".
        assert_eq!(run("decode r --live").unwrap(), "decode r openvrx-out 8 --live");
        assert_eq!(run("decode --start=12.5 r out 4").unwrap(), "decode r out 4 --start 12.5");
        assert_eq!(run("score r --skip 10 --ref q --frames 3").unwrap(), "score r --ref q --frames 3 --skip 10");
        // The drain of `record`.
        assert_eq!(run("record - --lanes 6x6 --clk 15").unwrap(), "record - --lanes 6x6 --clk 15");
    }

    #[test]
    fn mistakes_are_errors() {
        use clap::error::ErrorKind::*;
        assert_eq!(run("timeline r --windw 1"), Err(UnknownArgument));
        assert_eq!(run("decode r out many"), Err(ValueValidation));
        assert_eq!(run("score r --demod fast"), Err(InvalidValue));
        assert_eq!(run("lines r"), Err(MissingRequiredArgument));
        assert_eq!(run("decode r --plugin-config x"), Err(MissingRequiredArgument));
    }
}
