// SPDX-License-Identifier: GPL-3.0-or-later
//! Receiver DSP configuration. Every struct is serde-serialisable with
//! defaults for missing fields, so saved settings survive upgrades.

use openvrx_core::{LanePreset, SampleFormat, VideoStandard};
use serde::{Deserialize, Serialize};

/// FM demodulator selection. All produce instantaneous frequency in Hz.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DemodKind {
    /// Exact polar discriminator arg(z[n] conj z[n-1]).
    Polar,
    /// Angle look-up table on raw words and integer angle differences
    /// (byte input only, channel filter bypassed; falls back to `Polar`).
    LutAngle,
    /// Kay-weighted least-squares multi-sample frequency estimator.
    LeastSquares,
    /// Phase-locked loop (2nd or 3rd order) tracking demodulator.
    Pll,
    /// Extended Kalman filter tracker (phase, frequency, frequency slope).
    Ekf,
}

impl DemodKind {
    pub const ALL: [DemodKind; 5] = [
        DemodKind::Polar,
        DemodKind::LutAngle,
        DemodKind::LeastSquares,
        DemodKind::Pll,
        DemodKind::Ekf,
    ];

    pub fn name(self) -> &'static str {
        match self {
            DemodKind::Polar => "polar",
            DemodKind::LutAngle => "lut",
            DemodKind::LeastSquares => "ls",
            DemodKind::Pll => "pll",
            DemodKind::Ekf => "ekf",
        }
    }
}

/// DC offset removal.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DcConfig {
    pub enabled: bool,
    /// Tracking time constant in normal operation.
    pub time_constant_ms: f32,
    /// Estimation sub-block in samples.
    pub block: usize,
    /// After `GainChanged`, how long to look for the step.
    pub armed_ms: f32,
    /// Power change that confirms a gain step while armed.
    pub step_db: f32,
}

impl Default for DcConfig {
    fn default() -> Self {
        DcConfig {
            enabled: true,
            time_constant_ms: 20.0,
            block: 512,
            armed_ms: 60.0,
            step_db: 0.35,
        }
    }
}

/// Blind I/Q gain and phase imbalance correction.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct IqConfig {
    pub enabled: bool,
    pub time_constant_ms: f32,
}

impl Default for IqConfig {
    fn default() -> Self {
        IqConfig {
            enabled: true,
            time_constant_ms: 200.0,
        }
    }
}

/// Where the AFC puts the signal with the digital frequency shift.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", tag = "mode")]
pub enum AfcTarget {
    /// Centre between sync tip and (estimated) peak white at 0 Hz: the most
    /// margin against phase-step wrap on both sides.
    Centre,
    /// Blanking at this frequency after the shift.
    Porch { hz: f32 },
}

/// Carrier offset measurement and fine digital frequency shift.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AfcConfig {
    /// Track the carrier with the NCO. When false, `manual_shift_hz` is used.
    pub enabled: bool,
    pub target: AfcTarget,
    pub manual_shift_hz: f32,
    /// Changes smaller than this are not applied.
    pub deadband_hz: f32,
    /// Fraction of the error applied per update (once per field when
    /// locked, per block while searching).
    pub loop_gain: f32,
    /// Shift limit as a fraction of the sample rate.
    pub max_shift_frac: f32,
}

impl Default for AfcConfig {
    fn default() -> Self {
        AfcConfig {
            enabled: true,
            target: AfcTarget::Centre,
            manual_shift_hz: 0.0,
            deadband_hz: 20e3,
            loop_gain: 0.5,
            max_shift_frac: 0.3,
        }
    }
}

/// Complex channel FIR before the discriminator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChannelFilterConfig {
    pub enabled: bool,
    /// One-sided -6 dB bandwidth around the shifted carrier. Values at or
    /// above 0.47 x sample rate disable the filter.
    pub cutoff_hz: f32,
    pub transition_hz: f32,
    pub atten_db: f32,
    /// Narrow the filter as C/N drops (threshold extension).
    pub adaptive: bool,
    pub min_cutoff_hz: f32,
    /// Optional tracking pole after the channel FIR, in Hz.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tracking_hz: Option<f32>,
    /// Carrier-following filter after the channel FIR (polar demodulator
    /// only): its one-sided cutoff (Hz) at or below `follow_lo_db`. None
    /// leaves it out. It lets `min_cutoff_hz` stay wide enough for sync tip
    /// and peak white (about 2.3 MHz from the centre) on weak signals.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub follow_hz: Option<f32>,
    /// Bandwidth of the smoothed frequency the following filter centres on.
    pub follow_est_hz: f32,
    pub follow_lo_db: f32,
    /// At or above this C/N the following filter is as wide as `cutoff_hz`.
    pub follow_hi_db: f32,
    /// At or below this C/N the cutoff is `min_cutoff_hz`.
    pub cn_lo_db: f32,
    /// At or above this C/N the cutoff is `cutoff_hz`.
    pub cn_hi_db: f32,
    /// Share of each block's C/N taken into the smoothed one that steers
    /// the filters (0..1]: 0.1 settles in about 10 blocks, 0.3 in 3.
    pub cn_smooth: f32,
    pub max_taps: usize,
}

impl Default for ChannelFilterConfig {
    fn default() -> Self {
        ChannelFilterConfig {
            enabled: true,
            cutoff_hz: 8.0e6,
            transition_hz: 2.0e6,
            atten_db: 40.0,
            adaptive: true,
            min_cutoff_hz: 2.0e6,
            tracking_hz: None,
            follow_hz: None,
            follow_est_hz: 0.4e6,
            follow_lo_db: 2.0,
            follow_hi_db: 10.0,
            cn_lo_db: 2.0,
            cn_hi_db: 10.0,
            cn_smooth: 0.1,
            max_taps: 63,
        }
    }
}

/// PLL demodulator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PllConfig {
    /// 2 or 3.
    pub order: u8,
    /// Loop natural frequency in Hz.
    pub natural_hz: f32,
    pub damping: f32,
}

impl Default for PllConfig {
    fn default() -> Self {
        PllConfig {
            order: 2,
            natural_hz: 6.0e6,
            damping: 0.8,
        }
    }
}

/// EKF tracker.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct EkfConfig {
    /// Tracking bandwidth (Hz) the process noise is designed for, at
    /// `design_cn_db`. The effective bandwidth falls as C/N falls.
    pub bandwidth_hz: f32,
    pub design_cn_db: f32,
}

impl Default for EkfConfig {
    fn default() -> Self {
        EkfConfig {
            bandwidth_hz: 3.0e6,
            design_cn_db: 10.0,
        }
    }
}

/// Least-squares estimator.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LsConfig {
    /// Phase differences combined per estimate (odd, >= 1).
    pub len: usize,
}

impl Default for LsConfig {
    fn default() -> Self {
        LsConfig { len: 3 }
    }
}

/// FM click and phase-wrap repair.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ClickConfig {
    pub enabled: bool,
    /// Spike (sample minus mean of neighbours, rad) that triggers a check.
    pub spike_rad: f32,
    /// Lower trigger used where the envelope dips.
    pub dip_spike_rad: f32,
    /// Envelope dip: |z|^2 below this fraction of the mean power.
    pub dip_level: f32,
    /// A span whose excess phase is at least this fraction of 2 pi is a slip.
    pub area_frac: f32,
    /// Spike near +-pi with a dip is repaired even without a full slip
    /// (values above pi disable this rule; the default does, because on
    /// synthetic captures it removed as much detail as noise).
    pub dip_impulse_rad: f32,
    /// Extra margin beyond sync and white, in IRE, for isolated spikes
    /// during envelope dips. None disables video-based repair.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub video_margin_ire: Option<f32>,
    /// Half width (samples) of the repaired span; tracking demodulators
    /// spread slips wider and use twice this.
    pub half_span: usize,
}

impl Default for ClickConfig {
    fn default() -> Self {
        ClickConfig {
            enabled: true,
            spike_rad: 1.8,
            dip_spike_rad: 1.2,
            dip_level: 0.2,
            area_frac: 0.85,
            dip_impulse_rad: 10.0,
            video_margin_ire: None,
            half_span: 1,
        }
    }
}

/// Optional de-emphasis (first-order shelf).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DeemphasisConfig {
    pub enabled: bool,
    pub pole_hz: f32,
    pub zero_hz: f32,
}

impl Default for DeemphasisConfig {
    fn default() -> Self {
        DeemphasisConfig {
            enabled: false,
            pole_hz: 0.4e6,
            zero_hz: 1.6e6,
        }
    }
}

/// Video low-pass (linear phase; its delay is compensated).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VideoLpfConfig {
    pub enabled: bool,
    /// -6 dB point.
    pub cutoff_hz: f32,
    pub transition_hz: f32,
    pub atten_db: f32,
    pub max_taps: usize,
    /// C/N-dependent cutoff: at or above `cn_hi_db` the cutoff is `cutoff_hz`, at or below
    /// `cn_lo_db` it is `min_cutoff_hz`, linear in between (quantised to 0.25 MHz, same tap count, so
    /// the video delay does not move). 0 keeps the cutoff fixed.
    pub min_cutoff_hz: f32,
    pub cn_lo_db: f32,
    pub cn_hi_db: f32,
}

impl Default for VideoLpfConfig {
    fn default() -> Self {
        // A narrower cutoff trades picture detail for less noise, so the ramp only narrows as C/N
        // drops. The C/N points depend on the lane layout and the C5's analog filter, since the C/N
        // reading moves with them.
        VideoLpfConfig {
            enabled: true,
            cutoff_hz: 5.0e6,
            transition_hz: 1.3e6,
            atten_db: 50.0,
            max_taps: 127,
            min_cutoff_hz: 2.0e6,
            cn_lo_db: 5.0,
            cn_hi_db: 12.0,
        }
    }
}

/// Sync separation and line flywheel.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SyncConfig {
    /// Lines to coast on the flywheel before declaring loss of lock.
    pub coast_lines: u32,
    /// Consecutive consistent off-prediction pulses that force a relock.
    pub relock_pulses: u32,
    /// When one of those lines is weaker than `relock_cn_db`, this many
    /// agreeing pulses among twice as many lines instead: noise makes a few
    /// pulses in a row agree by chance, and the picture jumped sideways for
    /// a band of lines although the flywheel was right all along.
    pub relock_pulses_weak: u32,
    /// Envelope C/N (dB) under which a line counts as weak for a relock.
    pub relock_cn_db: f32,
    /// Lines whose envelope C/N (dB, alone and averaged over a few lines) is
    /// under this say nothing about the timing: what looks like a pulse there
    /// is mostly noise. Taken for sharp edges, such pulses pulled the line
    /// period off and bands of lines ran sideways in every deep fade. The
    /// flywheel coasts over these lines, however many, and they do not count
    /// as missing pulses.
    pub timing_cn_db: f32,
    /// Lines under this averaged C/N (dB) use the line period averaged over
    /// thousands of better lines before them.
    pub period_cn_db: f32,
    /// Flywheel timing process noise, input samples RMS per line.
    pub phase_noise: f32,
    /// Flywheel period process noise, input samples RMS per line.
    pub period_noise: f32,
    /// Level tracker process noise, IRE RMS per line (blanking).
    pub level_noise_ire: f32,
    /// Lines with an envelope C/N (dB, alone and averaged over a few lines)
    /// under this are not read for the tracked levels: noise pulls their
    /// readings toward the middle of the band. In a deep fade the black level
    /// rose with them and the picture went black. Until the signal is back,
    /// black moves on as it did on the same lines of the fields before.
    /// Higher values cost in lighter fades, where most readings are still
    /// good.
    pub level_cn_db: f32,
    /// Least envelope C/N (dB) within the short stretch a black or sync tip
    /// reading is taken from, on weak lines. An echo can wipe out the one
    /// frequency of black while the rest of the line is fine.
    pub reading_cn_db: f32,
    /// Search window around the prediction (us).
    pub window_us: f32,
    /// Smallest gate (us) for accepting a pulse as a timing measurement; the
    /// gate is otherwise 4 sigma of the predicted innovation, which on a
    /// clean signal is far below the line-to-line timing wobble of FPV
    /// cameras: a pulse the camera really sent there was refused and the
    /// flywheel snapped back to it with a relock a few lines later.
    pub gate_min_us: f32,
    /// Largest offset (us) between a line's measured sync edge and the
    /// flywheel's start for that line at which the line is cut from its own
    /// edge (0 disables: every line is cut on the flywheel). The flywheel
    /// state itself stays smooth; only where the line's samples are taken
    /// moves. A source whose single lines start late or early (FPV cameras,
    /// HDMI-to-CVBS converters) otherwise shows those lines shifted
    /// sideways, because the small phase_noise gain barely follows them.
    pub follow_edge_us: f32,
    /// Largest edge timing sigma (us, noise over edge slope) at which a line
    /// is cut from its own edge: on noisy signals one edge is less precise
    /// than the flywheel and the line stays on it.
    pub follow_sigma_us: f32,
    /// Smallest offset, in standard deviations of the timing innovation, at
    /// which a line is cut from its own edge. Below it the offset is edge
    /// noise, and following it would add jitter on a signal that has none.
    pub follow_min_sd: f32,
    /// Emit lines before the first vertical sync after this many fields.
    pub provisional_fields: u32,
    /// Segment length (us) for the per-segment envelope C/N grading of the
    /// damage mask (0 disables). Diversity repair that prefers the less
    /// damaged receiver per sample then selects per segment.
    pub segment_us: f32,
    /// Segments with an envelope C/N at or above this get no grading;
    /// lower C/N grades linearly up to `damage::NOISY` at 0 dB.
    pub segment_clean_db: f32,
    /// Fade grading, per line: the median of the segment envelope means is the
    /// reference; a segment whose mean power sits more than `fade_db` dB below
    /// the reference is graded at least `damage::CLICK`, more than 2 x
    /// `fade_db` dB below at least `damage::SEVERE` (grade = max of the old
    /// and the new). Catches the fades whose per-segment C/N still reads clean
    /// (the carrier dropped with the line). 0 disables.
    pub fade_db: f32,
    /// Master switch for the fade grading above.
    pub fade_enable: bool,
    /// High-pass grading, per pixel: a sample whose luma deviates from the
    /// mean of its 4-sample horizontal box (the window slides at the line
    /// ends so it always holds four samples) by more than `hp_ire` (sample
    /// units), after a delay-4 comb nulls the colour subcarrier (0.25
    /// cycles/sample at 4x fsc sampling), is graded at least
    /// `damage::NOISY` (grade = max of the old and the new). Catches
    /// impulse damage (clicks, dots, torn-row edges) that the per-segment
    /// envelope C/N reads as clean because the carrier is still there,
    /// and no longer catches saturated colour. 0 disables.
    pub hp_ire: f32,
    /// High-pass grading, second tier: a sample whose comb-filtered deviation
    /// exceeds `hp_click` (sample units) is graded at least
    /// `damage::CLICK` instead of NOISY (grade = max of the old and the
    /// new). 0 keeps the single NOISY tier. The combiner's diversity repair
    /// triggers at CLICK, so impulses graded only NOISY are never repaired.
    pub hp_click: f32,
    /// Master switch for the high-pass grading above.
    pub hp_enable: bool,
    /// Optional notch at the 4.43 MHz PAL subcarrier (0.3091 cycles/px at the
    /// decode rate) beside the delay-4 comb: when true, the high-pass grade
    /// runs the line through a second-order notch at that frequency before the
    /// box residual, so a source whose video carries the PAL chroma has both
    /// tones nulled. Off by default: the comb nulls 0.25 cycles/sample only.
    pub hp_notch_443: bool,
    /// FM-noise grading, per pixel: the residual of each sample against the
    /// mean of a short 3-sample centred window (the window slides at the line
    /// ends so it always holds three samples) is the local FM noise the
    /// discriminator leaves on a flat picture; a residual above `fm_ire`
    /// (sample units) grades at least `damage::NOISY` (grade = max of the old
    /// and the new). Unlike the high-pass grade it keeps no comb, so a
    /// saturated subcarrier passes: `fm_ire` is what separates noise from
    /// picture. 0 disables.
    pub fm_ire: f32,
    /// FM-noise grading, second tier: a residual above `fm_click` (sample
    /// units) grades at least `damage::CLICK` instead of NOISY (grade = max
    /// of the old and the new). 0 keeps the single NOISY tier.
    pub fm_click: f32,
    /// Master switch for the FM-noise grading above.
    pub fm_enable: bool,
    /// Lines in a row with no sync pulse of any kind while the carrier is
    /// strong (envelope C/N at least `blind_cn_db`) before the slicer levels
    /// count as lost and the tracker searches again (0 disables). Every
    /// video line holds a pulse (horizontal, equalising or broad), so this
    /// only happens when the demodulated levels moved away from the slicer
    /// threshold, which coasting never corrects (it waits `coast_lines`).
    pub blind_lines: u32,
    /// Envelope C/N (dB) a line needs to count towards `blind_lines`.
    pub blind_cn_db: f32,
}

impl Default for SyncConfig {
    fn default() -> Self {
        SyncConfig {
            coast_lines: 400,
            relock_pulses: 3,
            relock_pulses_weak: 12,
            relock_cn_db: 6.0,
            timing_cn_db: -4.0,
            period_cn_db: 6.0,
            phase_noise: 0.004,
            period_noise: 0.0005,
            level_noise_ire: 0.15,
            level_cn_db: -4.0,
            reading_cn_db: 0.0,
            window_us: 1.6,
            gate_min_us: 0.4,
            follow_edge_us: 1.5,
            follow_sigma_us: 0.03,
            follow_min_sd: 3.0,
            provisional_fields: 2,
            segment_us: 4.0,
            segment_clean_db: 15.0,
            fade_db: 3.0,
            fade_enable: true,
            hp_ire: 32.0,
            hp_click: 64.0,
            hp_enable: true,
            hp_notch_443: false,
            fm_ire: 32.0,
            fm_click: 64.0,
            fm_enable: true,
            blind_lines: 8,
            blind_cn_db: 14.0,
        }
    }
}

/// Line resampler onto the grid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ResamplerConfig {
    /// Taps per output sample (even, >= 8).
    pub taps: usize,
    pub phases: usize,
}

impl Default for ResamplerConfig {
    fn default() -> Self {
        ResamplerConfig {
            taps: 16,
            phases: 512,
        }
    }
}

/// Spectrum tap.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SpectrumConfig {
    pub enabled: bool,
    /// FFT size (power of two not required, rustfft handles any size).
    pub fft_size: usize,
    /// FFT frames averaged per published spectrum.
    pub averages: usize,
    /// Published spectra per second (input frames are skipped to match).
    pub rate_hz: f32,
}

impl Default for SpectrumConfig {
    fn default() -> Self {
        SpectrumConfig {
            enabled: false,
            fft_size: 1024,
            averages: 16,
            rate_hz: 30.0,
        }
    }
}

/// Live sampling-phase glitch counter.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GlitchConfig {
    pub enabled: bool,
    /// The off-ring test is only meaningful on a strong carrier.
    pub min_cn_db: f32,
}

impl Default for GlitchConfig {
    fn default() -> Self {
        GlitchConfig {
            enabled: true,
            min_cn_db: 14.0,
        }
    }
}

/// Which signal the demodulator tap captures.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TapPoint {
    /// Discriminator output after click repair, before de-emphasis and LPF.
    Demod,
    /// After de-emphasis and the video low-pass (what sync sees).
    Video,
}

/// Complete per-receiver configuration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RxDspConfig {
    pub sample_format: SampleFormat,
    /// `None` detects NTSC/PAL automatically.
    pub standard: Option<VideoStandard>,
    pub demod: DemodKind,
    pub dc: DcConfig,
    pub iq_correction: IqConfig,
    pub afc: AfcConfig,
    pub channel_filter: ChannelFilterConfig,
    pub pll: PllConfig,
    pub ekf: EkfConfig,
    pub least_squares: LsConfig,
    pub clicks: ClickConfig,
    pub deemphasis: DeemphasisConfig,
    pub video_lpf: VideoLpfConfig,
    /// Supply separate colour samples for adaptive 40 MS/s reception.
    pub split_chroma: bool,
    /// Read the colour of weak NTSC signals from the I/Q (see
    /// [`crate::subcarrier`]). Needs `channel_filter.follow_hz` at 40 MS/s,
    /// without which it does nothing.
    pub weak_colour: bool,
    pub sync: SyncConfig,
    pub resampler: ResamplerConfig,
    pub spectrum: SpectrumConfig,
    pub glitch: GlitchConfig,
    /// Modulation polarity: true when sync is the highest frequency.
    pub invert: bool,
    /// Window for the receiver statistics.
    pub stats_window_ms: f32,
    /// Processing block in samples (latency/efficiency trade-off).
    pub block: usize,
    /// Runs the video filter and the sync/TBC stage on a second thread,
    /// overlapped with the front end of the next block. The output is
    /// identical either way (same block order, same AFC timing).
    pub pipeline_thread: bool,
}

impl Default for RxDspConfig {
    fn default() -> Self {
        RxDspConfig {
            sample_format: SampleFormat::from_preset(LanePreset::I7Q7, 18),
            standard: None,
            demod: DemodKind::Polar,
            dc: DcConfig::default(),
            iq_correction: IqConfig::default(),
            afc: AfcConfig::default(),
            channel_filter: ChannelFilterConfig::default(),
            pll: PllConfig::default(),
            ekf: EkfConfig::default(),
            least_squares: LsConfig::default(),
            clicks: ClickConfig::default(),
            deemphasis: DeemphasisConfig::default(),
            video_lpf: VideoLpfConfig::default(),
            split_chroma: false,
            weak_colour: true,
            sync: SyncConfig::default(),
            resampler: ResamplerConfig::default(),
            spectrum: SpectrumConfig::default(),
            glitch: GlitchConfig::default(),
            invert: false,
            stats_window_ms: 100.0,
            block: 2048,
            pipeline_thread: true,
        }
    }
}

impl RxDspConfig {
    pub fn sample_rate_hz(&self) -> f64 {
        self.sample_format.sample_rate_hz()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn serde_roundtrip_and_defaults() {
        let c = RxDspConfig::default();
        let s = serde_json::to_string(&c).unwrap();
        let back: RxDspConfig = serde_json::from_str(&s).unwrap();
        assert_eq!(back, c);
        // Partial JSON keeps defaults for missing fields.
        let p: RxDspConfig = serde_json::from_str(r#"{"demod":"ekf","afc":{"deadband_hz":5000}}"#).unwrap();
        assert_eq!(p.demod, DemodKind::Ekf);
        assert_eq!(p.afc.deadband_hz, 5000.0);
        assert_eq!(p.afc.loop_gain, AfcConfig::default().loop_gain);
        assert!((p.sample_rate_hz() - 13.333e6).abs() < 1e3);
    }
}
