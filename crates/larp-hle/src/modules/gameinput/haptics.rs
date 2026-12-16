//! DualSense haptics (`LARP_DS_HAPTICS`, default on when a PlayStation
//! controller is detected; `0` disables): the PS5 build's haptic sounds,
//! played on the controller's actuators. Ported from lobomfz/VIctory-xmem#273
//! (`crates/victory-loader/src/haptics.rs`, f9b5585), Windows only.
//!
//! Sounds meant for the pad's actuators carry effect route 7, which both
//! builds' mixers send to the `PadHaptics` mix group. A mix group is one of
//! the title's software submixes: per channel, a buffer of 256 floats each
//! mixer frame (pointers at group+0x670, channel count at group+0x7d0). The
//! PS5 build hands that stereo submix to its pad's haptics port; the Xbox
//! build makes the same group but gives it no output (no sends, nothing at
//! group+0x7b0), so it reaches no speaker.
//!
//! A hook in front of the mixer's per-group output step (`0x144e59960`, run
//! on the title's mixer thread once per frame for each live group) copies
//! that group's two channels into a ring; a thread of ours plays the ring on
//! channels 3 and 4 (the actuators) of the controller's USB audio endpoint,
//! "Speakers (DualSense Wireless Controller)", through WASAPI in shared
//! mode. Route 6 is sent to an added `Pad` submix and its stereo-folded sound
//! is played on channels 1 and 2 (the speaker or a headset plugged into the
//! pad). A 385-tap low-pass filter limits the actuator signal to the PS5's
//! usable band by default; both routes can be configured in the launcher.
//! When a group has nothing to play the endpoint plays silence.
//! The police radio's frontend sound also uses route 6 while its launcher
//! option and the USB speaker route are active; an existing sound restarts
//! when USB playback becomes available or stops.
//!
//! Gain: the title's audio settings give haptics +14 dB on PC with a PS5
//! controller (`Haptics_PC_With_PS5_Controller_Gain`, our case: Windows
//! audio to the controller) and +20 dB on the PS5 (`Haptics_PS5_Gain`); the
//! Xbox build applies neither. The default is +8 dB: in play the group peaks
//! around -5 dBFS, so +14 clips the loudest events, and +8 felt right on a
//! wired pad. `LARP_HAPTICS_GAIN_DB` overrides it. `LARP_HAPTICS_LOG=1`
//! logs the group's state once and the levels and frame counts every few
//! seconds.

#[cfg(windows)]
use std::sync::Condvar;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

#[cfg(all(windows, feature = "diagnostics"))]
mod cadence;

/// The mixer's per-group output step (title offset) and its first 17 bytes
/// (`push rsi; push rdi; push rbx; sub rsp, 0xa0; mov rsi, [rcx+0x7b0]`, all
/// position independent).
const OUTPUT_STEP: usize = 0x4e5_9960;
const OUTPUT_PROLOGUE: [u8; 17] = [
    0x56, 0x57, 0x53, 0x48, 0x81, 0xec, 0xa0, 0x00, 0x00, 0x00, 0x48, 0x8b, 0xb1, 0xb0, 0x07, 0x00,
    0x00,
];
/// The mix group manager (a pointer, title offset) and the `PadHaptics`
/// group's index (u16, a field of the audio engine object at 0x14aa31d00).
const MANAGER: usize = 0xa92_4088;
const PAD_HAPTICS_ID: usize = 0xaa3_6944;
/// In the manager: group count (u32) and the groups (pointer).
const GROUP_COUNT: usize = 0x14;
const GROUPS: usize = 0x18;
const GROUP_SIZE: usize = 0x820;
/// In a group: channel buffer pointers, channel count, output object,
/// output (send) count.
const GROUP_BUFFERS: usize = 0x670;
const GROUP_CHANNELS: usize = 0x7d0;
const GROUP_OUTPUT: usize = 0x7b0;
const GROUP_SENDS: usize = 0x7cc;
const GROUP_CAPACITY: usize = 0x10;
const REGISTERED_COUNT: usize = 0x12d0;
const REGISTERED_MAX: i32 = ((0x12d0 - 0x1240) / 8) as i32;
const PAD_HAPTICS_TAIL: usize = 0x5cb_302b;
const PAD_HAPTICS_TAIL_BYTES: [u8; 5] = [0xe9, 0x70, 0x8a, 0xc4, 0xff];
const REGISTER_GROUP: usize = 0x58f_baa0;
const REGISTER_GROUP_PROLOGUE: [u8; 7] = [0x48, 0x63, 0x81, 0xd0, 0x12, 0x00, 0x00];
const CREATE_GROUP: usize = 0x180_e380;
const CREATE_GROUP_PROLOGUE: [u8; 12] = [
    0x41, 0x57, 0x41, 0x56, 0x56, 0x57, 0x55, 0x53, 0x48, 0x83, 0xec, 0x38,
];
const ROUTE_TABLE: usize = 0x674_f470;
const ROUTE_FIRST: usize = 2;
const ROUTE_SPEAKER: usize = 6;
const ROUTE_HAPTICS: usize = 7;
const ROUTE_NONE_TARGET: usize = 0x4de_7317;
const ROUTE_HAPTICS_TARGET: usize = 0x4de_7344;
const ROUTE_REWRITE: usize = 0x4de_69cf;
const ROUTE_REWRITE_BYTES: [u8; 10] = [0xbf, 0x02, 0x00, 0x00, 0x00, 0xe9, 0xdf, 0xfd, 0xff, 0xff];
const ROUTE_REWRITE_NEXT: usize = 0x4de_67b8;
const ROUTE6_BRANCH: usize = 0x4de_6bc0;
const ROUTE6_BRANCH_BYTES: [u8; 6] = [0x0f, 0x84, 0xf6, 0x03, 0x00, 0x00];
const ROUTE6_BRANCH_NOP: [u8; 6] = [0x66, 0x0f, 0x1f, 0x44, 0x00, 0x00];
/// Police radio's frontend sound (ScannerFE) gets route 6 on the PS5; the
/// Xbox build leaves it on the default route. Patch the sound start params
/// and restart an existing radio sound when USB speaker availability changes.
const RADIO_GROUP_STORE: usize = 0xb9_a3bd;
const RADIO_GROUP_STORE_BYTES: [u8; 9] = [0x66, 0x41, 0x89, 0x84, 0x24, 0x82, 0x03, 0x00, 0x00];
const RADIO_GROUP_STORE_NEXT: usize = RADIO_GROUP_STORE + RADIO_GROUP_STORE_BYTES.len();
const RADIO_ROUTE_STORE: [u8; 9] = [0x41, 0xc6, 0x84, 0x24, 0x94, 0x03, 0x00, 0x00, 0x06];
const RADIO_UPDATE: usize = 0xb9_9f80;
const RADIO_UPDATE_PROLOGUE: [u8; 19] = [
    0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x56, 0x57, 0x55, 0x53, 0x48, 0x81, 0xec, 0x08,
    0x04, 0x00, 0x00,
];
const RADIO_SOUND_B: usize = 0x18;
const SOUND_OF_HANDLE: usize = 0x4da_31b0;
const SOUND_OF_HANDLE_PROLOGUE: [u8; 5] = [0x44, 0x0f, 0xb6, 0x41, 0x06];
const SOUND_STOP: usize = 0x95_19a0;
const SOUND_STOP_PROLOGUE: [u8; 6] = [0x41, 0x56, 0x56, 0x57, 0x55, 0x53];
const SOUND_STOP_HASH: u32 = 0x7585_d45d;
/// The Xbox mixer's branch that suppresses the PS5 haptic layers.
const PS5_LAYERS_GATE: usize = 0x43_b9e0;
const PS5_LAYERS_GATE_BYTES: [u8; 2] = [0x75, 0x06];
const PS5_LAYERS_GATE_PATCH: [u8; 2] = [0xeb, 0x06];

/// Samples per channel in a mixer frame.
const FRAME: usize = 256;
/// The mixer's and the controller's rate.
const RATE: u32 = 48_000;
/// Ring capacity in stereo frames (~85 ms); older audio is dropped beyond it.
const RING: usize = 4096;
/// Most frames kept waiting for the player (~43 ms).
const BACKLOG: usize = 2048;
const DEFAULT_GAIN_DB: f32 = 20.0;
const RUMBLE_LOW_HZ: f32 = 70.0;
const RUMBLE_HIGH_HZ: f32 = 160.0;
const RUMBLE_FULL: f32 = 0.8;
const RUMBLE_GLIDE_S: f32 = 0.010;
const BAND_TAPS: usize = 385;
const BAND_CUTOFF_HZ: f64 = 1300.0;
const BAND_BETA: f64 = 5.0;

static IMAGE: AtomicUsize = AtomicUsize::new(0);
static TRAMPOLINE: AtomicUsize = AtomicUsize::new(0);
static HOOKED: AtomicBool = AtomicBool::new(false);
static PLAYER_STARTED: AtomicBool = AtomicBool::new(false);
static ACTIVE: AtomicBool = AtomicBool::new(false);
static LIVE_DISABLED: AtomicBool = AtomicBool::new(false);
static STOPPING: AtomicBool = AtomicBool::new(false);
static LOG: AtomicBool = AtomicBool::new(false);
static DESCRIBED: AtomicBool = AtomicBool::new(false);
static PAD_HAPTICS_NON_SILENT_DESCRIBED: AtomicBool = AtomicBool::new(false);
static PAD_HAPTICS_AUDIO_DESCRIBED: AtomicBool = AtomicBool::new(false);
static PAD_DESCRIBED: AtomicBool = AtomicBool::new(false);
static PAD_NON_SILENT_DESCRIBED: AtomicBool = AtomicBool::new(false);
static SPEAKER_AUDIO_DESCRIBED: AtomicBool = AtomicBool::new(false);
static PLAYING: AtomicBool = AtomicBool::new(false);
static RUMBLE: AtomicU32 = AtomicU32::new(0);
static RUMBLE_ROUTE_DESCRIBED: AtomicBool = AtomicBool::new(false);
static RUMBLE_AUDIO_DESCRIBED: AtomicBool = AtomicBool::new(false);
static PS5_LAYERS_AT: AtomicUsize = AtomicUsize::new(0);
static PS5_LAYERS_PATCHED: AtomicBool = AtomicBool::new(false);
static PS5_LAYERS_LOCK: Mutex<()> = Mutex::new(());
/// Linear gain, as f32 bits.
static GAIN: AtomicU32 = AtomicU32::new(0);
static SPEAKER_GAIN: AtomicU32 = AtomicU32::new(1.0f32.to_bits());
static SPEAKER_ENABLED: AtomicBool = AtomicBool::new(true);
static PAD_GROUP: AtomicUsize = AtomicUsize::new(0);
static PAD_ID: AtomicU32 = AtomicU32::new(0);
static PAD_MANAGER: AtomicUsize = AtomicUsize::new(0);
static ROUTE_SLOT: AtomicUsize = AtomicUsize::new(0);
static ROUTED: AtomicU32 = AtomicU32::new(0);
static RADIO_SLOT: AtomicUsize = AtomicUsize::new(0);
static RADIO_ORIGINAL: AtomicUsize = AtomicUsize::new(0);
static RADIO_BASE: AtomicUsize = AtomicUsize::new(0);
static RADIO: AtomicBool = AtomicBool::new(true);
static RADIO_WAS_ON: AtomicBool = AtomicBool::new(false);
static RADIO_GEN: AtomicU32 = AtomicU32::new(0);
static RADIO_SEEN: Mutex<Vec<(usize, u32)>> = Mutex::new(Vec::new());

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HapticsSetting {
    Off,
    Auto,
    ForceOn,
}

fn parse_haptics_setting(raw: Option<&str>) -> HapticsSetting {
    let Some(val) = raw.map(str::trim) else {
        return HapticsSetting::Auto;
    };
    if val.is_empty() {
        return HapticsSetting::Auto;
    }
    if val == "0"
        || val.eq_ignore_ascii_case("off")
        || val.eq_ignore_ascii_case("false")
        || val.eq_ignore_ascii_case("no")
    {
        return HapticsSetting::Off;
    }
    if val == "1"
        || val.eq_ignore_ascii_case("on")
        || val.eq_ignore_ascii_case("true")
        || val.eq_ignore_ascii_case("yes")
    {
        return HapticsSetting::ForceOn;
    }
    HapticsSetting::Auto
}

/// Stereo frames from the mixer to the player.
struct Ring {
    data: Box<[[f32; 2]]>,
    start: usize,
    len: usize,
    /// For the log: mixer frames seen, frames dropped, peak before gain.
    frames: u64,
    dropped: u64,
    peak: f32,
}

impl Ring {
    fn new(capacity: usize) -> Self {
        Self {
            data: vec![[0.0; 2]; capacity].into_boxed_slice(),
            start: 0,
            len: 0,
            frames: 0,
            dropped: 0,
            peak: 0.0,
        }
    }

    fn push(&mut self, left: &[f32], right: &[f32]) {
        let cap = self.data.len();
        for (&l, &r) in left.iter().zip(right) {
            if self.len == cap {
                self.start = (self.start + 1) % cap;
                self.len -= 1;
                self.dropped += 1;
            }
            self.data[(self.start + self.len) % cap] = [l, r];
            self.len += 1;
            self.peak = self.peak.max(l.abs()).max(r.abs());
        }
        self.frames += 1;
    }

    /// Takes up to `out.len()` frames; returns how many.
    fn pop_into(&mut self, out: &mut [[f32; 2]]) -> usize {
        let n = out.len().min(self.len);
        let cap = self.data.len();
        for (i, o) in out[..n].iter_mut().enumerate() {
            *o = self.data[(self.start + i) % cap];
        }
        self.start = (self.start + n) % cap;
        self.len -= n;
        n
    }

    /// Drops the oldest frames beyond `max`, so latency stays bounded when
    /// the mixer runs a little faster than the controller.
    fn trim(&mut self, max: usize) {
        if self.len > max {
            let extra = self.len - max;
            self.start = (self.start + extra) % self.data.len();
            self.len = max;
            self.dropped += extra as u64;
        }
    }

    fn clear(&mut self) {
        self.start = 0;
        self.len = 0;
    }
}

static RING_STATE: Mutex<Option<Ring>> = Mutex::new(None);
static SPEAKER_RING: Mutex<Option<Ring>> = Mutex::new(None);

fn lock() -> std::sync::MutexGuard<'static, Option<Ring>> {
    RING_STATE.lock().unwrap_or_else(|e| e.into_inner())
}

fn lock_speaker() -> std::sync::MutexGuard<'static, Option<Ring>> {
    SPEAKER_RING.lock().unwrap_or_else(|e| e.into_inner())
}

fn clear_rings() {
    if let Some(ring) = lock().as_mut() {
        ring.clear();
    }
    if let Some(ring) = lock_speaker().as_mut() {
        ring.clear();
    }
}

/// Writes `frames` (stereo, before gain) into `out`, an interleaved buffer of
/// `channels` channels, on channels 3 and 4; every other channel is zero.
fn interleave(frames: &[[f32; 2]], gain: f32, channels: usize, out: &mut [f32]) {
    out.fill(0.0);
    if channels < 4 {
        return;
    }
    for (frame, o) in frames.iter().zip(out.chunks_exact_mut(channels)) {
        o[2] = (frame[0] * gain).clamp(-1.0, 1.0);
        o[3] = (frame[1] * gain).clamp(-1.0, 1.0);
    }
}

fn interleave_with_speaker(
    haptics: &[[f32; 2]],
    speaker: &[[f32; 2]],
    gain: f32,
    speaker_gain: f32,
    channels: usize,
    out: &mut [f32],
) {
    interleave(haptics, gain, channels, out);
    if channels < 2 {
        return;
    }
    for (frame, output) in speaker.iter().zip(out.chunks_exact_mut(channels)) {
        output[0] = (frame[0] * speaker_gain).clamp(-1.0, 1.0);
        output[1] = (frame[1] * speaker_gain).clamp(-1.0, 1.0);
    }
}

static BAND_FILTER: std::sync::LazyLock<[f32; BAND_TAPS]> = std::sync::LazyLock::new(|| {
    let i0 = |x: f64| {
        let (mut sum, mut term, mut k) = (1.0, 1.0, 1.0);
        while term > 1e-12 * sum {
            term *= (x / (2.0 * k)).powi(2);
            sum += term;
            k += 1.0;
        }
        sum
    };
    let middle = (BAND_TAPS - 1) as f64 / 2.0;
    let cutoff = 2.0 * BAND_CUTOFF_HZ / f64::from(RATE);
    let taps: Vec<f64> = (0..BAND_TAPS)
        .map(|index| {
            let offset = index as f64 - middle;
            let sinc = if offset == 0.0 {
                1.0
            } else {
                (std::f64::consts::PI * cutoff * offset).sin()
                    / (std::f64::consts::PI * cutoff * offset)
            };
            let radius = offset / middle;
            sinc * i0(BAND_BETA * (1.0 - radius * radius).sqrt()) / i0(BAND_BETA)
        })
        .collect();
    let sum: f64 = taps.iter().sum();
    std::array::from_fn(|index| (taps[index] / sum) as f32)
});

fn band_enabled(raw: Option<&str>) -> bool {
    !matches!(raw.map(str::trim), Some("0" | "off"))
}

fn band_on() -> bool {
    static ON: std::sync::LazyLock<bool> = std::sync::LazyLock::new(|| {
        band_enabled(std::env::var("LARP_HAPTICS_BAND").ok().as_deref())
    });
    *ON
}

#[derive(Clone)]
struct Band {
    history: Box<[[f32; 2 * BAND_TAPS]; 2]>,
    at: usize,
}

impl Band {
    fn new() -> Self {
        Self {
            history: Box::new([[0.0; 2 * BAND_TAPS]; 2]),
            at: 0,
        }
    }

    fn push(&mut self, frame: [f32; 2]) -> [f32; 2] {
        for (history, sample) in self.history.iter_mut().zip(frame) {
            let sample = if sample.is_finite() {
                sample.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            history[self.at] = sample;
            history[self.at + BAND_TAPS] = sample;
        }
        self.at = (self.at + 1) % BAND_TAPS;
        let start = self.at;
        self.history.each_ref().map(|history| {
            band_dot(&history[start..start + BAND_TAPS], &BAND_FILTER[..]).clamp(-1.0, 1.0)
        })
    }

    fn actuators(&mut self, channels: usize, out: &mut [f32]) {
        if channels < 4 {
            return;
        }
        for output in out.chunks_exact_mut(channels) {
            let [left, right] = self.push([output[2], output[3]]);
            output[2] = left;
            output[3] = right;
        }
    }
}

fn band_dot(a: &[f32], b: &[f32]) -> f32 {
    let mut lanes = [0.0f32; 8];
    let (a8, b8) = (a.chunks_exact(8), b.chunks_exact(8));
    let tail: f32 = a8
        .remainder()
        .iter()
        .zip(b8.remainder())
        .map(|(x, y)| x * y)
        .sum();
    for (x, y) in a8.zip(b8) {
        for lane in 0..8 {
            lanes[lane] += x[lane] * y[lane];
        }
    }
    lanes.iter().sum::<f32>() + tail
}

fn speaker_gain_from_text(text: Option<&str>) -> f32 {
    let db = text
        .and_then(|value| value.trim().parse::<f32>().ok())
        .filter(|value| value.is_finite())
        .unwrap_or(0.0)
        .clamp(-24.0, 24.0);
    10.0f32.powf(db / 20.0)
}

fn speaker_gain_from_env() -> f32 {
    speaker_gain_from_text(std::env::var("LARP_DS_SPEAKER_GAIN_DB").ok().as_deref())
}

pub(super) fn speaker_live() -> bool {
    speaker_route_enabled(
        ACTIVE.load(Ordering::Acquire),
        PLAYING.load(Ordering::Acquire),
        SPEAKER_ENABLED.load(Ordering::Acquire),
        PAD_GROUP.load(Ordering::Acquire) != 0,
        !LIVE_DISABLED.load(Ordering::Acquire) && !STOPPING.load(Ordering::Acquire),
        super::Feedback::current().allows(),
    )
}

fn speaker_route_enabled(
    active: bool,
    playing: bool,
    speaker_enabled: bool,
    pad_group_ready: bool,
    haptics_enabled: bool,
    feedback_enabled: bool,
) -> bool {
    active && playing && speaker_enabled && pad_group_ready && haptics_enabled && feedback_enabled
}

pub(super) fn feedback_changed() {
    refresh_route_six();
}

fn route_six() -> u32 {
    if speaker_live() { 6 } else { 2 }
}

fn refresh_route_six() {
    let slot = ROUTE_SLOT.load(Ordering::Acquire);
    if slot != 0 {
        unsafe { (*(slot as *const AtomicU32)).store(route_six(), Ordering::Relaxed) };
    }
    let slot = RADIO_SLOT.load(Ordering::Acquire);
    if slot != 0 {
        unsafe { (*(slot as *const AtomicU32)).store(u32::from(radio_on()), Ordering::Relaxed) };
    }
    let on = radio_on();
    if RADIO_WAS_ON.swap(on, Ordering::Relaxed) != on {
        RADIO_GEN.fetch_add(1, Ordering::Relaxed);
    }
}

fn radio_on() -> bool {
    police_radio_route_enabled(RADIO.load(Ordering::Relaxed), speaker_live())
}

fn police_radio_route_enabled(radio_enabled: bool, speaker_is_live: bool) -> bool {
    radio_enabled && speaker_is_live
}

fn parse_radio(raw: &str) -> bool {
    let value = raw.trim();
    !(value == "0"
        || value.eq_ignore_ascii_case("off")
        || value.eq_ignore_ascii_case("false")
        || value.eq_ignore_ascii_case("no"))
}

fn radio_needs_restart(seen: &mut Vec<(usize, u32)>, emitter: usize, generation: u32) -> bool {
    if generation == 0 {
        return false;
    }
    if let Some(entry) = seen.iter_mut().find(|(address, _)| *address == emitter) {
        if entry.1 == generation {
            return false;
        }
        entry.1 = generation;
        return true;
    }
    if seen.len() >= 64 {
        seen.remove(0);
    }
    seen.push((emitter, generation));
    true
}

#[cfg(windows)]
extern "system" fn radio_update(emitter: usize, a: usize, b: usize, c: usize) -> usize {
    let generation = RADIO_GEN.load(Ordering::Relaxed);
    let restart = emitter != 0
        && radio_needs_restart(
            &mut RADIO_SEEN.lock().unwrap_or_else(|error| error.into_inner()),
            emitter,
            generation,
        );
    let base = RADIO_BASE.load(Ordering::Acquire);
    if restart && base != 0 {
        unsafe {
            let sound_of: extern "system" fn(usize) -> usize =
                std::mem::transmute(base + SOUND_OF_HANDLE);
            let stop: extern "system" fn(usize, u8, u32) = std::mem::transmute(base + SOUND_STOP);
            let sound = sound_of(emitter + RADIO_SOUND_B);
            if sound != 0 {
                stop(sound, 1, SOUND_STOP_HASH);
                tracing::info!(
                    emitter = format_args!("{emitter:#x}"),
                    "haptics: police radio restarted on its new route"
                );
            }
        }
    }
    let original: extern "system" fn(usize, usize, usize, usize) -> usize =
        unsafe { std::mem::transmute(RADIO_ORIGINAL.load(Ordering::Acquire)) };
    original(emitter, a, b, c)
}

fn radio_stub(at: usize, flag: usize, back: usize) -> Option<[u8; 44]> {
    let displacement = i32::try_from(flag as i64 - (at + 19) as i64).ok()?;
    let mut code = [0u8; 44];
    code[..9].copy_from_slice(&RADIO_GROUP_STORE_BYTES);
    code[9..11].copy_from_slice(&[0xf7, 0x05]);
    code[11..15].copy_from_slice(&displacement.to_le_bytes());
    code[15..19].copy_from_slice(&1u32.to_le_bytes());
    code[19..21].copy_from_slice(&[0x74, 30 - 21]);
    code[21..30].copy_from_slice(&RADIO_ROUTE_STORE);
    code[30..32].copy_from_slice(&[0xff, 0x25]);
    code[36..44].copy_from_slice(&(back as u64).to_le_bytes());
    Some(code)
}

#[cfg(windows)]
extern "system" fn speaker_route(_engine: usize, _route: u32, _flag: u32) -> i32 {
    if speaker_live() {
        ROUTED.fetch_add(1, Ordering::Relaxed);
        PAD_ID.load(Ordering::Relaxed) as i32
    } else {
        0
    }
}

#[cfg(windows)]
unsafe extern "system" fn after_pad_haptics(manager: usize, group: usize) -> usize {
    let base = IMAGE.load(Ordering::Acquire);
    let register: unsafe extern "system" fn(usize, usize) -> usize =
        unsafe { std::mem::transmute(base + REGISTER_GROUP) };
    let result = unsafe { register(manager, group) };
    unsafe { make_pad_group(base, manager) };
    result
}

#[cfg(windows)]
unsafe fn make_pad_group(base: usize, manager: usize) {
    if manager == 0 || PAD_MANAGER.swap(manager, Ordering::AcqRel) == manager {
        return;
    }
    unsafe {
        let capacity = std::ptr::read_volatile((manager + GROUP_CAPACITY) as *const u32);
        let count = std::ptr::read_volatile((manager + GROUP_COUNT) as *const u32);
        let registered = std::ptr::read_volatile((manager + REGISTERED_COUNT) as *const i32);
        let groups = std::ptr::read_volatile((manager + GROUPS) as *const usize);
        if count >= capacity || !(0..REGISTERED_MAX).contains(&registered) || groups == 0 {
            tracing::warn!(
                count,
                capacity,
                registered,
                "haptics: no room for the Pad speaker group"
            );
            return;
        }
        let create: unsafe extern "system" fn(usize, *const u8, u32, u8, u8, i32) -> usize =
            std::mem::transmute(base + CREATE_GROUP);
        let group = create(manager, c"Pad".as_ptr().cast(), 8, 1, 0, -1);
        if group == 0 || group < groups || !(group - groups).is_multiple_of(GROUP_SIZE) {
            tracing::warn!("haptics: the title did not create the Pad speaker group");
            return;
        }
        let register: unsafe extern "system" fn(usize, usize) -> usize =
            std::mem::transmute(base + REGISTER_GROUP);
        register(manager, group);
        let id = ((group - groups) / GROUP_SIZE) as u32;
        PAD_ID.store(id, Ordering::Relaxed);
        PAD_GROUP.store(group, Ordering::Release);
        refresh_route_six();
        tracing::info!(
            id,
            group = format_args!("{group:#x}"),
            "haptics: created the Pad speaker group"
        );
    }
}

#[cfg(windows)]
unsafe fn alloc_near(base: usize) -> *mut u8 {
    use windows_sys::Win32::System::Memory::{
        MEM_COMMIT, MEM_RESERVE, PAGE_EXECUTE_READWRITE, VirtualAlloc,
    };
    const GRANULE: usize = 0x1_0000;
    const REACH: usize = 0x6000_0000;
    let mut at = (base & !(GRANULE - 1)).saturating_sub(GRANULE);
    let lowest = base.saturating_sub(REACH).max(GRANULE);
    while at >= lowest {
        let page = unsafe {
            VirtualAlloc(
                at as *const _,
                0x1000,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_EXECUTE_READWRITE,
            )
        };
        if !page.is_null() {
            return page.cast();
        }
        at -= GRANULE;
    }
    std::ptr::null_mut()
}

#[cfg(windows)]
unsafe fn patch_image_sites(base: usize, sites: &[(usize, &[u8])]) -> bool {
    use windows_sys::Win32::System::Memory::{PAGE_EXECUTE_READWRITE, VirtualProtect};
    let mut protections = Vec::with_capacity(sites.len());
    for &(at, bytes) in sites {
        let mut old = 0;
        if unsafe {
            VirtualProtect(
                (base + at) as *const _,
                bytes.len(),
                PAGE_EXECUTE_READWRITE,
                &mut old,
            )
        } == 0
        {
            for (protected_at, len, protection) in protections.into_iter().rev() {
                let mut ignored = 0;
                unsafe {
                    VirtualProtect(
                        (base + protected_at) as *const _,
                        len,
                        protection,
                        &mut ignored,
                    );
                }
            }
            return false;
        }
        protections.push((at, bytes.len(), old));
    }
    for &(at, bytes) in sites {
        unsafe {
            std::ptr::copy_nonoverlapping(bytes.as_ptr(), (base + at) as *mut u8, bytes.len())
        };
    }
    for (at, len, protection) in protections.into_iter().rev() {
        let mut ignored = 0;
        unsafe { VirtualProtect((base + at) as *const _, len, protection, &mut ignored) };
    }
    true
}

#[cfg(windows)]
unsafe fn hook_pad_speaker(base: usize, size: usize) -> bool {
    let route_entry = ROUTE_TABLE + (ROUTE_SPEAKER - ROUTE_FIRST) * 4;
    let haptics_entry = ROUTE_TABLE + (ROUTE_HAPTICS - ROUTE_FIRST) * 4;
    let in_image = |at: usize, len: usize| at.checked_add(len).is_some_and(|end| end <= size);
    let bytes = |at: usize, len: usize| unsafe {
        std::slice::from_raw_parts((base + at) as *const u8, len)
    };
    let table = |at: usize| unsafe { std::ptr::read_unaligned((base + at) as *const i32) };
    let points_at =
        |at: usize, target: usize| (ROUTE_TABLE as i64 + i64::from(table(at))) == target as i64;
    let radio_sites_in_image = in_image(RADIO_GROUP_STORE, RADIO_GROUP_STORE_BYTES.len())
        && in_image(RADIO_UPDATE, RADIO_UPDATE_PROLOGUE.len())
        && in_image(SOUND_OF_HANDLE, SOUND_OF_HANDLE_PROLOGUE.len())
        && in_image(SOUND_STOP, SOUND_STOP_PROLOGUE.len());
    let radio_signatures_match = radio_sites_in_image
        && bytes(RADIO_GROUP_STORE, RADIO_GROUP_STORE_BYTES.len()) == RADIO_GROUP_STORE_BYTES
        && bytes(RADIO_UPDATE, RADIO_UPDATE_PROLOGUE.len()) == RADIO_UPDATE_PROLOGUE
        && bytes(SOUND_OF_HANDLE, SOUND_OF_HANDLE_PROLOGUE.len()) == SOUND_OF_HANDLE_PROLOGUE
        && bytes(SOUND_STOP, SOUND_STOP_PROLOGUE.len()) == SOUND_STOP_PROLOGUE;
    if !radio_sites_in_image || !radio_signatures_match {
        tracing::warn!(
            sites_in_image = radio_sites_in_image,
            signatures_match = radio_signatures_match,
            "haptics: police radio route signature mismatch; generic speaker route will still be installed"
        );
    }
    if !in_image(PAD_HAPTICS_TAIL, PAD_HAPTICS_TAIL_BYTES.len())
        || !in_image(ROUTE_REWRITE, ROUTE_REWRITE_BYTES.len())
        || !in_image(ROUTE6_BRANCH, ROUTE6_BRANCH_BYTES.len())
        || !in_image(REGISTER_GROUP, REGISTER_GROUP_PROLOGUE.len())
        || !in_image(CREATE_GROUP, CREATE_GROUP_PROLOGUE.len())
        || !in_image(route_entry, 4)
        || !in_image(haptics_entry, 4)
    {
        tracing::warn!("haptics: speaker route offsets are outside the title image");
        return false;
    }
    if bytes(PAD_HAPTICS_TAIL, PAD_HAPTICS_TAIL_BYTES.len()) != PAD_HAPTICS_TAIL_BYTES
        || bytes(ROUTE_REWRITE, ROUTE_REWRITE_BYTES.len()) != ROUTE_REWRITE_BYTES
        || bytes(ROUTE6_BRANCH, ROUTE6_BRANCH_BYTES.len()) != ROUTE6_BRANCH_BYTES
        || bytes(REGISTER_GROUP, REGISTER_GROUP_PROLOGUE.len()) != REGISTER_GROUP_PROLOGUE
        || bytes(CREATE_GROUP, CREATE_GROUP_PROLOGUE.len()) != CREATE_GROUP_PROLOGUE
        || !points_at(route_entry, ROUTE_NONE_TARGET)
        || !points_at(haptics_entry, ROUTE_HAPTICS_TARGET)
    {
        tracing::warn!(
            pad_tail =
                bytes(PAD_HAPTICS_TAIL, PAD_HAPTICS_TAIL_BYTES.len()) == PAD_HAPTICS_TAIL_BYTES,
            route_rewrite = bytes(ROUTE_REWRITE, ROUTE_REWRITE_BYTES.len()) == ROUTE_REWRITE_BYTES,
            route6_branch = bytes(ROUTE6_BRANCH, ROUTE6_BRANCH_BYTES.len()) == ROUTE6_BRANCH_BYTES,
            register_group =
                bytes(REGISTER_GROUP, REGISTER_GROUP_PROLOGUE.len()) == REGISTER_GROUP_PROLOGUE,
            create_group =
                bytes(CREATE_GROUP, CREATE_GROUP_PROLOGUE.len()) == CREATE_GROUP_PROLOGUE,
            route_table = points_at(route_entry, ROUTE_NONE_TARGET)
                && points_at(haptics_entry, ROUTE_HAPTICS_TARGET),
            "haptics: speaker route signature mismatch; route 6 stays on the TV"
        );
        return false;
    }
    let page = unsafe { alloc_near(base) };
    if page.is_null() {
        tracing::warn!("haptics: could not allocate code for the speaker route hook");
        return false;
    }
    let page = page as usize;
    let tail_stub = page;
    let route_stub = page + 16;
    let rewrite_stub = page + 32;
    let route_slot = page + 64;
    let radio_flag = page + 72;
    let radio_at = page + 96;
    let update_trampoline = page + 160;
    let update_stub = page + 208;
    let jump = |to: usize| {
        let mut output = [0xff, 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        output[6..].copy_from_slice(&(to as u64).to_le_bytes());
        output
    };
    let rel = |from: usize, to: usize| i32::try_from(to as i64 - from as i64).ok();
    let (Some(tail_rel), Some(route_rel), Some(rewrite_rel), Some(slot_rel)) = (
        rel(base + PAD_HAPTICS_TAIL + 5, tail_stub),
        rel(base + ROUTE_TABLE, route_stub),
        rel(base + ROUTE_REWRITE + 5, rewrite_stub),
        rel(rewrite_stub + 6, route_slot),
    ) else {
        tracing::warn!("haptics: speaker route hook is outside relative-jump range");
        return false;
    };
    unsafe {
        let after = jump(after_pad_haptics as *const () as usize);
        std::ptr::copy_nonoverlapping(after.as_ptr(), tail_stub as *mut u8, after.len());
        let route = jump(speaker_route as *const () as usize);
        std::ptr::copy_nonoverlapping(route.as_ptr(), route_stub as *mut u8, route.len());
        let mut load_route = [0x8b, 0x3d, 0, 0, 0, 0];
        load_route[2..].copy_from_slice(&slot_rel.to_le_bytes());
        std::ptr::copy_nonoverlapping(
            load_route.as_ptr(),
            rewrite_stub as *mut u8,
            load_route.len(),
        );
        let back = jump(base + ROUTE_REWRITE_NEXT);
        std::ptr::copy_nonoverlapping(back.as_ptr(), (rewrite_stub + 6) as *mut u8, back.len());
        (*(route_slot as *const AtomicU32)).store(2, Ordering::Relaxed);
    }
    let mut tail = [0xe9, 0, 0, 0, 0];
    tail[1..].copy_from_slice(&tail_rel.to_le_bytes());
    let mut rewrite = [0xe9, 0, 0, 0, 0];
    rewrite[1..].copy_from_slice(&rewrite_rel.to_le_bytes());
    if !unsafe {
        patch_image_sites(
            base,
            &[
                (PAD_HAPTICS_TAIL, &tail),
                (route_entry, &route_rel.to_le_bytes()),
                (ROUTE6_BRANCH, &ROUTE6_BRANCH_NOP),
                (ROUTE_REWRITE, &rewrite),
            ],
        )
    } {
        tracing::warn!("haptics: could not patch title image for speaker routing");
        return false;
    }
    tracing::info!("haptics: generic DualSense speaker route installed");
    ROUTE_SLOT.store(route_slot, Ordering::Release);
    refresh_route_six();

    if !radio_sites_in_image || !radio_signatures_match {
        tracing::warn!(
            sites_in_image = radio_sites_in_image,
            "haptics: police radio route hook is unavailable; other DualSense speaker sounds remain routed"
        );
        return true;
    }
    let (Some(update_rel), Some(radio), Some(radio_rel)) = (
        rel(base + RADIO_UPDATE + 5, update_stub),
        radio_stub(radio_at, radio_flag, base + RADIO_GROUP_STORE_NEXT),
        rel(base + RADIO_GROUP_STORE + 5, radio_at),
    ) else {
        tracing::warn!(
            "haptics: police radio route hook is out of range; other speaker sounds remain routed"
        );
        return true;
    };
    unsafe {
        std::ptr::copy_nonoverlapping(radio.as_ptr(), radio_at as *mut u8, radio.len());
        (*(radio_flag as *const AtomicU32)).store(0, Ordering::Relaxed);
        std::ptr::copy_nonoverlapping(
            RADIO_UPDATE_PROLOGUE.as_ptr(),
            update_trampoline as *mut u8,
            RADIO_UPDATE_PROLOGUE.len(),
        );
        let update_back = jump(base + RADIO_UPDATE + RADIO_UPDATE_PROLOGUE.len());
        std::ptr::copy_nonoverlapping(
            update_back.as_ptr(),
            (update_trampoline + RADIO_UPDATE_PROLOGUE.len()) as *mut u8,
            update_back.len(),
        );
        let update_hook = jump(radio_update as *const () as usize);
        std::ptr::copy_nonoverlapping(
            update_hook.as_ptr(),
            update_stub as *mut u8,
            update_hook.len(),
        );
    }
    let mut update = [0xe9, 0, 0, 0, 0];
    update[1..].copy_from_slice(&update_rel.to_le_bytes());
    let mut radio_patch = [0xe9, 0, 0, 0, 0, 0x0f, 0x1f, 0x40, 0x00];
    radio_patch[1..5].copy_from_slice(&radio_rel.to_le_bytes());
    RADIO.store(
        parse_radio(&std::env::var("LARP_DS_POLICE_RADIO").unwrap_or_default()),
        Ordering::Relaxed,
    );
    if !unsafe {
        patch_image_sites(
            base,
            &[(RADIO_GROUP_STORE, &radio_patch), (RADIO_UPDATE, &update)],
        )
    } {
        tracing::warn!(
            "haptics: police radio route could not be patched; other speaker sounds remain routed"
        );
        return true;
    }
    RADIO_SLOT.store(radio_flag, Ordering::Release);
    RADIO_ORIGINAL.store(update_trampoline, Ordering::Release);
    RADIO_BASE.store(base, Ordering::Release);
    refresh_route_six();
    true
}

/// Whether the controller's USB audio endpoint currently owns its rumble.
pub(super) fn usb_rumble_active() -> bool {
    ACTIVE.load(Ordering::Acquire)
        && PLAYING.load(Ordering::Acquire)
        && !LIVE_DISABLED.load(Ordering::Acquire)
        && !STOPPING.load(Ordering::Acquire)
}

/// Applies the USB DualSense routing rule from the PS5 runtime. While the
/// controller audio endpoint is live, its ordinary motors are synthesized
/// into audio channels 3 and 4 and the HID rumble report is kept at zero. The
/// DualSense switches out of audio-haptics mode for a nonzero HID rumble
/// report, even before an audio buffer has carried the synthesized motor.
/// With no live endpoint, preserve the HID motor fallback.
pub(super) fn route_usb_rumble(usb_dualsense: bool, motors: (u16, u16)) -> (u16, u16) {
    if !usb_dualsense {
        return motors;
    }
    let routed = usb_rumble_route(usb_rumble_active(), motors);
    RUMBLE.store(routed.0, Ordering::Relaxed);
    if routed.0 != 0 && !RUMBLE_ROUTE_DESCRIBED.swap(true, Ordering::Relaxed) {
        tracing::info!(
            heavy = motors.0,
            light = motors.1,
            "haptics: USB DualSense motor requests are synthesized on actuator audio channels 3 and 4; HID rumble remains zero while the audio player runs"
        );
    }
    routed.1
}

fn usb_rumble_route(active: bool, motors: (u16, u16)) -> (u32, (u16, u16)) {
    let packed = if active {
        u32::from(motors.0) << 16 | u32::from(motors.1)
    } else {
        0
    };
    (packed, if active { (0, 0) } else { motors })
}

fn wanted_rumble() -> (u16, u16) {
    let packed = RUMBLE.load(Ordering::Relaxed);
    ((packed >> 16) as u16, packed as u16)
}

/// Synthesizes the title's heavy and light motors as the PS5 plays them on
/// the DualSense actuators, preserving phase and gliding level between buffers.
#[derive(Default)]
struct RumbleSynth {
    phase: [f32; 2],
    level: [f32; 2],
}

impl RumbleSynth {
    fn sounding(&self, motors: (u16, u16)) -> bool {
        motors != (0, 0) || self.level.iter().any(|&level| level > 1e-4)
    }

    fn add(&mut self, motors: (u16, u16), channels: usize, out: &mut [f32]) {
        if channels < 4 {
            return;
        }
        let target = [motors.0, motors.1].map(|motor| RUMBLE_FULL * f32::from(motor) / 65535.0);
        let glide = 1.0 - (-1.0 / (RUMBLE_GLIDE_S * RATE as f32)).exp();
        let step = [RUMBLE_LOW_HZ, RUMBLE_HIGH_HZ].map(|hz| hz / RATE as f32);
        for frame in out.chunks_exact_mut(channels) {
            for index in 0..2 {
                self.level[index] += (target[index] - self.level[index]) * glide;
                if self.level[index] > 1e-6 {
                    let wave =
                        (self.phase[index] * std::f32::consts::TAU).sin() * self.level[index];
                    frame[2 + index] = (frame[2 + index] + wave).clamp(-1.0, 1.0);
                }
                self.phase[index] = (self.phase[index] + step[index]).fract();
            }
        }
    }
}

/// Toggles the PS5-only haptic layers while USB DualSense haptics are actually
/// playing. Restore the Xbox branch when disabled or when the player stops.
#[cfg(windows)]
fn sync_ps5_layers() {
    let at = PS5_LAYERS_AT.load(Ordering::Acquire);
    if at == 0 {
        return;
    }
    let want = usb_rumble_active();
    if PS5_LAYERS_PATCHED.load(Ordering::Acquire) == want {
        return;
    }
    let _guard = PS5_LAYERS_LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    if PS5_LAYERS_PATCHED.load(Ordering::Relaxed) == want {
        return;
    }
    use windows_sys::Win32::System::Memory::{PAGE_EXECUTE_READWRITE, VirtualProtect};
    let bytes = if want {
        PS5_LAYERS_GATE_PATCH
    } else {
        PS5_LAYERS_GATE_BYTES
    };
    let mut old = 0;
    // SAFETY: the checked two-byte gate lies in the mapped title image.
    unsafe {
        if VirtualProtect(
            at as *const _,
            bytes.len(),
            PAGE_EXECUTE_READWRITE,
            &mut old,
        ) == 0
        {
            tracing::warn!("haptics: could not update the PS5 haptic-layer gate");
            return;
        }
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), at as *mut u8, bytes.len());
        VirtualProtect(at as *const _, bytes.len(), old, &mut old);
    }
    PS5_LAYERS_PATCHED.store(want, Ordering::Release);
    tracing::info!(
        on = want,
        "haptics: PS5 haptic layers {}",
        if want { "enabled" } else { "disabled" }
    );
}

/// The actuator gain's range in dB, for the variable and the F10 row alike.
const GAIN_DB_RANGE: std::ops::RangeInclusive<f32> = -24.0..=24.0;

/// The linear actuator gain for `db`, clamped to [`GAIN_DB_RANGE`]; `None`
/// for NaN or an infinity.
fn linear_gain(db: f32) -> Option<f32> {
    db.is_finite()
        .then(|| 10f32.powf(db.clamp(*GAIN_DB_RANGE.start(), *GAIN_DB_RANGE.end()) / 20.0))
}

/// The start gain from `LARP_HAPTICS_GAIN_DB`'s text: [`DEFAULT_GAIN_DB`]
/// when it is unset or not a number, and clamped like the F10 row, so a
/// value such as `40` cannot turn every effect into a clipped full-strength
/// buzz.
fn gain_from_text(text: Option<&str>) -> f32 {
    let db = text
        .and_then(|v| v.trim().parse::<f32>().ok())
        .filter(|db| db.is_finite());
    if let Some(db) = db.filter(|db| !GAIN_DB_RANGE.contains(db)) {
        tracing::warn!(db, "LARP_HAPTICS_GAIN_DB is outside -24..+24 dB; clamped");
    }
    db.and_then(linear_gain)
        .unwrap_or_else(|| 10f32.powf(DEFAULT_GAIN_DB / 20.0))
}

fn gain_from_env() -> f32 {
    gain_from_text(std::env::var("LARP_HAPTICS_GAIN_DB").ok().as_deref())
}

/// The `PadHaptics` group, once the title has made it.
///
/// # Safety
/// The title's image is mapped at `base`.
unsafe fn pad_haptics_group(base: usize) -> Option<usize> {
    // SAFETY: globals of the mapped image; the manager and its groups are the
    // title's, alive while its mixer runs.
    unsafe {
        let manager = std::ptr::read_volatile((base + MANAGER) as *const usize);
        if manager == 0 {
            return None;
        }
        let id = std::ptr::read_volatile((base + PAD_HAPTICS_ID) as *const u16);
        let count = std::ptr::read_volatile((manager + GROUP_COUNT) as *const u32);
        let groups = std::ptr::read_volatile((manager + GROUPS) as *const usize);
        (id != 0xffff && u32::from(id) < count && groups != 0)
            .then(|| groups + usize::from(id) * GROUP_SIZE)
    }
}

/// In front of the mixer's per-group output step.
unsafe extern "system" fn output_step(group: usize) -> usize {
    #[cfg(all(windows, feature = "diagnostics"))]
    // SAFETY: the displaced prologue reads this live group's output object.
    unsafe {
        cadence::observe(group);
    }
    let feedback = super::Feedback::current();
    if feedback.enabled() && ACTIVE.load(Ordering::Relaxed) {
        let base = IMAGE.load(Ordering::Relaxed);
        // SAFETY: the title's group, on its mixer thread, after the frame's mix and effects.
        unsafe {
            if pad_haptics_group(base) == Some(group) {
                take(group, feedback);
            } else if group != 0
                && PAD_GROUP.load(Ordering::Acquire) == group
                && SPEAKER_ENABLED.load(Ordering::Acquire)
            {
                take_speaker(group, feedback);
            }
        }
    }
    let original = TRAMPOLINE.load(Ordering::Relaxed);
    // SAFETY: our trampoline executes the displaced prologue and jumps back.
    unsafe {
        std::mem::transmute::<usize, unsafe extern "system" fn(usize) -> usize>(original)(group)
    }
}

/// Copies the `Pad` mix group into the speaker ring, folding multichannel
/// title layouts to stereo and omitting LFE.
unsafe fn take_speaker(group: usize, feedback: super::Feedback) {
    unsafe {
        let channels = std::ptr::read_volatile((group + GROUP_CHANNELS) as *const u32) as usize;
        let buffers = (group + GROUP_BUFFERS) as *const *const f32;
        if LOG.load(Ordering::Relaxed) && !PAD_DESCRIBED.swap(true, Ordering::Relaxed) {
            tracing::info!(
                group = format_args!("{group:#x}"),
                channels,
                "haptics: first Pad speaker frame"
            );
        }
        if channels == 0 {
            return;
        }
        let mut stereo = [[0.0f32; 2]; FRAME];
        if channels <= 2 {
            let left = *buffers;
            let right = if channels == 2 { *buffers.add(1) } else { left };
            if left.is_null() || right.is_null() {
                return;
            }
            let left = std::slice::from_raw_parts(left, FRAME);
            let right = std::slice::from_raw_parts(right, FRAME);
            for (frame, (&l, &r)) in stereo.iter_mut().zip(left.iter().zip(right)) {
                *frame = [l, r];
            }
        } else {
            for channel in 0..channels.min(8) {
                let pointer = *buffers.add(channel);
                if pointer.is_null() || channel == 3 {
                    continue;
                }
                let samples = std::slice::from_raw_parts(pointer, FRAME);
                let (left_gain, right_gain) = match channel {
                    0 | 4 | 6 => (1.0, 0.0),
                    1 | 5 | 7 => (0.0, 1.0),
                    _ => (
                        std::f32::consts::FRAC_1_SQRT_2,
                        std::f32::consts::FRAC_1_SQRT_2,
                    ),
                };
                for (frame, &sample) in stereo.iter_mut().zip(samples) {
                    frame[0] += sample * left_gain;
                    frame[1] += sample * right_gain;
                }
            }
        }
        if feedback.allows()
            && SPEAKER_ENABLED.load(Ordering::Relaxed)
            && let Some(ring) = lock_speaker().as_mut()
        {
            let peak = stereo.iter().fold(0.0f32, |peak, [left, right]| {
                peak.max(left.abs()).max(right.abs())
            });
            if peak > 1e-5 && !PAD_NON_SILENT_DESCRIBED.swap(true, Ordering::Relaxed) {
                tracing::info!(
                    channels,
                    peak_db = 20.0 * peak.log10(),
                    "haptics: first non-silent Pad speaker mix frame"
                );
            }
            let mut left = [0.0f32; FRAME];
            let mut right = [0.0f32; FRAME];
            for (index, [l, r]) in stereo.into_iter().enumerate() {
                left[index] = l;
                right[index] = r;
            }
            ring.push(&left, &right);
        }
    }
}

/// Copies the group's frame into the ring.
///
/// # Safety
/// `group` is the title's `PadHaptics` group, during its output step.
unsafe fn take(group: usize, feedback: super::Feedback) {
    // SAFETY: fields of the title's group; its buffers hold FRAME floats each.
    unsafe {
        let channels = std::ptr::read_volatile((group + GROUP_CHANNELS) as *const u32) as usize;
        let buffers = (group + GROUP_BUFFERS) as *const *const f32;
        if LOG.load(Ordering::Relaxed) && !DESCRIBED.swap(true, Ordering::Relaxed) {
            tracing::info!(
                group = format_args!("{group:#x}"),
                channels,
                output = format_args!(
                    "{:#x}",
                    std::ptr::read_volatile((group + GROUP_OUTPUT) as *const usize)
                ),
                sends = std::ptr::read_volatile((group + GROUP_SENDS) as *const u32),
                "haptics: first PadHaptics frame"
            );
        }
        if channels == 0 {
            return;
        }
        let left = *buffers;
        let right = if channels >= 2 { *buffers.add(1) } else { left };
        if left.is_null() || right.is_null() {
            return;
        }
        let left = std::slice::from_raw_parts(left, FRAME);
        let right = std::slice::from_raw_parts(right, FRAME);
        if let Some(ring) = lock().as_mut()
            && feedback.allows()
        {
            let peak = left
                .iter()
                .zip(right)
                .fold(0.0f32, |peak, (&left, &right)| {
                    peak.max(left.abs()).max(right.abs())
                });
            if peak > 1e-5 && !PAD_HAPTICS_NON_SILENT_DESCRIBED.swap(true, Ordering::Relaxed) {
                tracing::info!(
                    channels,
                    peak_db = 20.0 * peak.log10(),
                    "haptics: first non-silent PadHaptics actuator mix frame"
                );
            }
            ring.push(left, right);
        }
    }
}

/// Starts the WASAPI player thread and enables ring capture once (at startup
/// when a PlayStation pad is present or `LARP_DS_HAPTICS=1`, or later when a
/// PlayStation pad connects after launch).
#[cfg(windows)]
fn start_player() {
    if STOPPING.load(Ordering::Acquire) || PLAYER_STARTED.swap(true, Ordering::AcqRel) {
        return;
    }
    *lock() = Some(Ring::new(RING));
    *lock_speaker() = Some(Ring::new(RING));
    ACTIVE.store(true, Ordering::Release);
    if let Err(e) = std::thread::Builder::new()
        .name("larp-haptics".into())
        .spawn(player::run)
    {
        ACTIVE.store(false, Ordering::Release);
        PLAYER_STARTED.store(false, Ordering::Release);
        refresh_route_six();
        tracing::warn!(error = %e, "haptics: the player thread did not start");
        return;
    }
    tracing::info!(
        gain_db = format_args!(
            "{:.1}",
            20.0 * f32::from_bits(GAIN.load(Ordering::Relaxed)).log10()
        ),
        speaker = SPEAKER_ENABLED.load(Ordering::Relaxed),
        speaker_gain_db = format_args!(
            "{:.1}",
            20.0 * f32::from_bits(SPEAKER_GAIN.load(Ordering::Relaxed)).log10()
        ),
        band_filter = band_on(),
        log = LOG.load(Ordering::Relaxed),
        "haptics: PadHaptics goes to the DualSense actuators and route 6 goes to its speaker when available"
    );
}

#[cfg(windows)]
static WAKE_SEQ: Mutex<u64> = Mutex::new(0);
#[cfg(windows)]
static WAKE: Condvar = Condvar::new();

#[cfg(windows)]
fn wake_seq() -> u64 {
    *WAKE_SEQ
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

#[cfg(windows)]
fn wake_player() {
    let mut seq = WAKE_SEQ
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    *seq = seq.wrapping_add(1);
    WAKE.notify_all();
}

#[cfg(windows)]
fn wait_for_retry(since_seq: u64, timeout: std::time::Duration) {
    let guard = WAKE_SEQ
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let _ = WAKE.wait_timeout_while(guard, timeout, |seq| {
        *seq == since_seq && !STOPPING.load(Ordering::Acquire)
    });
}

/// Called by [`super::playstation`] when a PlayStation pad connects after
/// launch so USB PadHaptics starts automatically even if the pad was asleep or
/// unplugged at startup, and wakes an already-running player thread immediately
/// on USB replug instead of waiting out the 3-second retry sleep.
#[cfg(windows)]
pub(super) fn on_playstation_connected() {
    if HOOKED.load(Ordering::Acquire)
        && !STOPPING.load(Ordering::Acquire)
        && !LIVE_DISABLED.load(Ordering::Acquire)
    {
        start_player();
        wake_player();
    }
}

/// Updates the USB actuator gain live in dB (clamped to `-24..=24` dB).
#[allow(dead_code)] // live F10 setting in LarpCity; VODKA sets it at start
pub(super) fn set_gain_db(db: f32) {
    if let Some(linear) = linear_gain(db) {
        GAIN.store(linear.to_bits(), Ordering::Relaxed);
    }
}

/// Whether the PadHaptics mixer hook is installed (so live toggling is available).
#[cfg(windows)]
#[allow(dead_code)] // live F10 setting in LarpCity; VODKA sets it at start
pub(super) fn is_hooked() -> bool {
    HOOKED.load(Ordering::Acquire)
}

/// Applies a live USB PadHaptics mode (`"0"`, `"1"`, or `"auto"`) from the F10
/// menu. Returns `true` if applied immediately, or `false` if the mixer hook
/// was disabled at startup (requires restart).
#[cfg(windows)]
#[allow(dead_code)] // live F10 setting in LarpCity; VODKA sets it at start
pub(super) fn set_live_mode(mode: &str) -> bool {
    if !HOOKED.load(Ordering::Acquire) || STOPPING.load(Ordering::Acquire) {
        return false;
    }
    match parse_haptics_setting(Some(mode)) {
        HapticsSetting::Off => {
            LIVE_DISABLED.store(true, Ordering::Release);
            ACTIVE.store(false, Ordering::Release);
            clear_rings();
            refresh_route_six();
        }
        HapticsSetting::ForceOn => {
            LIVE_DISABLED.store(false, Ordering::Release);
            if PLAYER_STARTED.load(Ordering::Acquire) {
                ACTIVE.store(true, Ordering::Release);
            } else {
                start_player();
            }
        }
        HapticsSetting::Auto => {
            LIVE_DISABLED.store(false, Ordering::Release);
            if super::playstation::present() {
                if PLAYER_STARTED.load(Ordering::Acquire) {
                    ACTIVE.store(true, Ordering::Release);
                } else {
                    start_player();
                }
            } else {
                ACTIVE.store(false, Ordering::Release);
                clear_rings();
                refresh_route_six();
            }
        }
    }
    true
}

/// Drop mixed audio without tearing down the controller or overriding the
/// user's choice of haptics backend.
pub(super) fn clear_pending() {
    clear_rings();
}

/// Stops ring capture and signals the WASAPI player thread to stop on exit.
/// Safe and idempotent when called repeatedly or when haptics was never started.
#[cfg(windows)]
pub(super) fn stop() {
    STOPPING.store(true, Ordering::Release);
    ACTIVE.store(false, Ordering::Release);
    clear_pending();
    refresh_route_six();
    wake_player();
}

#[cfg(all(windows, test))]
pub(super) fn player_started_for_test() -> bool {
    PLAYER_STARTED.load(Ordering::Acquire)
}

#[cfg(all(windows, test))]
pub(super) fn reset_for_test() {
    STOPPING.store(false, Ordering::Release);
    ACTIVE.store(false, Ordering::Release);
    LIVE_DISABLED.store(false, Ordering::Release);
}

#[cfg(windows)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum HookDisabledBy {
    Haptics,
    DualSense,
}

// Only Auto consults the HID setting. Explicit haptics can use USB audio
// independently of HID.
#[cfg(windows)]
fn hook_disabled_by(
    setting: HapticsSetting,
    mode: impl FnOnce() -> super::playstation::Mode,
) -> Option<HookDisabledBy> {
    match setting {
        HapticsSetting::Off => Some(HookDisabledBy::Haptics),
        HapticsSetting::Auto if mode() == super::playstation::Mode::Off => {
            Some(HookDisabledBy::DualSense)
        }
        HapticsSetting::Auto | HapticsSetting::ForceOn => None,
    }
}

/// Puts the hook in front of the mixer's output step and starts the player
/// when enabled (on by default when a PlayStation controller is detected or
/// connects later; `LARP_DS_HAPTICS=0` disables it).
///
/// # Safety
/// The image of `size` bytes at `base` stays mapped and nothing of it runs yet.
#[cfg(windows)]
pub(super) unsafe fn apply_asked(base: usize, size: usize) {
    use windows_sys::Win32::System::Memory::{
        MEM_COMMIT, MEM_RESERVE, PAGE_EXECUTE_READWRITE, VirtualAlloc, VirtualProtect,
    };
    let setting = parse_haptics_setting(std::env::var("LARP_DS_HAPTICS").ok().as_deref());
    match hook_disabled_by(setting, super::playstation::mode) {
        Some(HookDisabledBy::Haptics) => {
            #[cfg(feature = "diagnostics")]
            cadence::on_hook(Err(
                "LARP_DS_HAPTICS=0 disables the mixer hook. Restore Auto for haptics and DualSense, then restart.",
            ));
            tracing::debug!("haptics: disabled by LARP_DS_HAPTICS=0");
            return;
        }
        Some(HookDisabledBy::DualSense) => {
            #[cfg(feature = "diagnostics")]
            cadence::on_hook(Err(
                "LARP_DUALSENSE=0 disables the mixer hook with automatic haptics. Restore Auto for DualSense and restart.",
            ));
            tracing::debug!("haptics: skipped because LARP_DUALSENSE=0");
            return;
        }
        None => {}
    }
    LOG.store(
        super::playstation::env_flag("LARP_HAPTICS_LOG"),
        Ordering::Relaxed,
    );
    SPEAKER_ENABLED.store(
        parse_haptics_setting(std::env::var("LARP_DS_SPEAKER").ok().as_deref())
            != HapticsSetting::Off,
        Ordering::Release,
    );
    SPEAKER_GAIN.store(speaker_gain_from_env().to_bits(), Ordering::Relaxed);
    if OUTPUT_STEP + OUTPUT_PROLOGUE.len() > size {
        #[cfg(feature = "diagnostics")]
        cadence::on_hook(Err("mixer output step outside the main image"));
        return;
    }
    let at = base + OUTPUT_STEP;
    // SAFETY: inside the mapped image (checked above); nothing runs yet.
    let found = unsafe { std::slice::from_raw_parts(at as *const u8, OUTPUT_PROLOGUE.len()) };
    if found != OUTPUT_PROLOGUE {
        #[cfg(feature = "diagnostics")]
        cadence::on_hook(Err("unexpected mixer output step prologue"));
        tracing::warn!(
            "haptics: not hooked, the mixer's output step is not the expected code (another build?)"
        );
        return;
    }
    let jump = |to: usize| -> [u8; 14] {
        let mut j = [0xff, 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        j[6..].copy_from_slice(&(to as u64).to_le_bytes());
        j
    };
    // SAFETY: a fresh page of our own for the trampoline.
    let trampoline = unsafe {
        VirtualAlloc(
            std::ptr::null(),
            64,
            MEM_COMMIT | MEM_RESERVE,
            PAGE_EXECUTE_READWRITE,
        )
    }
    .cast::<u8>();
    if trampoline.is_null() {
        #[cfg(feature = "diagnostics")]
        cadence::on_hook(Err("mixer trampoline allocation failed"));
        return;
    }
    // SAFETY: our page: the displaced prologue, then a jump back after it.
    unsafe {
        std::ptr::copy_nonoverlapping(OUTPUT_PROLOGUE.as_ptr(), trampoline, OUTPUT_PROLOGUE.len());
        let back = jump(at + OUTPUT_PROLOGUE.len());
        std::ptr::copy_nonoverlapping(
            back.as_ptr(),
            trampoline.add(OUTPUT_PROLOGUE.len()),
            back.len(),
        );
    }
    GAIN.store(gain_from_env().to_bits(), Ordering::Relaxed);
    TRAMPOLINE.store(trampoline as usize, Ordering::Relaxed);
    IMAGE.store(base, Ordering::Relaxed);
    let mut patch = [0x90u8; OUTPUT_PROLOGUE.len()];
    patch[..14].copy_from_slice(&jump(
        output_step as unsafe extern "system" fn(usize) -> usize as usize,
    ));
    let mut old = 0;
    // SAFETY: the title's function head (checked above), made writable for the write and put back.
    unsafe {
        if VirtualProtect(
            at as *const _,
            patch.len(),
            PAGE_EXECUTE_READWRITE,
            &mut old,
        ) == 0
        {
            #[cfg(feature = "diagnostics")]
            cadence::on_hook(Err("mixer output step not writable"));
            tracing::warn!("haptics: not hooked, the mixer's code would not become writable");
            return;
        }
        std::ptr::copy_nonoverlapping(patch.as_ptr(), at as *mut u8, patch.len());
        VirtualProtect(at as *const _, patch.len(), old, &mut old);
    }
    if !unsafe { hook_pad_speaker(base, size) } {
        tracing::warn!("haptics: the DualSense speaker route was not hooked for this title image");
    }
    if PS5_LAYERS_GATE + PS5_LAYERS_GATE_BYTES.len() <= size
        // SAFETY: the two-byte gate is inside the mapped image.
        && unsafe {
            std::slice::from_raw_parts(
                (base + PS5_LAYERS_GATE) as *const u8,
                PS5_LAYERS_GATE_BYTES.len(),
            )
        } == PS5_LAYERS_GATE_BYTES
    {
        PS5_LAYERS_AT.store(base + PS5_LAYERS_GATE, Ordering::Release);
        tracing::info!("haptics: PS5 vehicle, surface and weapon layers enabled with USB haptics");
    } else {
        tracing::warn!("haptics: PS5 haptic layers not enabled (unexpected title code)");
    }
    HOOKED.store(true, Ordering::Release);
    #[cfg(feature = "diagnostics")]
    cadence::on_hook(Ok(()));
    if setting == HapticsSetting::ForceOn || super::playstation::present() {
        start_player();
    } else {
        tracing::info!(
            "haptics: mixer hook ready in standby (will start automatically when a PlayStation pad connects; LARP_DS_HAPTICS=0 disables)"
        );
    }
}

/// Plays the ring on the controller's audio endpoint.
#[cfg(windows)]
mod player {
    use super::super::Feedback;
    use super::{
        BACKLOG, Band, GAIN, LOG, PAD_HAPTICS_AUDIO_DESCRIBED, RATE, ROUTED,
        RUMBLE_AUDIO_DESCRIBED, RumbleSynth, SPEAKER_AUDIO_DESCRIBED, SPEAKER_GAIN, SPEAKER_RING,
        STOPPING, band_on, interleave_with_speaker, lock, refresh_route_six,
    };
    use std::sync::atomic::Ordering;
    use std::time::{Duration, Instant};

    use windows::Win32::Foundation::PROPERTYKEY;
    use windows::Win32::Media::Audio::{
        AUDCLNT_SHAREMODE_SHARED, DEVICE_STATE_ACTIVE, IAudioClient, IAudioRenderClient, IMMDevice,
        IMMDeviceEnumerator, MMDeviceEnumerator, eRender,
    };
    use windows::Win32::System::Com::StructuredStorage::PropVariantClear;
    use windows::Win32::System::Com::{
        CLSCTX_ALL, COINIT_MULTITHREADED, CoCreateInstance, CoInitializeEx, CoTaskMemFree,
        STGM_READ,
    };
    use windows::Win32::System::Variant::VT_LPWSTR;
    use windows::core::GUID;

    /// `PKEY_Device_FriendlyName`.
    const FRIENDLY_NAME: PROPERTYKEY = PROPERTYKEY {
        fmtid: GUID::from_u128(0xa45c254e_df1c_4efd_8020_67d146a850e0),
        pid: 14,
    };
    /// Buffer asked of WASAPI and how full we keep it (100 ns units / frames).
    const BUFFER_HNS: i64 = 400_000;
    const TARGET_FRAMES: u32 = RATE / 1000 * 25;
    /// `WAVE_FORMAT_IEEE_FLOAT` and `WAVE_FORMAT_EXTENSIBLE`.
    const FLOAT_TAG: u16 = 3;
    const EXTENSIBLE_TAG: u16 = 0xfffe;
    /// `KSDATAFORMAT_SUBTYPE_IEEE_FLOAT`.
    const FLOAT_SUBTYPE: GUID = GUID::from_u128(0x00000003_0000_0010_8000_00aa00389b71);

    pub fn run() {
        // SAFETY: COM on this thread of ours.
        if let Err(e) = unsafe { CoInitializeEx(None, COINIT_MULTITHREADED) }.ok() {
            tracing::warn!(error = %e, "haptics: no COM; not played");
            return;
        }
        let mut announced = false;
        while !STOPPING.load(Ordering::Acquire) {
            let before_probe = super::wake_seq();
            // SAFETY: COM calls with parameters built here.
            match unsafe { find() } {
                Ok(Some((device, name))) => {
                    announced = false;
                    // SAFETY: as above.
                    if let Err(e) = unsafe { play(&device, &name) } {
                        if !STOPPING.load(Ordering::Acquire) {
                            tracing::warn!(error = %e, "haptics: playback stopped; looking for the controller again");
                        }
                    }
                }
                Ok(None) if !announced => {
                    tracing::warn!(
                        "haptics: no 4-channel DualSense audio endpoint (connect it by USB); looking again every few seconds"
                    );
                    announced = true;
                }
                Ok(None) => {}
                Err(e) => tracing::warn!(error = %e, "haptics: could not list audio endpoints"),
            }
            super::clear_rings();
            if STOPPING.load(Ordering::Acquire) {
                break;
            }
            super::wait_for_retry(before_probe, Duration::from_secs(3));
        }
    }

    /// Whether an endpoint name is the controller's.
    pub(super) fn is_dualsense(name: &str) -> bool {
        name.contains("DualSense") || name.contains("Wireless Controller")
    }

    /// Picks the first matching DualSense candidate whose probed channel count
    /// is 4, skipping non-DualSense endpoints and any candidate whose probe
    /// fails (e.g. a stale or asleep Bluetooth "Wireless Controller" endpoint).
    pub(super) fn select_endpoint<D, E, I, F>(
        candidates: I,
        mut probe_channels: F,
    ) -> Option<(D, String)>
    where
        I: IntoIterator<Item = (D, String)>,
        F: FnMut(&D, &str) -> Result<u16, E>,
        E: std::fmt::Display,
    {
        for (device, name) in candidates {
            if !is_dualsense(&name) {
                continue;
            }
            match probe_channels(&device, &name) {
                Ok(4) => return Some((device, name)),
                Ok(channels) => {
                    tracing::debug!(
                        name,
                        channels,
                        "haptics: skipping non-4-channel controller endpoint"
                    );
                }
                Err(error) => {
                    tracing::debug!(name, %error, "haptics: skipping unavailable controller endpoint");
                }
            }
        }
        None
    }

    /// The controller's endpoint: a render endpoint by its name, with 4 channels.
    unsafe fn find() -> windows::core::Result<Option<(IMMDevice, String)>> {
        // SAFETY: COM calls with parameters built here; the property and the
        // mix format are read, then freed.
        unsafe {
            let devices: IMMDeviceEnumerator =
                CoCreateInstance(&MMDeviceEnumerator, None, CLSCTX_ALL)?;
            let list = devices.EnumAudioEndpoints(eRender, DEVICE_STATE_ACTIVE)?;
            let count = list.GetCount()?;
            let mut candidates = Vec::with_capacity(count as usize);
            for i in 0..count {
                let Ok(device) = list.Item(i) else {
                    continue;
                };
                let Ok(store) = device.OpenPropertyStore(STGM_READ) else {
                    continue;
                };
                let Ok(mut value) = store.GetValue(&FRIENDLY_NAME) else {
                    continue;
                };
                let inner = &value.Anonymous.Anonymous;
                let name = if inner.vt == VT_LPWSTR && !inner.Anonymous.pwszVal.is_null() {
                    inner.Anonymous.pwszVal.to_string().unwrap_or_default()
                } else {
                    String::new()
                };
                let _ = PropVariantClear(&mut value);
                candidates.push((device, name));
            }
            Ok(select_endpoint(candidates, |device, _| {
                let client: IAudioClient = device.Activate(CLSCTX_ALL, None)?;
                let format = client.GetMixFormat()?;
                if format.is_null() {
                    return Ok(0);
                }
                let channels = (*format).nChannels;
                CoTaskMemFree(Some(format as *const _));
                Ok::<u16, windows::core::Error>(channels)
            }))
        }
    }

    unsafe fn play(device: &IMMDevice, name: &str) -> windows::core::Result<()> {
        // SAFETY: COM calls with parameters built here; the render buffer is
        // written only between `GetBuffer` and `ReleaseBuffer`.
        unsafe {
            let client: IAudioClient = device.Activate(CLSCTX_ALL, None)?;
            let format = client.GetMixFormat()?;
            if format.is_null() {
                tracing::warn!(
                    name,
                    "haptics: controller returned null mix format; retrying"
                );
                return Ok(());
            }
            let f = *format;
            let float = f.wFormatTag == FLOAT_TAG
                || (f.wFormatTag == EXTENSIBLE_TAG && f.cbSize >= 22 && {
                    // WAVEFORMATEXTENSIBLE: SubFormat after the 18-byte header and 6 more bytes.
                    let sub = (format as *const u8)
                        .add(24)
                        .cast::<GUID>()
                        .read_unaligned();
                    sub == FLOAT_SUBTYPE
                });
            let channels = usize::from(f.nChannels);
            let rate = f.nSamplesPerSec;
            let bits = f.wBitsPerSample;
            let result =
                client.Initialize(AUDCLNT_SHAREMODE_SHARED, 0, BUFFER_HNS, 0, format, None);
            CoTaskMemFree(Some(format as *const _));
            result?;
            if !(float && bits == 32 || !float && bits == 16) {
                tracing::warn!(
                    bits,
                    float,
                    "haptics: the controller's mix format is not 32-bit float or 16-bit; not played"
                );
                return Ok(());
            }
            if rate != RATE {
                tracing::warn!(
                    rate,
                    "haptics: the controller's rate is not 48 kHz; haptics will play off pitch"
                );
            }
            let size = client.GetBufferSize()?;
            let render: IAudioRenderClient = client.GetService()?;
            client.Start()?;
            struct Playing;
            impl Drop for Playing {
                fn drop(&mut self) {
                    super::PLAYING.store(false, Ordering::Release);
                    refresh_route_six();
                    super::sync_ps5_layers();
                }
            }
            super::PLAYING.store(true, Ordering::Release);
            refresh_route_six();
            super::sync_ps5_layers();
            let _playing = Playing;
            let mut applied = Feedback::default();
            tracing::info!(
                name,
                channels,
                rate,
                bits,
                buffer = size,
                "haptics: playing on the controller's channels 3 and 4"
            );
            let target = TARGET_FRAMES.min(size);
            let mut frames = vec![[0f32; 2]; size as usize];
            let mut speaker_frames = vec![[0f32; 2]; size as usize];
            let mut mixed = vec![0f32; size as usize * channels];
            let mut rumble = RumbleSynth::default();
            let mut band = band_on().then(Band::new);
            let mut logged = Instant::now();
            let (mut played, mut starved) = (0u64, 0u64);
            while !STOPPING.load(Ordering::Acquire) {
                std::thread::sleep(Duration::from_millis(3));
                if STOPPING.load(Ordering::Acquire) {
                    break;
                }
                // Reset the dedicated controller stream to discard samples
                // already submitted to WASAPI, including a fast mute/unmute.
                let now = Feedback::current();
                if now != applied {
                    if applied.enabled() {
                        client.Stop()?;
                        client.Reset()?;
                    }
                    if now.enabled() {
                        client.Start()?;
                    }
                    applied = now;
                }
                if !applied.enabled() {
                    super::PLAYING.store(false, Ordering::Release);
                    refresh_route_six();
                    super::sync_ps5_layers();
                    continue;
                }
                super::PLAYING.store(true, Ordering::Release);
                refresh_route_six();
                super::sync_ps5_layers();
                let padding = client.GetCurrentPadding()?;
                if padding >= target {
                    continue;
                }
                let want = (target - padding) as usize;
                let (got, stats) = {
                    let mut guard = lock();
                    let Some(ring) = guard.as_mut() else {
                        return Ok(());
                    };
                    ring.trim(BACKLOG);
                    let got = ring.pop_into(&mut frames[..want]);
                    let stats = (ring.frames, ring.dropped, ring.peak);
                    if LOG.load(Ordering::Relaxed) && logged.elapsed() >= Duration::from_secs(5) {
                        ring.frames = 0;
                        ring.dropped = 0;
                        ring.peak = 0.0;
                    }
                    (got, stats)
                };
                let reset =
                    LOG.load(Ordering::Relaxed) && logged.elapsed() >= Duration::from_secs(5);
                let (got_speaker, speaker_stats) = {
                    let mut guard = SPEAKER_RING
                        .lock()
                        .unwrap_or_else(std::sync::PoisonError::into_inner);
                    let Some(ring) = guard.as_mut() else {
                        return Ok(());
                    };
                    ring.trim(BACKLOG);
                    let got = ring.pop_into(&mut speaker_frames[..want]);
                    let stats = (ring.frames, ring.dropped, ring.peak);
                    if reset {
                        ring.frames = 0;
                        ring.dropped = 0;
                        ring.peak = 0.0;
                    }
                    (got, stats)
                };
                let allow_audio = applied.allows();
                let haptics_frames = if allow_audio { got } else { 0 };
                let speaker_count = if allow_audio { got_speaker } else { 0 };
                // The PS5 title's ordinary motor request is synthesized on
                // the actuators too. Keep the stream fed during a request and
                // its short release tail, even when the haptics ring is empty.
                let motors = if allow_audio {
                    super::wanted_rumble()
                } else {
                    (0, 0)
                };
                let playing_frames = if rumble.sounding(motors) {
                    want
                } else {
                    haptics_frames.max(speaker_count)
                };
                if playing_frames > 0 {
                    let data = render.GetBuffer(playing_frames as u32)?;
                    let gain = f32::from_bits(GAIN.load(Ordering::Relaxed));
                    let speaker_gain = f32::from_bits(SPEAKER_GAIN.load(Ordering::Relaxed));
                    let out = &mut mixed[..playing_frames * channels];
                    interleave_with_speaker(
                        &frames[..haptics_frames],
                        &speaker_frames[..speaker_count],
                        gain,
                        speaker_gain,
                        channels,
                        out,
                    );
                    if speaker_count > 0 {
                        let peak = out.chunks_exact(channels).fold(0.0f32, |peak, frame| {
                            peak.max(frame[0].abs()).max(frame[1].abs())
                        });
                        if peak > 1e-5 && !SPEAKER_AUDIO_DESCRIBED.swap(true, Ordering::Relaxed) {
                            tracing::info!(
                                speaker_frames = speaker_count,
                                peak_db = 20.0 * peak.log10(),
                                gain_db = 20.0 * speaker_gain.log10(),
                                "haptics: first non-silent DualSense speaker audio submitted to WASAPI"
                            );
                        }
                    }
                    if let Some(band) = band.as_mut() {
                        band.actuators(channels, out);
                    }
                    rumble.add(motors, channels, out);
                    if rumble.sounding(motors) {
                        let peak = out.chunks_exact(channels).fold(0.0f32, |peak, frame| {
                            peak.max(frame[2].abs()).max(frame[3].abs())
                        });
                        if peak > 1e-5 && !RUMBLE_AUDIO_DESCRIBED.swap(true, Ordering::Relaxed) {
                            tracing::info!(
                                heavy = motors.0,
                                light = motors.1,
                                peak_db = 20.0 * peak.log10(),
                                "haptics: first non-silent synthesized DualSense motor audio submitted to WASAPI"
                            );
                        }
                    }
                    if haptics_frames > 0 {
                        let peak = out.chunks_exact(channels).fold(0.0f32, |peak, frame| {
                            peak.max(frame[2].abs()).max(frame[3].abs())
                        });
                        if peak > 1e-5 && !PAD_HAPTICS_AUDIO_DESCRIBED.swap(true, Ordering::Relaxed)
                        {
                            tracing::info!(
                                haptics_frames,
                                peak_db = 20.0 * peak.log10(),
                                "haptics: first non-silent PadHaptics actuator audio submitted to WASAPI"
                            );
                        }
                    }
                    if float {
                        std::ptr::copy_nonoverlapping(out.as_ptr(), data.cast::<f32>(), out.len());
                    } else {
                        let data = std::slice::from_raw_parts_mut(data.cast::<i16>(), out.len());
                        for (d, &s) in data.iter_mut().zip(out.iter()) {
                            *d = (s * 32767.0) as i16;
                        }
                    }
                    render.ReleaseBuffer(playing_frames as u32, 0)?;
                    played += playing_frames as u64;
                } else {
                    if padding == 0 {
                        starved += 1;
                    }
                }
                if LOG.load(Ordering::Relaxed) && logged.elapsed() >= Duration::from_secs(5) {
                    let secs = logged.elapsed().as_secs_f32();
                    tracing::info!(
                        mixer_frames_per_s = stats.0 as f32 / secs,
                        dropped = stats.1,
                        peak_db = 20.0 * stats.2.max(1e-9).log10(),
                        speaker_frames_per_s = speaker_stats.0 as f32 / secs,
                        speaker_dropped = speaker_stats.1,
                        speaker_peak_db = 20.0 * speaker_stats.2.max(1e-9).log10(),
                        route6_lookups = ROUTED.swap(0, Ordering::Relaxed),
                        played_per_s = played as f32 / secs,
                        starved,
                        "haptics: levels"
                    );
                    logged = Instant::now();
                    played = 0;
                    starved = 0;
                }
            }
            let _ = client.Stop();
            Ok(())
        }
    }
}

/// Hooks the mixer when `LARP_DS_HAPTICS` is on (default on when a PlayStation
/// controller is detected; `0` disables), once, in the main image.
#[cfg(windows)]
pub(super) fn install() {
    static INSTALLED: AtomicBool = AtomicBool::new(false);
    if INSTALLED.swap(true, Ordering::AcqRel) {
        return;
    }
    let Some(base) = crate::runtime::main_image() else {
        #[cfg(feature = "diagnostics")]
        cadence::on_hook(Err("main image unavailable"));
        return;
    };
    // SAFETY: called while the HLE modules are set up, before the title runs.
    unsafe { apply_asked(base, crate::runtime::image_size(base)) };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn title_slider_mutes_all_feedback_and_discards_pending_data() {
        use super::super::{Feedback, playstation};

        // Isolate title settings, the audio ring and the live trigger gate
        // from the other tests. This fixture opens no hardware devices.
        const CHILD: &str = "LARP_TEST_CONTROLLER_FEEDBACK";
        if std::env::var_os(CHILD).is_none() {
            let output = std::process::Command::new(std::env::current_exe().unwrap())
                .args([
                    "--exact",
                    std::thread::current().name().unwrap(),
                    "--nocapture",
                ])
                .env(CHILD, "1")
                .env("LARP_DS_TRIGGERS", "1")
                .output()
                .unwrap();
            let stdout = String::from_utf8_lossy(&output.stdout);
            assert!(
                output.status.success() && stdout.contains("1 passed;"),
                "{stdout}{}",
                String::from_utf8_lossy(&output.stderr)
            );
            return;
        }

        let apply = |strength: u32| {
            let mut block = [0u8; larp_game::settings::BLOCK_SIZE];
            block[0x230..0x234].copy_from_slice(&strength.to_le_bytes());
            // SAFETY: complete private settings block, no title initialized.
            unsafe { crate::settings::applying(block.as_mut_ptr()) };
        };
        apply(10);
        let original = Feedback::current();
        let motors = original.motors(10, 20);
        assert_eq!(motors.speeds(), (10, 20));
        let mut ring = Ring::new(8);
        ring.push(&[1.0], &[1.0]);
        *lock() = Some(ring);
        playstation::set_live_trigger_intensity("strong");
        playstation::set_levels(original, 1.0, 1.0);
        let active = playstation::triggers();
        assert_ne!(active, playstation::Triggers::default());

        apply(0);
        assert_eq!(motors.speeds(), (0, 0));
        assert_eq!(lock().as_ref().unwrap().len, 0);
        assert_eq!(playstation::triggers(), playstation::Triggers::default());
        playstation::set_levels(Feedback::current(), 1.0, 1.0);
        apply(1);
        // A late event from before the mute must also stay silent.
        playstation::set_levels(original, 1.0, 1.0);
        assert_eq!(playstation::triggers(), playstation::Triggers::default());
        assert_eq!(motors.speeds(), (0, 0));
        let resumed = Feedback::current();
        assert_eq!(resumed.motors(10, 20).speeds(), (10, 20));
        playstation::set_levels(resumed, 1.0, 1.0);
        assert_eq!(playstation::triggers(), active);
    }

    #[test]
    fn ring_keeps_order_and_drops_oldest() {
        let mut r = Ring::new(4);
        r.push(&[1.0, 2.0, 3.0], &[-1.0, -2.0, -3.0]);
        r.push(&[4.0, 5.0], &[-4.0, -5.0]);
        assert_eq!(r.dropped, 1);
        assert_eq!(r.frames, 2);
        assert_eq!(r.peak, 5.0);
        let mut out = [[0.0; 2]; 8];
        assert_eq!(r.pop_into(&mut out), 4);
        assert_eq!(
            out[..4],
            [[2.0, -2.0], [3.0, -3.0], [4.0, -4.0], [5.0, -5.0]]
        );
        assert_eq!(r.pop_into(&mut out), 0);
        r.push(&[1.0, 2.0, 3.0], &[0.0; 3]);
        r.trim(1);
        assert_eq!(r.pop_into(&mut out), 1);
        assert_eq!(out[0], [3.0, 0.0]);
    }

    #[test]
    fn interleaves_on_channels_3_and_4() {
        let mut out = [9.0f32; 8];
        interleave(&[[0.1, -0.2], [0.5, 0.9]], 2.0, 4, &mut out);
        assert_eq!(out, [0.0, 0.0, 0.2, -0.4, 0.0, 0.0, 1.0, 1.0]);
        // Fewer than 4 channels: nothing is played.
        let mut out = [9.0f32; 4];
        interleave(&[[0.1, 0.2], [0.3, 0.4]], 1.0, 2, &mut out);
        assert_eq!(out, [0.0; 4]);
    }

    #[test]
    fn speaker_audio_uses_the_first_two_channels() {
        let mut out = [9.0f32; 8];
        interleave_with_speaker(
            &[[0.1, -0.2], [0.5, 0.9]],
            &[[0.25, -0.5], [-0.75, 0.125]],
            2.0,
            0.5,
            4,
            &mut out,
        );
        assert_eq!(out, [0.125, -0.25, 0.2, -0.4, -0.375, 0.0625, 1.0, 1.0]);
    }

    #[test]
    fn band_filter_preserves_low_tones_and_rejects_high_tones() {
        let rms_at = |frequency: f32| {
            let mut band = Band::new();
            let mut sum = 0.0f64;
            let mut count = 0;
            for sample in 0..12_000 {
                let phase = std::f32::consts::TAU * frequency * sample as f32 / RATE as f32;
                let output = band.push([phase.sin() * 0.7, phase.sin() * 0.7])[0];
                if sample >= 3_000 {
                    sum += f64::from(output * output);
                    count += 1;
                }
            }
            (sum / count as f64).sqrt()
        };
        let passband = rms_at(1_000.0);
        let stopband = rms_at(4_000.0);
        assert!(passband > 0.45, "1 kHz RMS was {passband}");
        assert!(stopband < 0.015, "4 kHz RMS was {stopband}");
        assert!(band_enabled(None));
        assert!(band_enabled(Some("1")));
        assert!(!band_enabled(Some(" 0 ")));
        assert!(!band_enabled(Some("off")));
    }

    #[test]
    fn speaker_route_requires_active_usb_speaker_group_and_feedback() {
        assert!(speaker_route_enabled(true, true, true, true, true, true));
        for state in [
            (false, true, true, true, true, true),
            (true, false, true, true, true, true),
            (true, true, false, true, true, true),
            (true, true, true, false, true, true),
            (true, true, true, true, false, true),
            (true, true, true, true, true, false),
        ] {
            assert!(!speaker_route_enabled(
                state.0, state.1, state.2, state.3, state.4, state.5
            ));
        }
        assert!((speaker_gain_from_text(None) - 1.0).abs() < 1e-6);
        assert!((speaker_gain_from_text(Some("6")) - 1.995_262).abs() < 1e-4);
        assert!((speaker_gain_from_text(Some("40")) - 10.0f32.powf(24.0 / 20.0)).abs() < 1e-4);
    }

    #[test]
    fn police_radio_setting_and_restart_generation_are_tracked() {
        assert!(parse_radio(""));
        assert!(parse_radio("1"));
        assert!(parse_radio(" on "));
        assert!(!parse_radio("0"));
        assert!(!parse_radio(" Off"));
        assert!(!parse_radio("false"));
        assert!(police_radio_route_enabled(true, true));
        assert!(!police_radio_route_enabled(false, true));
        assert!(!police_radio_route_enabled(true, false));

        let mut seen = Vec::new();
        assert!(!radio_needs_restart(&mut seen, 0x1234, 0));
        assert!(radio_needs_restart(&mut seen, 0x1234, 1));
        assert!(!radio_needs_restart(&mut seen, 0x1234, 1));
        assert!(radio_needs_restart(&mut seen, 0x1234, 2));
        assert!(radio_needs_restart(&mut seen, 0x5678, 2));
    }

    #[test]
    fn police_radio_route_stub_preserves_the_group_store_and_sets_route_six() {
        let (at, flag, back) = (0x1_0000_0060usize, 0x1_0000_0048usize, 0x1_40b9_a3c6usize);
        let code = radio_stub(at, flag, back).unwrap();
        assert_eq!(code[..9], RADIO_GROUP_STORE_BYTES);
        let displacement = i32::from_le_bytes(code[11..15].try_into().unwrap()) as i64;
        assert_eq!(at as i64 + 19 + displacement, flag as i64);
        assert_eq!((code[19], 21 + code[20] as usize), (0x74, 30));
        assert_eq!(code[21..30], RADIO_ROUTE_STORE);
        assert_eq!(code[30..36], [0xff, 0x25, 0, 0, 0, 0]);
        assert_eq!(
            u64::from_le_bytes(code[36..44].try_into().unwrap()),
            back as u64
        );
        assert_eq!(RADIO_GROUP_STORE_NEXT, 0xb9_a3c6);
        assert!(radio_stub(0x1_0000_0000, 0x4_0000_0000, back).is_none());
    }

    #[cfg(windows)]
    #[test]
    fn endpoint_names() {
        assert!(player::is_dualsense(
            "Speakers (DualSense Wireless Controller)"
        ));
        assert!(player::is_dualsense("Speakers (Wireless Controller)"));
        assert!(!player::is_dualsense("Speakers (Realtek(R) Audio)"));
    }

    #[cfg(windows)]
    #[test]
    fn endpoint_selection_skips_failing_and_stereo_endpoints_to_reach_usb_4ch() {
        let candidates = vec![
            (0u32, "Speakers (Realtek(R) Audio)".to_owned()),
            (1u32, "Speakers (Wireless Controller)".to_owned()),
            (2u32, "Headset (Wireless Controller)".to_owned()),
            (3u32, "Speakers (DualSense Wireless Controller)".to_owned()),
        ];
        let picked = player::select_endpoint(candidates, |&id, _| match id {
            1 => Err("AUDCLNT_E_DEVICE_INVALIDATED"),
            2 => Ok(2),
            3 => Ok(4),
            other => panic!("non-DualSense endpoint {other} should not be probed"),
        });
        assert_eq!(
            picked,
            Some((3u32, "Speakers (DualSense Wireless Controller)".to_owned()))
        );

        // When every matching candidate fails or is non-4-channel, returns None cleanly.
        let none = player::select_endpoint(
            vec![
                (10u32, "Speakers (Wireless Controller)".to_owned()),
                (11u32, "Headset (DualSense Wireless Controller)".to_owned()),
            ],
            |&id, _| if id == 10 { Err("unavailable") } else { Ok(2) },
        );
        assert_eq!(none, None);
    }

    #[cfg(windows)]
    #[test]
    fn wake_player_interrupts_reconnect_wait_promptly() {
        use std::time::{Duration, Instant};

        let seq = wake_seq();
        let waker = std::thread::spawn(|| {
            std::thread::sleep(Duration::from_millis(20));
            wake_player();
        });
        let started = Instant::now();
        wait_for_retry(seq, Duration::from_secs(3));
        assert!(
            started.elapsed() < Duration::from_millis(500),
            "retry wait should wake promptly on USB reconnect or shutdown"
        );
        waker.join().unwrap();
    }

    #[cfg(windows)]
    #[test]
    fn mixer_hook_respects_haptics_and_dualsense_modes() {
        use super::super::playstation::Mode;

        for mode in [Mode::Off, Mode::Auto, Mode::Both, Mode::Native] {
            let blocker = |raw| hook_disabled_by(parse_haptics_setting(raw), || mode);
            assert_eq!(blocker(Some("0")), Some(HookDisabledBy::Haptics));
            assert_eq!(blocker(Some("1")), None);
            for raw in [None, Some("auto")] {
                assert_eq!(
                    blocker(raw),
                    (mode == Mode::Off).then_some(HookDisabledBy::DualSense)
                );
            }
        }
    }

    #[cfg(windows)]
    #[test]
    fn explicit_haptics_skips_dualsense_mode_lookup() {
        let mode = || -> super::super::playstation::Mode {
            panic!("only Auto should consult LARP_DUALSENSE")
        };
        assert_eq!(
            hook_disabled_by(HapticsSetting::Off, mode),
            Some(HookDisabledBy::Haptics)
        );
        assert_eq!(hook_disabled_by(HapticsSetting::ForceOn, mode), None);
    }

    #[test]
    fn haptics_env_parser_trims_whitespace() {
        assert_eq!(parse_haptics_setting(None), HapticsSetting::Auto);
        assert_eq!(parse_haptics_setting(Some("")), HapticsSetting::Auto);
        assert_eq!(parse_haptics_setting(Some("   ")), HapticsSetting::Auto);
        assert_eq!(parse_haptics_setting(Some("0")), HapticsSetting::Off);
        // Windows cmd `set LARP_DS_HAPTICS=0 && ...` leaves a trailing space.
        assert_eq!(parse_haptics_setting(Some("0 ")), HapticsSetting::Off);
        assert_eq!(parse_haptics_setting(Some(" off ")), HapticsSetting::Off);
        assert_eq!(parse_haptics_setting(Some("FALSE")), HapticsSetting::Off);
        assert_eq!(parse_haptics_setting(Some("1")), HapticsSetting::ForceOn);
        assert_eq!(parse_haptics_setting(Some("1 ")), HapticsSetting::ForceOn);
        assert_eq!(
            parse_haptics_setting(Some(" true ")),
            HapticsSetting::ForceOn
        );
    }

    #[test]
    fn live_gain_updates_linear_scale_and_clamps() {
        set_gain_db(0.0);
        assert!((f32::from_bits(GAIN.load(Ordering::Relaxed)) - 1.0).abs() < 1e-5);
        set_gain_db(6.0);
        assert!((f32::from_bits(GAIN.load(Ordering::Relaxed)) - 1.995_262).abs() < 1e-4);
        set_gain_db(100.0);
        let max_scale = 10f32.powf(24.0 / 20.0);
        assert!((f32::from_bits(GAIN.load(Ordering::Relaxed)) - max_scale).abs() < 1e-4);
        set_gain_db(-100.0);
        let min_scale = 10f32.powf(-24.0 / 20.0);
        assert!((f32::from_bits(GAIN.load(Ordering::Relaxed)) - min_scale).abs() < 1e-5);
        set_gain_db(f32::NAN);
        set_gain_db(f32::INFINITY);
        assert!((f32::from_bits(GAIN.load(Ordering::Relaxed)) - min_scale).abs() < 1e-5);
    }

    #[test]
    fn the_start_gain_is_clamped_like_the_live_one() {
        let db = |db: f32| 10f32.powf(db / 20.0);
        let close = |a: f32, b: f32| (a - b).abs() < 1e-4;
        assert!(close(gain_from_text(Some("40")), db(24.0)));
        assert!(close(gain_from_text(Some("-100")), db(-24.0)));
        assert!(close(gain_from_text(Some(" 8 ")), db(8.0)));
        assert!(close(gain_from_text(Some("0")), 1.0));
        for junk in [None, Some(""), Some("x"), Some("NaN"), Some("inf")] {
            assert!(close(gain_from_text(junk), db(DEFAULT_GAIN_DB)), "{junk:?}");
        }
    }

    #[test]
    fn usb_rumble_uses_audio_whenever_live_and_hid_as_fallback() {
        let motors = (0x9876, 0xabcd);
        assert_eq!(usb_rumble_route(false, motors), (0, motors));
        // The HID reader polls continuously while this request is held. Every
        // report must remain zero or the DualSense disables audio haptics.
        for _ in 0..8 {
            assert_eq!(usb_rumble_route(true, motors), (0x9876_abcd, (0, 0)));
        }
        assert_eq!(usb_rumble_route(true, (0, 0)), (0, (0, 0)));
    }

    #[test]
    fn rumble_synth_adds_heavy_and_light_motors_to_separate_actuators() {
        let mut synth = RumbleSynth::default();
        let mut out = vec![0.0; RATE as usize / 10 * 4];
        synth.add((u16::MAX, u16::MAX), 4, &mut out);
        let left = out
            .chunks_exact(4)
            .map(|frame| frame[2].abs())
            .fold(0.0, f32::max);
        let right = out
            .chunks_exact(4)
            .map(|frame| frame[3].abs())
            .fold(0.0, f32::max);
        assert!(left > 0.5 && right > 0.5);
        assert!(
            out.chunks_exact(4)
                .all(|frame| frame[0] == 0.0 && frame[1] == 0.0)
        );
    }
}
