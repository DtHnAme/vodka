//! The DualSense's PS5 driving and rumble, as the title's PS5 build has them,
//! ported from Chris346logo/dualsense-ps5-parity 1.2 (GPL-3.0-or-later; its
//! `dualsense/{vehicle,limiter,rumble}.rs`, made for the same Xbox Series
//! master build). Each acts only while a PlayStation pad is connected
//! ([`active`]: `super::playstation::ps5_rumble_enabled`); otherwise the title runs as
//! it was.
//!
//! - [`vehicle`]: the car's engine haptics settings picked by the PS5
//!   build's keys. With the Xbox build's own settings the haptic level falls
//!   with the car's revs and speed (to -62 dB accelerating hard); on the PS5
//!   a floored car is its strongest.
//! - [`limiter`]: the Adaptive Speed Limiter. Hold R2 at the notch and the
//!   car keeps to the road's speed, by the title's own target speed and
//!   speed control, switched on by the PS5 build's gate. Press past the
//!   notch for full throttle. `LARP_DS_SPEED_LIMITER=0` turns it off, as the
//!   PS5 menu's setting does.
//! - [`rumble`]: the PS5 build's motor levels for the rumble curve's second
//!   caller (the scripts' pad shake) and the pad-shake helper (vehicles,
//!   weapons, impacts), and the Xbox-only rumble tracks (engine, driving,
//!   burnout) dropped, as the PS5 plays those sounds' haptics instead. Our
//!   `larp_loader::ps5_rumble` keeps the single-strength emitter.
//!
//! Every address is the Xbox build's (title offsets); each placement compares
//! the bytes it replaces first, and a mismatch leaves that part out (logged).

/// Whether the PS5 behaviour applies now: a PlayStation pad is connected and
/// it is connected, independently of the adaptive-trigger setting.
pub(super) fn active() -> bool {
    super::playstation::ps5_rumble_enabled()
}

/// The PS5 menu's Adaptive Speed Limiter, on while [`active`].
pub(super) fn limiter_setting() -> bool {
    active()
}

/// Places the three parts in the title image at `base` (`size` bytes), before
/// the title runs.
///
/// # Safety
/// `base` is the mapped title image of the Xbox Series master build and no
/// title code runs yet.
pub(super) unsafe fn install(base: usize, size: usize) {
    // The highest offset used is the pad-shake manager's (0xab7_78d0).
    if size < 0xab8_0000 {
        return;
    }
    // SAFETY (each): the caller's; each compares the bytes it replaces.
    let placed = [
        ("engine haptics settings", unsafe { vehicle::install(base) }),
        ("adaptive speed limiter", unsafe { limiter::install(base) }),
        ("PS5 motor levels (pad shake, rumble tracks)", unsafe {
            rumble::install(base)
        }),
    ];
    for (what, result) in placed {
        match result {
            Ok(()) => tracing::info!(
                "DualSense: {what}: as on the PS5 while a PlayStation pad is connected"
            ),
            Err(e) => tracing::warn!("DualSense: {what}: not placed: {e}"),
        }
    }
}

mod vehicle {
    use std::sync::atomic::{AtomicU8, AtomicUsize, Ordering};

    /// The Xbox lookup: `dec ecx; cmp ecx, 4; ja`.
    const LOOKUP: usize = 0x83_ca10;
    const LOOKUP_ENTRY: [u8; 7] = [0xff, 0xc9, 0x83, 0xf9, 0x04, 0x77, 0x1b];
    /// What it then calls with the key in ecx (the settings store's find).
    const FIND: usize = 0x83_ca40;

    /// Per class 1 to 5 (bit `class - 1` of `CLASSES`): the keys.
    const CLASSES: u32 = 0x17;
    const XBOX: [u32; 5] = [
        0x4e02_24c1,
        0xe585_9c7d,
        0x27f0_c939,
        0x4e02_24c1,
        0xfcd1_a8e2,
    ];
    const PS5: [u32; 5] = [0xb021_20b1, 0x95e6_2057, 0x9fee_c5bd, 0, 0x8097_c4c8];

    static FIND_FN: AtomicUsize = AtomicUsize::new(0);
    /// Per class, logged once: bit 0 the PS5's object found, bit 1 not.
    static NOTED: [AtomicU8; 5] = [const { AtomicU8::new(0) }; 5];

    /// Puts the lookup in place.
    ///
    /// # Safety
    /// The title image is mapped at `base` and no title
    /// code runs yet.
    pub(super) unsafe fn install(base: usize) -> Result<(), String> {
        FIND_FN.store(base + FIND, Ordering::Release);
        // SAFETY: the caller's; the entry's bytes are compared first, and
        // [`lookup`] does all the original did.
        unsafe { larp_loader::replace(base + LOOKUP, &LOOKUP_ENTRY, lookup as *const () as usize) }
            .map_err(|e| e.to_string())
    }

    /// The vehicle class's settings object (0 for none), by the PS5's key while
    /// a DualSense is open.
    extern "system" fn lookup(class: u32) -> usize {
        let Some(index) = class
            .checked_sub(1)
            .filter(|&i| i <= 4 && CLASSES & (1 << i) != 0)
        else {
            return 0;
        };
        let index = index as usize;
        // SAFETY: the title's find, as the original calls it.
        let find: extern "system" fn(u32) -> usize =
            unsafe { std::mem::transmute(FIND_FN.load(Ordering::Acquire)) };
        if super::active() {
            let found = find(PS5[index]);
            note(index, found != 0);
            if found != 0 {
                return found;
            }
        }
        find(XBOX[index])
    }

    fn note(index: usize, found: bool) {
        let bit = if found { 1 } else { 2 };
        if NOTED[index].fetch_or(bit, Ordering::Relaxed) & bit == 0 {
            if found {
                tracing::info!(
                    "DualSense: engine haptics: vehicle class {} uses the PS5's settings ({:#010x})",
                    index + 1,
                    PS5[index]
                );
            } else {
                tracing::warn!(
                    "DualSense: engine haptics: the game data has no PS5 settings ({:#010x}) for vehicle class {}; it keeps the Xbox ones",
                    PS5[index],
                    index + 1
                );
            }
        }
    }
}

mod limiter {
    use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

    /// The kill-switch lookup's call in the Xbox driving routine, and where the
    /// routine reaches its target-speed cap.
    const CALL_SITE: usize = 0x381_fee6;
    const CALL: [u8; 5] = [0xe8, 0xa5, 0x75, 0x78, 0x01];
    const RESUME: usize = 0x381_ff77;
    /// The title functions the PS5 gate and its output block call, in the Xbox
    /// build (PS5 in brackets).
    const KILL_SWITCH: usize = 0x4fa_7490; // 0x370dac0
    const VEHICLE_SLOT_18: usize = 0x505_72a0; // 0x28bdb0
    const SET_FLAG: usize = 0x1a7_b4d0; // 0x370ca00
    const UPDATE_CONTROLS: usize = 0x2e1_6180; // 0x370d2f0
    const DRIVER_CHECK: usize = 0x4fe_3840; // 0x73b180
    const VEHICLE_CHECK: usize = 0x4eb_36c0; // 0xdf6560
    const NAVIGATION: usize = 0x4db_7a10; // 0x174910

    type Plain = extern "system" fn() -> u8;
    type Lookup = extern "system" fn(u32) -> usize;
    type SetFlag = extern "system" fn(usize, u32, u8);
    type Update = extern "system" fn(usize);
    type Check = extern "system" fn(usize, u8) -> u8;
    type CheckId = extern "system" fn(u32, u8) -> u8;

    static BASE: AtomicUsize = AtomicUsize::new(0);
    /// `RESUME` in the image, for [`stub`].
    static RESUME_AT: AtomicUsize = AtomicUsize::new(0);
    /// For `LARP_DS_LOG`: whether the limiter held in the last driving frame,
    /// the navigation target then (f32 bits), and the kill switch's answer.
    static HELD: AtomicBool = AtomicBool::new(false);
    static TARGET: AtomicU32 = AtomicU32::new(0);
    static KILL: AtomicBool = AtomicBool::new(false);

    /// What the driving routine holds where it is redirected, as [`stub`]
    /// passes it.
    #[repr(C)]
    struct Frame {
        gas: *mut f32,
        brake: *mut f32,
        out: *mut f32,
        accelerate: f32,
        braking: f32,
    }

    /// Redirects the kill-switch call.
    ///
    /// # Safety
    /// The title image is mapped at `base` and no title
    /// code runs yet.
    pub(super) unsafe fn install(base: usize) -> Result<(), String> {
        BASE.store(base, Ordering::Release);
        RESUME_AT.store(base + RESUME, Ordering::Release);
        // SAFETY: the caller's; the call is compared first.
        unsafe { larp_loader::call_site(base + CALL_SITE, &CALL, stub as *const () as usize) }
            .map_err(|e| e.to_string())
    }

    /// The last frame's limiter state, the navigation target in m/s (`None`
    /// while there is none) and the kill switch, for `LARP_DS_LOG`.
    #[allow(dead_code)] // for a log, as in dualsense-ps5-parity
    pub(super) fn state() -> (bool, Option<f32>, bool) {
        let target = f32::from_bits(TARGET.load(Ordering::Relaxed));
        (
            HELD.load(Ordering::Relaxed),
            (0.0..f32::MAX).contains(&target).then_some(target),
            KILL.load(Ordering::Relaxed),
        )
    }

    fn at<T>(offset: usize) -> T {
        let address = BASE.load(Ordering::Acquire) + offset;
        // SAFETY: `T` is the type of the title function at `offset` (above).
        unsafe { std::mem::transmute_copy(&address) }
    }

    /// At the call: the state (rsi), the controls (rdi), the gas, brake and
    /// output slots (r15, r14, rbx) and the accelerate and brake values (xmm7,
    /// xmm6) go to [`gate`]. A frame it did not take returns to the routine,
    /// as the call would; a frame it took leaves for the target-speed cap.
    #[unsafe(naked)]
    extern "system" fn stub() {
        core::arch::naked_asm!(
            "sub rsp, 0x48",
            "mov [rsp + 0x20], r15",
            "mov [rsp + 0x28], r14",
            "mov [rsp + 0x30], rbx",
            "movss [rsp + 0x38], xmm7",
            "movss [rsp + 0x3c], xmm6",
            "mov rcx, rsi",
            "mov rdx, rdi",
            "lea r8, [rsp + 0x20]",
            "call {gate}",
            "add rsp, 0x48",
            "test al, al",
            "jnz 2f",
            "ret",
            "2:",
            "add rsp, 8",
            "jmp qword ptr [rip + {resume}]",
            gate = sym gate,
            resume = sym RESUME_AT,
        )
    }

    /// The PS5 gate for one driving frame; true when it held and the frame is
    /// done up to the target-speed cap.
    extern "system" fn gate(state: usize, controls: usize, frame: *const Frame) -> u8 {
        // The call the Xbox code makes here, made as it was.
        let kill = at::<Plain>(KILL_SWITCH)() != 0;
        KILL.store(kill, Ordering::Relaxed);
        // SAFETY: the routine's own state, controls and slots, live for the
        // frame; the calls are the title's, on its thread, with the arguments
        // the PS5 code gives them.
        let held = unsafe { super::limiter_setting() && holds(state, &*frame) };
        HELD.store(held, Ordering::Relaxed);
        if !held {
            return 0;
        }
        // SAFETY: as above.
        unsafe {
            at::<SetFlag>(SET_FLAG)(controls, 0x20, 1);
            at::<Update>(UPDATE_CONTROLS)(controls);
            output(state, controls, &*frame);
        }
        1
    }

    /// The gate's conditions (PS5 `0x370ce19`..`0x370cecd`), with the target
    /// noted for the log.
    ///
    /// # Safety
    /// As [`gate`].
    unsafe fn holds(state: usize, frame: &Frame) -> bool {
        // SAFETY: the caller's.
        unsafe {
            let driving = *((state + 8) as *const usize);
            if driving == 0 {
                return false;
            }
            let vehicle = *((driving + 8) as *const usize) & !0xf;
            if vehicle == 0 {
                return false;
            }
            let id = *((vehicle + 0x9c) as *const u32);
            let target = match at::<Lookup>(NAVIGATION)(id) {
                0 => f32::MAX,
                n => *((n + 0x470) as *const f32),
            };
            TARGET.store(target.to_bits(), Ordering::Relaxed);
            let slot = at::<Lookup>(VEHICLE_SLOT_18)(id);
            *((driving + 0x14d) as *const u8) == 1
                && pedals(frame.accelerate, frame.braking)
                && *((state + 0x28) as *const u8) == 0
                && (slot == 0 || *((slot + 0x12) as *const u8) & 0x10 == 0)
                && *((state + 0x114) as *const u32) == 0
        }
    }

    /// As compared there: brake at or below 0 and accelerate below 0.88 (a NaN
    /// fails both).
    fn pedals(accelerate: f32, braking: f32) -> bool {
        0.0 >= braking && 0.88 > accelerate
    }

    /// The PS5's output block for a frame with the limiter on (`0x370cee9`,
    /// `bl` = 1): only while the controls hold a pedal state (+0x44), the gas
    /// takes the controls' (bounded by the accelerate value where the driver
    /// checks pass) and the brake is left as it is.
    ///
    /// # Safety
    /// As [`gate`].
    unsafe fn output(state: usize, controls: usize, frame: &Frame) {
        // SAFETY: the caller's.
        unsafe {
            if *((controls + 0x44) as *const u8) != 1 {
                return;
            }
            let pedal = *((controls + 0x38) as *const f32);
            let flags = *((controls + 0x204) as *const u32);
            let gas = if flags & 0x20004 != 0 {
                pedal
            } else {
                let link = *((*((state + 8) as *const usize) + 8) as *const usize);
                let vehicle = link & !0xf;
                let bounded = at::<Check>(DRIVER_CHECK)(vehicle, 0) == 0
                    || at::<CheckId>(VEHICLE_CHECK)(*((vehicle + 0x9c) as *const u32), 0) != 0;
                if bounded {
                    lesser(frame.accelerate, pedal)
                } else {
                    pedal
                }
            };
            *frame.gas = gas;
            *frame.out = *frame.brake;
        }
    }

    /// `vminss a, b`: `a` when below `b`, else `b` (also when either is NaN).
    fn lesser(a: f32, b: f32) -> f32 {
        if a < b { a } else { b }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn pedals_as_compared() {
            assert!(pedals(0.7, 0.0));
            assert!(pedals(0.0, -0.1));
            assert!(!pedals(0.88, 0.0));
            assert!(!pedals(0.5, 0.01));
            assert!(!pedals(f32::NAN, 0.0));
            assert!(!pedals(0.5, f32::NAN));
        }

        #[test]
        fn lesser_is_vminss() {
            assert_eq!(lesser(0.3, 0.6), 0.3);
            assert_eq!(lesser(0.6, 0.3), 0.3);
            assert_eq!(lesser(f32::NAN, 0.3), 0.3);
            assert!(lesser(0.3, f32::NAN).is_nan());
        }

        #[test]
        fn call_reaches_the_kill_switch() {
            let rel = i32::from_le_bytes(CALL[1..].try_into().unwrap());
            assert_eq!(
                (CALL_SITE + 5).wrapping_add_signed(rel as isize),
                KILL_SWITCH
            );
        }
    }
}

mod rumble {
    use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

    const CURVE: usize = 0x43a_2ba0;
    /// `vmovss xmm0, [rip+..]; vxorps xmm2, xmm2, xmm2; vminss xmm0, xmm0, xmm1`.
    const CURVE_ENTRY: [u8; 16] = [
        0xc5, 0xfa, 0x10, 0x05, 0x30, 0x43, 0xc2, 0x01, 0xc5, 0xe8, 0x57, 0xd2, 0xc5, 0xfa, 0x5d,
        0xc1,
    ];
    const SHAKE: usize = 0x112_d920;
    /// `sub rsp, 0x38; vmulss xmm0, xmm1, [rip+..]`.
    const SHAKE_ENTRY: [u8; 12] = [
        0x48, 0x83, 0xec, 0x38, 0xc5, 0xf2, 0x59, 0x05, 0x64, 0xa8, 0x71, 0x05,
    ];
    const TRACKS: usize = 0x223_4860;
    const TRACKS_ENTRY: [u8; 12] = [
        0x48, 0x83, 0xec, 0x38, 0xc5, 0xf2, 0x59, 0x05, 0x24, 0x39, 0x61, 0x04,
    ];
    /// The two-motor submit and the pad-shake manager the helpers hand it.
    const SUBMIT: usize = 0x112_d9d0;
    const MANAGER: usize = 0xab7_78d0;

    static BASE: AtomicUsize = AtomicUsize::new(0);
    /// Rumble-track calls dropped since the last [`tracks_dropped`], and the
    /// strongest of them (f32 bits).
    static DROPPED: AtomicU32 = AtomicU32::new(0);
    static DROPPED_MAX: AtomicU32 = AtomicU32::new(0);

    /// Puts the three functions in place.
    ///
    /// # Safety
    /// The title image is mapped at `base` and no title
    /// code runs yet.
    pub(super) unsafe fn install(base: usize) -> Result<(), String> {
        BASE.store(base, Ordering::Release);
        let functions = [
            (CURVE, &CURVE_ENTRY[..], curve as *const () as usize),
            (SHAKE, &SHAKE_ENTRY[..], shake as *const () as usize),
            (TRACKS, &TRACKS_ENTRY[..], tracks as *const () as usize),
        ];
        // All or none: each entry is compared before any is written.
        // SAFETY: the caller's; mapped code.
        if let Some(&(rva, ..)) = functions
            .iter()
            .find(|(rva, entry, _)| unsafe { std::slice::from_raw_parts((base + rva) as *const u8, entry.len()) } != *entry)
        {
            return Err(format!("title+{rva:#x} is not the expected code"));
        }
        for (rva, entry, hook) in functions {
            // SAFETY: the caller's; the entry was compared above.
            unsafe { larp_loader::replace(base + rva, entry, hook) }
                .map_err(|e| format!("title+{rva:#x}: {e}"))?;
        }
        Ok(())
    }

    /// The PS5's split of strength `x`: (heavy, light).
    fn ps5_split(x: f32) -> (f32, f32) {
        let v = if x.is_nan() || x < 0.0 {
            0.0
        } else {
            x.min(1.0)
        };
        if v == 0.0 {
            (0.0, 0.0)
        } else if v < 0.1 {
            (0.0, v * 5.833_333_5 + 0.416_666_7)
        } else if v < 0.9 {
            (v * 0.925 + 0.075, 0.0)
        } else {
            (v * 0.925 + 0.075, 1.0)
        }
    }

    /// The Xbox build's split, exactly as `0x1443a2ba0` makes it: (heavy,
    /// light). Above 0.9 the light level is its own 250 (full once clamped).
    fn xbox_split(x: f32) -> (f32, f32) {
        let v = if x.is_nan() || x < 0.0 {
            0.0
        } else {
            x.min(1.0)
        };
        if v == 0.0 {
            (0.0, 0.0)
        } else if v < 0.5 {
            (0.0, v.mul_add(0.996, 0.004))
        } else if v > 0.9 {
            (v.mul_add(0.8, 0.2), 250.0)
        } else {
            (v.mul_add(0.8, 0.2), v.mul_add(0.996, 0.004))
        }
    }

    /// In place of the curve: the two-motor object in `rcx`, the strength in
    /// `xmm1`; light level at +0x10, heavy at +0x14, as the original writes
    /// them (it writes nothing else and uses no other register).
    extern "system" fn curve(object: *mut u8, strength: f32) {
        let (heavy, light) = if super::active() {
            ps5_split(strength)
        } else {
            xbox_split(strength)
        };
        // SAFETY: the title's two-motor object.
        unsafe {
            std::ptr::write_unaligned(object.add(0x10).cast::<f32>(), light);
            std::ptr::write_unaligned(object.add(0x14).cast::<f32>(), heavy);
        }
    }

    /// The PS5's pad-shake levels for intensity `v`: (heavy, light) of 256,
    /// `min(v, 1) * 254 + 1` (a negative intensity as 0).
    fn ps5_shake(v: f32) -> (i32, i32) {
        let level = if v.is_nan() || v < 0.0 {
            1
        } else {
            v.min(1.0).mul_add(254.0, 1.0) as i32
        };
        (level, level)
    }

    /// The Xbox build's, exactly as `0x14112d920` makes them.
    fn xbox_shake(v: f32) -> (i32, i32) {
        let v = if v.is_nan() || v < 0.0 {
            0.0
        } else {
            v.min(1.0)
        };
        if v == 0.0 {
            return (0, 0);
        }
        let light = v.mul_add(249.0, 1.0) as i32;
        if v < 0.2 {
            (0, light)
        } else if v > 0.9 {
            (v.mul_add(160.0, 40.0) as i32, 250)
        } else {
            (v.mul_add(160.0, 40.0) as i32, light)
        }
    }

    /// The title's submit: manager; heavy motor's duration and level; light
    /// motor's; delay.
    fn submit(duration: i32, (heavy, light): (i32, i32), delay: i32) -> usize {
        let base = BASE.load(Ordering::Acquire);
        // SAFETY: the title's function, called as the helpers call it.
        let submit: extern "system" fn(usize, i32, i32, i32, i32, i32) -> usize =
            unsafe { std::mem::transmute(base + SUBMIT) };
        submit(base + MANAGER, duration, heavy, duration, light, delay)
    }

    /// In place of the pad-shake helper: duration (ms), intensity, delay.
    extern "system" fn shake(duration: i32, intensity: f32, delay: i32) -> usize {
        let levels = if super::active() {
            ps5_shake(intensity)
        } else {
            xbox_shake(intensity)
        };
        submit(duration, levels, delay)
    }

    /// In place of its copy, the rumble tracks' way to the motors.
    extern "system" fn tracks(duration: i32, intensity: f32) -> usize {
        if super::active() {
            DROPPED.fetch_add(1, Ordering::Relaxed);
            if intensity > 0.0 {
                DROPPED_MAX.fetch_max(intensity.to_bits(), Ordering::Relaxed);
            }
            return 0;
        }
        submit(duration, xbox_shake(intensity), 0)
    }

    /// Rumble-track calls dropped since the last call, and the strongest
    /// (for `LARP_DS_LOG`).
    #[allow(dead_code)] // for a log, as in dualsense-ps5-parity
    pub(super) fn tracks_dropped() -> (u32, f32) {
        (
            DROPPED.swap(0, Ordering::Relaxed),
            f32::from_bits(DROPPED_MAX.swap(0, Ordering::Relaxed)),
        )
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn shake_levels() {
            assert_eq!(xbox_shake(0.0), (0, 0));
            assert_eq!(xbox_shake(0.02), (0, 5));
            assert_eq!(xbox_shake(0.5), (120, 125));
            assert_eq!(xbox_shake(0.95), (192, 250));
            assert_eq!(xbox_shake(-1.0), (0, 0));
            assert_eq!(ps5_shake(0.02), (6, 6));
            assert_eq!(ps5_shake(0.5), (128, 128));
            assert_eq!(ps5_shake(2.0), (255, 255));
            assert_eq!(ps5_shake(0.0), (1, 1));
            assert_eq!(ps5_shake(-1.0), (1, 1));
        }

        #[test]
        fn splits() {
            // A script's pad shake of 2 (of 256): ~1% of the light motor on the
            // Xbox curve, ~46% on the PS5's.
            let v = 2.0 / 256.0;
            let (h, l) = xbox_split(v);
            assert_eq!(h, 0.0);
            assert!((l - 0.01178).abs() < 1e-4);
            let (h, l) = ps5_split(v);
            assert_eq!(h, 0.0);
            assert!((l - 0.4622).abs() < 1e-3);
            assert_eq!(xbox_split(0.95), (0.95f32.mul_add(0.8, 0.2), 250.0));
            assert_eq!(xbox_split(f32::NAN), (0.0, 0.0));
            assert_eq!(ps5_split(0.0), (0.0, 0.0));
            let (h, l) = ps5_split(0.5);
            assert!((h - 0.5375).abs() < 1e-6);
            assert_eq!(l, 0.0);
            let (h, l) = ps5_split(2.0);
            assert!((h - 1.0).abs() < 1e-6);
            assert_eq!(l, 1.0);
        }
    }
}
