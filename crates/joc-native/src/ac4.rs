use std::cell::RefCell;
use std::collections::VecDeque;
use std::f64::consts::{FRAC_1_SQRT_2, PI};
use std::ffi::{CStr, CString};
use std::os::raw::c_char;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Condvar, Mutex};
use std::thread;

use joc_core::jochrtf::{builtin_kernels, load_jochrtf};
use joc_core::sofa_binaural::{head_rotation, source_offset, BinauralRenderer, RoomConstants};
use joc_core::speaker::{SpeakerLayout, SpeakerRow, MAX_SPEAKER_CHANNELS};
use joc_core::{BINAURAL_BLOCK_SAMPLES, OUTPUT_CHANNELS, QMF_HOP_SAMPLES};
use openjoc_api::{
    BinauralConfig, BinauralLfePolicy, BuiltinHrtf, ListenerOrientation,
    ListenerOrientationPreparer, PreparedBinauralUpdate,
};
use openjoc_render::{
    BinauralSourceBlock, DynamicBinauralRenderer, DynamicBinauralSource, SampleDelay, SourceId,
    DEFAULT_DYNAMIC_BINAURAL_TRANSITION_SAMPLES, MAX_DYNAMIC_BINAURAL_BLOCK_SAMPLES,
};
use oxideav_ac4::decoder::{
    Ac4Decoder, AjocObjectState, AjocSceneFrame, DecodingMode, LatencyMode,
};
use oxideav_core::{AudioFrame, CodecId, CodecParameters, Decoder, Error, Frame, Packet, TimeBase};

use crate::ims::{probe_ims_packet, Ac4ImsTuning, ImsDecoder};
use crate::{
    pack_scene_v2_ext, JocSceneMeta, SceneExtPayload, JOC_SCENE_FLAG_BINAURAL,
    JOC_SCENE_FLAG_CONFIRMED, JOC_SCENE_FLAG_HRTF_FALLBACK, JOC_SCENE_FLAG_IMS,
    JOC_SCENE_FLAG_RESET, JOC_SCENE_V2_EXT_BYTES,
};

const ATTENUATION_DB: f64 = -4.5;
const HEIGHT_FOLDDOWN_DB: f64 = -3.0;
const AC4_STACK_BYTES: usize = 16 * 1024 * 1024;
const SCENE_FLOATS: usize = 64;
const AC4_MAX_CHANNELS: usize = 32;
const AC4_MAX_OBJECTS: usize = 31;
const AC4_SCENE_V3_FLOATS: usize = 128;
const AC4_SCENE_FLAG_NON_SPATIAL: u32 = 1 << 5;
const HEAD_TRACK_OFF: u32 = 0;
const HEAD_TRACK_AIRPODS: u32 = 2;
const ENGINE_AUTO: u32 = 0;
const ENGINE_LEGACY: u32 = 1;
const ENGINE_OPENJOC: u32 = 2;
const OPENJOC_BINAURAL_REF_GAIN: f32 = 1.0;
const LEGACY_BINAURAL_REF_GAIN: f32 = 1.9054607;

const VIRTUAL_714_POSITIONS: [[f64; 3]; 11] = [
    [-1.0, 1.0, 0.0],
    [1.0, 1.0, 0.0],
    [0.0, 1.0, 0.0],
    [-1.0, -1.0, 0.0],
    [1.0, -1.0, 0.0],
    [-1.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [-1.0, 0.5, 1.0],
    [1.0, 0.5, 1.0],
    [-1.0, -0.5, 1.0],
    [1.0, -0.5, 1.0],
];

const VIRTUAL_714_SRC_INDEX: [usize; 11] = [0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11];

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Ac4SceneInfo {
    pub frame_id: u64,
    pub confirmed: u32,
    pub presentation_id: i32,
    pub substream_id: u32,
    pub sequence: u32,
    pub source_object_count: u32,
    pub visible_group_count: u32,
    pub delay_samples: u32,
    pub buffered_samples: u32,
    pub non_finite_samples: u32,
    pub dropped_or_concealed: u32,
}

#[derive(Clone, Copy)]
struct Ac4SceneMeta {
    confirmed: bool,
    presentation_id: i32,
    substream_id: u32,
    sequence: u32,
    source_object_count: u32,
    visible_group_count: u32,
    delay_samples: u32,
    sample_rate: u32,
    block_samples: u32,
    speaker_count: u32,
    speaker_rms: [f32; 16],
    head_mode: u32,
    recenter_seq: u32,
    effective_pose: [f32; 3],
    requested_pose: [f32; 3],
    ref_pose: [f32; 3],
    focus: f32,
    height: f32,
    gain_db: f32,
    ims_active: bool,
    ims_binaural: bool,
}

#[derive(Clone, Copy)]
struct Ac4SceneEntry {
    start_frame: u64,
    frame_id: u64,
    scene: [f32; AC4_SCENE_V3_FLOATS],
    meta: Ac4SceneMeta,
}

thread_local! {
    static AC4_LAST_ERROR: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

fn set_ac4_error(message: impl Into<String>) {
    let text = message.into();
    AC4_LAST_ERROR.with(|slot| {
        let mut buf = slot.borrow_mut();
        buf.clear();
        buf.reserve(text.len() + 1);
        for b in text.bytes() {
            buf.push(if b == 0 { b' ' } else { b });
        }
        buf.push(0);
    });
}

fn report_ac4(error: impl core::fmt::Display) -> i32 {
    set_ac4_error(error.to_string());
    -1
}

fn chmap_for_channels(channels: usize) -> CString {
    let s = match channels {
        1 => "mono",
        2 => "fl-fr",
        3 => "fl-fr-fc",
        4 => "fl-fr-bl-br",
        5 => "fl-fr-fc-bl-br",
        6 => "5.1",
        7 => "fl-fr-fc-lfe-bl-br-bc",
        8 => "7.1",
        10 => "fl-fr-fc-lfe-bl-br-tfl-tfr-tbl-tbr",
        12 => "fl-fr-fc-lfe-bl-br-sl-sr-tfl-tfr-tbl-tbr",
        _ => "",
    };
    CString::new(s).unwrap_or_default()
}

fn gain_db_to_linear(gain_db: f64) -> f32 {
    if gain_db.is_finite() {
        10.0_f64.powf(gain_db.clamp(-60.0, 12.0) / 20.0) as f32
    } else {
        1.0
    }
}

#[inline]
fn sum_sq_max_f32(src: &[f32]) -> (f32, f32) {
    let n = src.len();
    let mut i = 0usize;
    #[cfg(target_arch = "aarch64")]
    let (mut sum_sq, mut max_abs) = unsafe {
        use std::arch::aarch64::{
            vabsq_f32, vaddq_f32, vaddvq_f32, vdupq_n_f32, vfmaq_f32, vld1q_f32, vmaxq_f32,
            vmaxvq_f32,
        };
        let p = src.as_ptr();
        let mut s0 = vdupq_n_f32(0.0);
        let mut s1 = vdupq_n_f32(0.0);
        let mut s2 = vdupq_n_f32(0.0);
        let mut s3 = vdupq_n_f32(0.0);
        let mut m0 = vdupq_n_f32(0.0);
        let mut m1 = vdupq_n_f32(0.0);
        while i + 16 <= n {
            let v0 = vld1q_f32(p.add(i));
            let v1 = vld1q_f32(p.add(i + 4));
            let v2 = vld1q_f32(p.add(i + 8));
            let v3 = vld1q_f32(p.add(i + 12));
            s0 = vfmaq_f32(s0, v0, v0);
            s1 = vfmaq_f32(s1, v1, v1);
            s2 = vfmaq_f32(s2, v2, v2);
            s3 = vfmaq_f32(s3, v3, v3);
            m0 = vmaxq_f32(m0, vmaxq_f32(vabsq_f32(v0), vabsq_f32(v1)));
            m1 = vmaxq_f32(m1, vmaxq_f32(vabsq_f32(v2), vabsq_f32(v3)));
            i += 16;
        }
        while i + 4 <= n {
            let v0 = vld1q_f32(p.add(i));
            s0 = vfmaq_f32(s0, v0, v0);
            m0 = vmaxq_f32(m0, vabsq_f32(v0));
            i += 4;
        }
        (
            vaddvq_f32(vaddq_f32(vaddq_f32(s0, s1), vaddq_f32(s2, s3))),
            vmaxvq_f32(vmaxq_f32(m0, m1)),
        )
    };
    #[cfg(not(target_arch = "aarch64"))]
    let (mut sum_sq, mut max_abs) = (0.0f32, 0.0f32);
    while i < n {
        let v = src[i];
        sum_sq += v * v;
        let a = v.abs();
        if !(a <= max_abs) {
            max_abs = a;
        }
        i += 1;
    }
    (sum_sq, max_abs)
}

#[inline]
fn scale_slice_f32(dst: &mut [f32], scale: f32) {
    let n = dst.len();
    let mut i = 0usize;
    #[cfg(target_arch = "aarch64")]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vld1q_f32, vmulq_f32, vst1q_f32};
        let p = dst.as_mut_ptr();
        let vs = vdupq_n_f32(scale);
        while i + 16 <= n {
            vst1q_f32(p.add(i), vmulq_f32(vld1q_f32(p.add(i)), vs));
            vst1q_f32(p.add(i + 4), vmulq_f32(vld1q_f32(p.add(i + 4)), vs));
            vst1q_f32(p.add(i + 8), vmulq_f32(vld1q_f32(p.add(i + 8)), vs));
            vst1q_f32(p.add(i + 12), vmulq_f32(vld1q_f32(p.add(i + 12)), vs));
            i += 16;
        }
        while i + 4 <= n {
            vst1q_f32(p.add(i), vmulq_f32(vld1q_f32(p.add(i)), vs));
            i += 4;
        }
    }
    while i < n {
        dst[i] *= scale;
        i += 1;
    }
}

#[inline]
fn mix_add_scaled_f32(dst: &mut [f32], src: &[f32], g: f32) {
    let n = dst.len().min(src.len());
    let mut i = 0usize;
    #[cfg(target_arch = "aarch64")]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vfmaq_f32, vld1q_f32, vst1q_f32};
        let dp = dst.as_mut_ptr();
        let sp = src.as_ptr();
        let vg = vdupq_n_f32(g);
        while i + 16 <= n {
            vst1q_f32(dp.add(i), vfmaq_f32(vld1q_f32(dp.add(i)), vld1q_f32(sp.add(i)), vg));
            vst1q_f32(
                dp.add(i + 4),
                vfmaq_f32(vld1q_f32(dp.add(i + 4)), vld1q_f32(sp.add(i + 4)), vg),
            );
            vst1q_f32(
                dp.add(i + 8),
                vfmaq_f32(vld1q_f32(dp.add(i + 8)), vld1q_f32(sp.add(i + 8)), vg),
            );
            vst1q_f32(
                dp.add(i + 12),
                vfmaq_f32(vld1q_f32(dp.add(i + 12)), vld1q_f32(sp.add(i + 12)), vg),
            );
            i += 16;
        }
        while i + 4 <= n {
            vst1q_f32(dp.add(i), vfmaq_f32(vld1q_f32(dp.add(i)), vld1q_f32(sp.add(i)), vg));
            i += 4;
        }
    }
    while i < n {
        dst[i] += src[i] * g;
        i += 1;
    }
}

#[inline]
fn mix_add_ramp_f32(dst: &mut [f32], src: &[f32], g0: f32, dg: f32) {
    let n = dst.len().min(src.len());
    let mut i = 0usize;
    let mut g = g0;
    #[cfg(target_arch = "aarch64")]
    unsafe {
        use std::arch::aarch64::{vaddq_f32, vdupq_n_f32, vfmaq_f32, vld1q_f32, vst1q_f32};
        if n >= 4 {
            let dp = dst.as_mut_ptr();
            let sp = src.as_ptr();
            let init = [g0 + dg, g0 + 2.0 * dg, g0 + 3.0 * dg, g0 + 4.0 * dg];
            let mut vg = vld1q_f32(init.as_ptr());
            let vstep = vdupq_n_f32(4.0 * dg);
            while i + 4 <= n {
                vst1q_f32(dp.add(i), vfmaq_f32(vld1q_f32(dp.add(i)), vld1q_f32(sp.add(i)), vg));
                vg = vaddq_f32(vg, vstep);
                i += 4;
            }
            g = g0 + (i as f32) * dg;
        }
    }
    while i < n {
        g += dg;
        dst[i] += src[i] * g;
        i += 1;
    }
}

#[inline]
fn interleave_planar_scaled_into(
    mix: &[f32],
    ch_count: usize,
    samples: usize,
    scale: f32,
    out_pcm: &mut Vec<f32>,
) {
    let needed = samples * ch_count;
    if needed == 0 {
        return;
    }
    debug_assert!(mix.len() >= needed);
    let old_len = out_pcm.len();
    out_pcm.reserve(needed);
    let unity = (scale - 1.0).abs() < 1.0e-6;
    unsafe {
        let dst = out_pcm.as_mut_ptr().add(old_len);
        let src = mix.as_ptr();
        let mut i = 0usize;
        if unity {
            while i + 4 <= samples {
                let d0 = dst.add(i * ch_count);
                let d1 = d0.add(ch_count);
                let d2 = d1.add(ch_count);
                let d3 = d2.add(ch_count);
                for c in 0..ch_count {
                    let s = src.add(c * samples + i);
                    *d0.add(c) = *s;
                    *d1.add(c) = *s.add(1);
                    *d2.add(c) = *s.add(2);
                    *d3.add(c) = *s.add(3);
                }
                i += 4;
            }
            while i < samples {
                let d0 = dst.add(i * ch_count);
                for c in 0..ch_count {
                    *d0.add(c) = *src.add(c * samples + i);
                }
                i += 1;
            }
        } else {
            while i + 4 <= samples {
                let d0 = dst.add(i * ch_count);
                let d1 = d0.add(ch_count);
                let d2 = d1.add(ch_count);
                let d3 = d2.add(ch_count);
                for c in 0..ch_count {
                    let s = src.add(c * samples + i);
                    *d0.add(c) = *s * scale;
                    *d1.add(c) = *s.add(1) * scale;
                    *d2.add(c) = *s.add(2) * scale;
                    *d3.add(c) = *s.add(3) * scale;
                }
                i += 4;
            }
            while i < samples {
                let d0 = dst.add(i * ch_count);
                for c in 0..ch_count {
                    *d0.add(c) = *src.add(c * samples + i) * scale;
                }
                i += 1;
            }
        }
        out_pcm.set_len(old_len + needed);
    }
}

#[inline]
fn equal_power_pair(position: f64) -> (f64, f64) {
    let angle = (PI * 0.5) * position.clamp(0.0, 1.0);
    (angle.cos(), angle.sin())
}

fn eval_row(
    points: &[(f64, usize)],
    u: f64,
    weight: f64,
    output: &mut [f64; MAX_SPEAKER_CHANNELS],
) {
    if points.is_empty() || weight == 0.0 {
        return;
    }
    if points.len() == 1 || u <= points[0].0 {
        output[points[0].1] += weight;
        return;
    }
    let last = points.len() - 1;
    if u >= points[last].0 {
        output[points[last].1] += weight;
        return;
    }
    for i in 0..last {
        let (x0, ch0) = points[i];
        let (x1, ch1) = points[i + 1];
        if u <= x1 {
            let amount = (u - x0) / (x1 - x0);
            let (lower, upper) = equal_power_pair(amount);
            output[ch0] += weight * lower;
            output[ch1] += weight * upper;
            return;
        }
    }
}

fn eval_layer(
    rows: &[SpeakerRow],
    u: f64,
    v: f64,
    weight: f64,
    output: &mut [f64; MAX_SPEAKER_CHANNELS],
) {
    if rows.is_empty() || weight == 0.0 {
        return;
    }
    if rows.len() == 1 || v <= rows[0].y {
        eval_row(rows[0].points, u, weight, output);
        return;
    }
    let last = rows.len() - 1;
    if v >= rows[last].y {
        eval_row(rows[last].points, u, weight, output);
        return;
    }
    for i in 0..last {
        let y0 = rows[i].y;
        let y1 = rows[i + 1].y;
        if v <= y1 {
            let amount = (v - y0) / (y1 - y0);
            let (lower, upper) = equal_power_pair(amount);
            eval_row(rows[i].points, u, weight * lower, output);
            eval_row(rows[i + 1].points, u, weight * upper, output);
            return;
        }
    }
}

fn compute_object_gains(
    layout: &SpeakerLayout,
    u: f64,
    v: f64,
    w: f64,
    object_gain: f64,
) -> [f64; MAX_SPEAKER_CHANNELS] {
    let mut out = [0.0f64; MAX_SPEAKER_CHANNELS];
    if object_gain == 0.0 {
        return out;
    }
    if layout.height_rows.is_empty() {
        let gain = if layout.stereo_attenuation {
            let y_term = (v / 0.6).clamp(0.0, 1.0);
            let z_term = ((w - 0.2) / 0.8).clamp(0.0, 1.0);
            let amount = (y_term + z_term).clamp(0.0, 1.0);
            10f64.powf(ATTENUATION_DB * amount / 20.0) * object_gain
        } else {
            let z_term = ((w - 0.2) / 0.8).clamp(0.0, 1.0);
            10f64.powf(HEIGHT_FOLDDOWN_DB * z_term / 20.0) * object_gain
        };
        eval_layer(layout.floor_rows, u, v, gain, &mut out);
    } else {
        let (floor_w, height_w) = equal_power_pair(w.clamp(0.0, 1.0));
        eval_layer(layout.floor_rows, u, v, floor_w * object_gain, &mut out);
        eval_layer(layout.height_rows, u, v, height_w * object_gain, &mut out);
    }
    out
}

fn wrap_angle(mut a: f64) -> f64 {
    let tau = 2.0 * PI;
    a %= tau;
    if a > PI {
        a -= tau;
    } else if a < -PI {
        a += tau;
    }
    a
}

#[derive(Clone, Copy)]
struct SpatialControls {
    yaw: f64,
    pitch: f64,
    roll: f64,
    walk: [f64; 3],
    focus: f64,
    height: f64,
    gains: [f64; AC4_MAX_CHANNELS],
    head_track_mode: u32,
    recenter_sec: f64,
    recenter_seq: u32,
    ref_yaw: f64,
    ref_pitch: f64,
    ref_roll: f64,
    eff_yaw: f64,
    eff_pitch: f64,
    eff_roll: f64,
    last_pose_yaw: f64,
    last_pose_pitch: f64,
    last_pose_roll: f64,
    audio_time_sec: f64,
    still_since_sec: f64,
}

impl Default for SpatialControls {
    fn default() -> Self {
        Self {
            yaw: 0.0,
            pitch: 0.0,
            roll: 0.0,
            walk: [0.0; 3],
            focus: 0.0,
            height: 1.0,
            gains: [1.0; AC4_MAX_CHANNELS],
            head_track_mode: 1,
            recenter_sec: 4.0,
            recenter_seq: 0,
            ref_yaw: 0.0,
            ref_pitch: 0.0,
            ref_roll: 0.0,
            eff_yaw: 0.0,
            eff_pitch: 0.0,
            eff_roll: 0.0,
            last_pose_yaw: 0.0,
            last_pose_pitch: 0.0,
            last_pose_roll: 0.0,
            audio_time_sec: 0.0,
            still_since_sec: 0.0,
        }
    }
}

impl SpatialControls {
    fn effective_angles(&mut self, dt_sec: f64) -> (f64, f64, f64) {
        let dt = if dt_sec.is_finite() {
            dt_sec.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.audio_time_sec += dt;
        if self.head_track_mode == HEAD_TRACK_OFF {
            self.eff_yaw = 0.0;
            self.eff_pitch = 0.0;
            self.eff_roll = 0.0;
            return (0.0, 0.0, 0.0);
        }
        if self.head_track_mode == HEAD_TRACK_AIRPODS {
            let dy_move = wrap_angle(self.yaw - self.last_pose_yaw).abs();
            let dp_move = (self.pitch - self.last_pose_pitch).abs();
            let dr_move = wrap_angle(self.roll - self.last_pose_roll).abs();
            if dy_move > 0.015 || dp_move > 0.015 || dr_move > 0.015 {
                self.last_pose_yaw = self.yaw;
                self.last_pose_pitch = self.pitch;
                self.last_pose_roll = self.roll;
                self.still_since_sec = self.audio_time_sec;
            }
            if dt > 0.0 && self.audio_time_sec - self.still_since_sec >= 0.6 {
                let tau = self.recenter_sec.clamp(0.5, 30.0);
                let alpha = 1.0 - (-dt / tau).exp();
                self.ref_yaw =
                    wrap_angle(self.ref_yaw + wrap_angle(self.yaw - self.ref_yaw) * alpha);
                self.ref_pitch += (self.pitch - self.ref_pitch) * alpha;
                self.ref_roll =
                    wrap_angle(self.ref_roll + wrap_angle(self.roll - self.ref_roll) * alpha);
            }
            self.eff_yaw = wrap_angle(self.yaw - self.ref_yaw);
            self.eff_pitch = self.pitch - self.ref_pitch;
            self.eff_roll = wrap_angle(self.roll - self.ref_roll);
            return (self.eff_yaw, self.eff_pitch, self.eff_roll);
        }
        self.eff_yaw = self.yaw;
        self.eff_pitch = self.pitch;
        self.eff_roll = self.roll;
        (self.yaw, self.pitch, self.roll)
    }

    fn recenter_now(&mut self) {
        self.ref_yaw = wrap_angle(self.yaw);
        self.ref_pitch = self.pitch;
        self.ref_roll = wrap_angle(self.roll);
        self.eff_yaw = 0.0;
        self.eff_pitch = 0.0;
        self.eff_roll = 0.0;
        self.last_pose_yaw = self.yaw;
        self.last_pose_pitch = self.pitch;
        self.last_pose_roll = self.roll;
        self.still_since_sec = self.audio_time_sec;
        self.recenter_seq = self.recenter_seq.wrapping_add(1);
    }

    fn pose_snapshot(&self) -> (u32, u32, [f32; 3], [f32; 3], [f32; 3]) {
        (
            self.head_track_mode,
            self.recenter_seq,
            [self.eff_yaw as f32, self.eff_pitch as f32, self.eff_roll as f32],
            [self.yaw as f32, self.pitch as f32, self.roll as f32],
            [self.ref_yaw as f32, self.ref_pitch as f32, self.ref_roll as f32],
        )
    }
}

struct BinauralStage {
    renderer: Box<BinauralRenderer>,
    profile: u32,
    hrtf_name: String,
    hrtf_fallback: bool,
    staging: Vec<f64>,
    staged: usize,
    block_out: Vec<f64>,
}

impl BinauralStage {
    fn new(hrtf_path: &str, profile: u32) -> Option<Self> {
        let q = hrtf_path.trim();
        let (field, hrtf_name, hrtf_fallback) = if !q.is_empty() && Path::new(q).is_file() {
            let file_label = Path::new(q)
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or(q)
                .to_string();
            match std::fs::read(q).ok().and_then(|b| load_jochrtf(&b).ok()) {
                Some(f) => (f, file_label, false),
                None => {
                    let (fb_name, fb_bytes) = crate::embedded_hrtf::lookup_embedded_hrtf(None)?;
                    (
                        load_jochrtf(fb_bytes).ok()?,
                        format!("{fb_name} (fallback)"),
                        true,
                    )
                }
            }
        } else {
            let (name, bytes) = crate::embedded_hrtf::lookup_embedded_hrtf(if q.is_empty() {
                None
            } else {
                Some(q)
            })
            .or_else(|| crate::embedded_hrtf::lookup_embedded_hrtf(None))?;
            (load_jochrtf(bytes).ok()?, name.to_string(), false)
        };
        let kernels = builtin_kernels();
        let mut renderer = Box::new(BinauralRenderer::new());
        renderer.configure_kernels(&kernels).ok()?;
        renderer.configure_field(&field).ok()?;
        renderer.configure_room(&RoomConstants::default()).ok()?;
        let mut stage = Self {
            renderer,
            profile: profile.min(2),
            hrtf_name,
            hrtf_fallback,
            staging: vec![0.0; BINAURAL_BLOCK_SAMPLES * OUTPUT_CHANNELS],
            staged: 0,
            block_out: vec![0.0; BINAURAL_BLOCK_SAMPLES * 2],
        };
        stage.apply_sources(&mut SpatialControls::default(), 0.0, false);
        Some(stage)
    }

    fn focus_gain(&self, position: &[f64; 3], head: &[[f64; 3]; 3], controls: &SpatialControls) -> f64 {
        let focus = controls.focus;
        if focus == 0.0 {
            return 1.0;
        }
        let offset = source_offset(position, self.profile);
        let vector = [
            offset[0] - controls.walk[0],
            offset[1] - controls.walk[1],
            offset[2] - controls.walk[2],
        ];
        let length = (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
        if length < 1.0e-9 {
            return 10f64.powf(6.0 * focus / 20.0);
        }
        let face = head[1];
        let cosine = (face[0] * vector[0] + face[1] * vector[1] + face[2] * vector[2]) / length;
        let weight = ((cosine + 1.0) / 2.0).powi(4);
        10f64.powf(focus * (-15.0 + 21.0 * weight) / 20.0)
    }

    fn apply_sources(&mut self, controls: &mut SpatialControls, dt_sec: f64, fade: bool) {
        let (yaw, pitch, roll) = controls.effective_angles(dt_sec);
        let head = head_rotation(yaw, pitch, roll);
        self.renderer.set_listener_pose(&head, &controls.walk);
        let _ = self.renderer.set_source(
            0,
            &[0.0, 1.0, 0.0],
            self.profile,
            controls.gains[0],
            true,
            true,
            fade,
        );
        for (i, base_pos) in VIRTUAL_714_POSITIONS.iter().enumerate() {
            let mut pos = *base_pos;
            pos[2] = (pos[2] * controls.height).clamp(-1.0, 1.0);
            let g = self.focus_gain(&pos, &head, controls);
            let _ = self
                .renderer
                .set_source(i + 1, &pos, self.profile, g, true, false, fade);
        }
        for ch in 12..OUTPUT_CHANNELS {
            let _ = self.renderer.set_source(
                ch,
                &[0.0, 1.0, 0.0],
                self.profile,
                0.0,
                false,
                false,
                fade,
            );
        }
    }

    fn reset(&mut self, controls: &mut SpatialControls) {
        self.renderer.reset();
        self.staging.fill(0.0);
        self.staged = 0;
        self.apply_sources(controls, 0.0, false);
    }

    fn push_virtual_714(
        &mut self,
        v714_planar: &[f32],
        samples: usize,
        sample_rate: u32,
        gain_linear: f32,
        controls: &mut SpatialControls,
        out_pcm: &mut Vec<f32>,
    ) {
        let block_dt = BINAURAL_BLOCK_SAMPLES as f64 / f64::from(sample_rate.max(1));
        let mut idx = 0usize;
        while idx < samples {
            let take = (BINAURAL_BLOCK_SAMPLES - self.staged).min(samples - idx);
            let lfe_src = &v714_planar[3 * samples + idx..3 * samples + idx + take];
            for s in 0..take {
                let dst = (self.staged + s) * OUTPUT_CHANNELS;
                self.staging[dst] = f64::from(lfe_src[s]);
                self.staging[dst + 12..dst + OUTPUT_CHANNELS].fill(0.0);
            }
            for (slot, &vch) in VIRTUAL_714_SRC_INDEX.iter().enumerate() {
                let src_ch = &v714_planar[vch * samples + idx..vch * samples + idx + take];
                let col = 1 + slot;
                for s in 0..take {
                    self.staging[(self.staged + s) * OUTPUT_CHANNELS + col] = f64::from(src_ch[s]);
                }
            }
            self.staged += take;
            idx += take;
            if self.staged == BINAURAL_BLOCK_SAMPLES {
                self.apply_sources(controls, block_dt, true);
                if let Ok(produced) = self.renderer.process(
                    &self.staging,
                    BINAURAL_BLOCK_SAMPLES,
                    1.0,
                    &mut self.block_out,
                ) {
                    let out_gain = gain_linear * LEGACY_BINAURAL_REF_GAIN;
                    out_pcm.reserve(produced * 2);
                    for &v in &self.block_out[..produced * 2] {
                        let sv = (v as f32) * out_gain;
                        out_pcm.push(if sv.is_finite() { sv } else { 0.0 });
                    }
                }
                self.staged = 0;
            }
        }
    }

    fn flush(&mut self, gain_linear: f32, controls: &mut SpatialControls, out_pcm: &mut Vec<f32>) {
        if self.staged > 0 {
            let aligned = self.staged.div_ceil(QMF_HOP_SAMPLES) * QMF_HOP_SAMPLES;
            for s in self.staged..aligned {
                let dst = s * OUTPUT_CHANNELS;
                for ch in 0..OUTPUT_CHANNELS {
                    self.staging[dst + ch] = 0.0;
                }
            }
            self.apply_sources(controls, aligned as f64 / 48_000.0, true);
            if let Ok(produced) = self.renderer.process(
                &self.staging[..aligned * OUTPUT_CHANNELS],
                aligned,
                1.0,
                &mut self.block_out,
            ) {
                let out_gain = gain_linear * LEGACY_BINAURAL_REF_GAIN;
                out_pcm.reserve(produced * 2);
                for &v in &self.block_out[..produced * 2] {
                    let sv = (v as f32) * out_gain;
                    out_pcm.push(if sv.is_finite() { sv } else { 0.0 });
                }
            }
            self.staged = 0;
        }
        if let Ok(produced) = self.renderer.finish(BINAURAL_BLOCK_SAMPLES, &mut self.block_out) {
            let out_gain = gain_linear * LEGACY_BINAURAL_REF_GAIN;
            out_pcm.reserve(produced * 2);
            for &v in &self.block_out[..produced * 2] {
                let sv = (v as f32) * out_gain;
                out_pcm.push(if sv.is_finite() { sv } else { 0.0 });
            }
        }
    }
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn euler_to_orientation(yaw: f64, pitch: f64, roll: f64) -> Option<ListenerOrientation> {
    let (sy, cy) = (yaw * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sr, cr) = (-roll * 0.5).sin_cos();
    let qz = [0.0, 0.0, sy, cy];
    let qx = [sp, 0.0, 0.0, cp];
    let qy = [0.0, sr, 0.0, cr];
    let qzx = quat_mul(qz, qx);
    let q = quat_mul(qzx, qy);
    ListenerOrientation::new(q[0], q[1], q[2], q[3]).ok()
}

fn resolve_openjoc_vlayout(layout_name: &str) -> &'static str {
    match layout_name.trim() {
        "5.1" => "5.1",
        "5.1.2" => "5.1.2",
        "5.1.4" => "5.1.4",
        "7.1" => "7.1",
        "7.1.2" => "7.1.2",
        "9.1.4" => "9.1.4",
        _ => "7.1.4",
    }
}

fn virtual_speaker_positions(vlayout: &str, ch_count: usize) -> Vec<Option<[f64; 3]>> {
    let mut pos = vec![None; ch_count];
    if ch_count >= 3 {
        pos[0] = Some([-1.0, 1.0, 0.0]);
        pos[1] = Some([1.0, 1.0, 0.0]);
        pos[2] = Some([0.0, 1.0, 0.0]);
    }
    match vlayout {
        "5.1" | "5.1.2" | "5.1.4" => {
            if ch_count > 5 {
                pos[4] = Some([-1.0, -0.5, 0.0]);
                pos[5] = Some([1.0, -0.5, 0.0]);
            }
            if ch_count > 7 {
                pos[6] = Some([-1.0, 0.5, 1.0]);
                pos[7] = Some([1.0, 0.5, 1.0]);
            }
            if ch_count > 9 {
                pos[8] = Some([-1.0, -0.5, 1.0]);
                pos[9] = Some([1.0, -0.5, 1.0]);
            }
        }
        "9.1.4" => {
            if ch_count > 9 {
                pos[4] = Some([-1.0, -1.0, 0.0]);
                pos[5] = Some([1.0, -1.0, 0.0]);
                pos[6] = Some([-1.0, 0.0, 0.0]);
                pos[7] = Some([1.0, 0.0, 0.0]);
                pos[8] = Some([-1.0, 0.5, 0.0]);
                pos[9] = Some([1.0, 0.5, 0.0]);
            }
            if ch_count > 13 {
                pos[10] = Some([-1.0, 0.5, 1.0]);
                pos[11] = Some([1.0, 0.5, 1.0]);
                pos[12] = Some([-1.0, -0.5, 1.0]);
                pos[13] = Some([1.0, -0.5, 1.0]);
            }
        }
        _ => {
            if ch_count > 7 {
                pos[4] = Some([-1.0, -1.0, 0.0]);
                pos[5] = Some([1.0, -1.0, 0.0]);
                pos[6] = Some([-1.0, 0.0, 0.0]);
                pos[7] = Some([1.0, 0.0, 0.0]);
            }
            if ch_count > 9 {
                pos[8] = Some([-1.0, 0.5, 1.0]);
                pos[9] = Some([1.0, 0.5, 1.0]);
            }
            if ch_count > 11 {
                pos[10] = Some([-1.0, -0.5, 1.0]);
                pos[11] = Some([1.0, -0.5, 1.0]);
            }
        }
    }
    pos
}

struct Ac4WorkerShared {
    shutdown: bool,
    epoch: u64,
    next_seq: u64,
    requested: Option<(ListenerOrientation, u64, u64)>,
    ready: Option<PreparedBinauralUpdate>,
}

struct Ac4OrientationWorker {
    shared: Arc<(Mutex<Ac4WorkerShared>, Condvar)>,
    ready_flag: Arc<AtomicBool>,
    handle: Option<thread::JoinHandle<()>>,
}

impl Ac4OrientationWorker {
    fn new(preparer: ListenerOrientationPreparer, initial_epoch: u64) -> Self {
        let shared = Arc::new((
            Mutex::new(Ac4WorkerShared {
                shutdown: false,
                epoch: initial_epoch,
                next_seq: 1,
                requested: None,
                ready: None,
            }),
            Condvar::new(),
        ));
        let ready_flag = Arc::new(AtomicBool::new(false));
        let thread_shared = Arc::clone(&shared);
        let thread_ready = Arc::clone(&ready_flag);
        let handle = thread::Builder::new()
            .name("ac4-openjoc-hrir".into())
            .spawn(move || {
                let (lock, cvar) = &*thread_shared;
                loop {
                    let task = {
                        let mut guard = match lock.lock() {
                            Ok(g) => g,
                            Err(_) => break,
                        };
                        while !guard.shutdown && guard.requested.is_none() {
                            guard = match cvar.wait(guard) {
                                Ok(g) => g,
                                Err(_) => return,
                            };
                        }
                        if guard.shutdown {
                            break;
                        }
                        guard.requested.take()
                    };
                    if let Some((orientation, epoch, seq)) = task {
                        if let Ok(prepared) = preparer.prepare(orientation, epoch, seq) {
                            if let Ok(mut guard) = lock.lock() {
                                if !guard.shutdown && guard.epoch == epoch {
                                    guard.ready = Some(prepared);
                                    thread_ready.store(true, Ordering::Release);
                                }
                            }
                        }
                    }
                }
            })
            .ok();
        Self {
            shared,
            ready_flag,
            handle,
        }
    }

    fn request(&self, orientation: ListenerOrientation, epoch: u64) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut guard) = lock.lock() {
            if guard.epoch != epoch {
                guard.epoch = epoch;
                guard.next_seq = 1;
                guard.ready = None;
                self.ready_flag.store(false, Ordering::Release);
            }
            let seq = guard.next_seq;
            guard.next_seq = guard.next_seq.saturating_add(1);
            guard.requested = Some((orientation, epoch, seq));
            cvar.notify_one();
        }
    }

    fn reset_epoch(&self, epoch: u64) {
        let (lock, _) = &*self.shared;
        if let Ok(mut guard) = lock.lock() {
            guard.epoch = epoch;
            guard.next_seq = 1;
            guard.requested = None;
            guard.ready = None;
            self.ready_flag.store(false, Ordering::Release);
        }
    }

    fn take_ready(&self, expected_epoch: u64) -> Option<PreparedBinauralUpdate> {
        if !self.ready_flag.load(Ordering::Acquire) {
            return None;
        }
        let (lock, _) = &*self.shared;
        let mut guard = lock.lock().ok()?;
        let update = guard.ready.take();
        self.ready_flag.store(false, Ordering::Release);
        let update = update?;
        if update.stream_epoch() == expected_epoch {
            Some(update)
        } else {
            None
        }
    }
}

impl Drop for Ac4OrientationWorker {
    fn drop(&mut self) {
        let (lock, cvar) = &*self.shared;
        if let Ok(mut guard) = lock.lock() {
            guard.shutdown = true;
            cvar.notify_all();
        }
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

struct OpenJocBinauralStage {
    preparer: ListenerOrientationPreparer,
    engine: DynamicBinauralRenderer,
    worker: Ac4OrientationWorker,
    mappings: Vec<(usize, SourceId)>,
    lfe_index: Option<usize>,
    lfe_delay_samples: usize,
    lfe_delay: SampleDelay,
    profile: u32,
    hrtf_name: String,
    hrtf_fallback: bool,
    hrtf_taps: u32,
    ch_positions: Vec<Option<[f64; 3]>>,
    prev_ch_weights: Vec<f64>,
    prev_lfe_gain: f64,
    planar: Vec<Vec<f64>>,
    left_buf: Vec<f64>,
    right_buf: Vec<f64>,
    last_sent_yaw: f64,
    last_sent_pitch: f64,
    last_sent_roll: f64,
    audio_time_sec: f64,
    last_request_sec: f64,
    force_update: bool,
}

impl OpenJocBinauralStage {
    fn build_from_bcfg(
        bcfg: &BinauralConfig,
        vlayout: &str,
        ch_count: usize,
        profile: u32,
        hrtf_name: String,
        hrtf_fallback: bool,
    ) -> Result<Self, String> {
        let preparer = ListenerOrientationPreparer::new(bcfg).map_err(|e| e.to_string())?;
        let initial = preparer
            .prepare(ListenerOrientation::IDENTITY, 0, 0)
            .map_err(|e| e.to_string())?;
        let dynamic_sources = initial
            .kernels()
            .iter()
            .map(|kernel| DynamicBinauralSource::new(kernel.source_id(), 1.0))
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| e.to_string())?;
        let mappings: Vec<(usize, SourceId)> = preparer
            .source_mappings()
            .map(|(ch_idx, src_id)| (ch_idx, SourceId::new(src_id)))
            .collect();
        if mappings.iter().any(|&(ch_idx, _)| ch_idx >= ch_count) {
            return Err("openjoc binaural layout channel index out of range".into());
        }
        let lfe_index = preparer.lfe_channel_index().filter(|&idx| idx < ch_count);
        let lfe_delay_samples = preparer.lfe_alignment_delay_samples();
        let hrtf_taps = preparer.max_filter_taps() as u32;
        let max_block = MAX_DYNAMIC_BINAURAL_BLOCK_SAMPLES.min(1024);
        let engine = DynamicBinauralRenderer::new(
            48_000,
            initial,
            dynamic_sources,
            preparer.max_filter_taps(),
            max_block,
            DEFAULT_DYNAMIC_BINAURAL_TRANSITION_SAMPLES,
        )
        .map_err(|e| e.to_string())?;
        let worker = Ac4OrientationWorker::new(preparer.clone(), 0);
        let ch_positions = virtual_speaker_positions(vlayout, ch_count);

        Ok(Self {
            preparer,
            engine,
            worker,
            mappings,
            lfe_index,
            lfe_delay_samples,
            lfe_delay: SampleDelay::new(lfe_delay_samples),
            profile: profile.min(2),
            hrtf_name,
            hrtf_fallback,
            hrtf_taps,
            ch_positions,
            prev_ch_weights: vec![1.0; ch_count],
            prev_lfe_gain: FRAC_1_SQRT_2,
            planar: vec![vec![0.0; max_block]; ch_count],
            left_buf: vec![0.0; max_block],
            right_buf: vec![0.0; max_block],
            last_sent_yaw: 0.0,
            last_sent_pitch: 0.0,
            last_sent_roll: 0.0,
            audio_time_sec: 0.0,
            last_request_sec: -1.0,
            force_update: false,
        })
    }

    fn new(
        hrtf_path: &str,
        vlayout: &str,
        ch_count: usize,
        profile: u32,
    ) -> Result<Self, String> {
        let hq = hrtf_path.trim();
        let lower = hq.to_ascii_lowercase();
        if !hq.is_empty() && lower.ends_with(".sofa") {
            let sofa_try = if Path::new(hq).is_file() {
                std::fs::read(hq)
                    .map_err(|e| e.to_string())
                    .and_then(|sofa_bytes| {
                        let bcfg = BinauralConfig::from_sofa_bytes(
                            sofa_bytes,
                            vlayout.to_string(),
                            BinauralLfePolicy::EqualPowerDualMono,
                        );
                        let name = Path::new(hq)
                            .file_name()
                            .and_then(|n| n.to_str())
                            .unwrap_or(hq)
                            .to_string();
                        Self::build_from_bcfg(&bcfg, vlayout, ch_count, profile, name, false)
                    })
            } else {
                Err(format!("SOFA file '{hq}' not found"))
            };
            match sofa_try {
                Ok(stage) => return Ok(stage),
                Err(err) => {
                    eprintln!(
                        "[ac4-openjoc] custom SOFA '{hq}' failed ({err}), falling back to builtin D2"
                    );
                    let mut fb =
                        BinauralConfig::builtin(BuiltinHrtf::SadieD2Kemar, vlayout.to_string());
                    fb.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
                    return Self::build_from_bcfg(
                        &fb,
                        vlayout,
                        ch_count,
                        profile,
                        "D2 (fallback)".to_string(),
                        true,
                    );
                }
            }
        }
        let (builtin, name) = if lower == "d2" || lower == "kemar" || lower.ends_with("d2.jochrtf")
        {
            (BuiltinHrtf::SadieD2Kemar, "D2")
        } else {
            (BuiltinHrtf::SadieD1Ku100, "D1")
        };
        let mut bcfg = BinauralConfig::builtin(builtin, vlayout.to_string());
        bcfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
        Self::build_from_bcfg(&bcfg, vlayout, ch_count, profile, name.to_string(), false)
    }

    fn channel_interaction_weight(
        &self,
        ch_idx: usize,
        head: &[[f64; 3]; 3],
        controls: &SpatialControls,
    ) -> f64 {
        let has_walk =
            controls.walk[0] != 0.0 || controls.walk[1] != 0.0 || controls.walk[2] != 0.0;
        let has_focus = controls.focus > 0.0;
        if !has_walk && !has_focus {
            return 1.0;
        }
        let Some(base_pos) = self.ch_positions.get(ch_idx).and_then(|p| *p) else {
            return 1.0;
        };
        let pos = [
            base_pos[0],
            base_pos[1],
            (base_pos[2] * controls.height).clamp(-1.0, 1.0),
        ];
        let offset = source_offset(&pos, self.profile);
        let vx = offset[0] - controls.walk[0];
        let vy = offset[1] - controls.walk[1];
        let vz = offset[2] - controls.walk[2];
        let dist = (vx * vx + vy * vy + vz * vz).sqrt();
        let dist_gain = if has_walk {
            let base_dist = (offset[0] * offset[0] + offset[1] * offset[1] + offset[2] * offset[2])
                .sqrt()
                .max(0.25);
            (base_dist / dist.max(0.35)).clamp(0.25, 2.5)
        } else {
            1.0
        };
        let focus_gain = if has_focus {
            if dist < 1.0e-9 {
                10.0_f64.powf(6.0 * controls.focus / 20.0)
            } else {
                let face = head[1];
                let cosine =
                    ((face[0] * vx + face[1] * vy + face[2] * vz) / dist).clamp(-1.0, 1.0);
                let weight = ((cosine + 1.0) * 0.5).powi(4);
                10.0_f64.powf(controls.focus * (-15.0 + 21.0 * weight) / 20.0)
            }
        } else {
            1.0
        };
        dist_gain * focus_gain
    }

    fn sync_orientation(
        &mut self,
        controls: &mut SpatialControls,
        dt_sec: f64,
    ) -> (f64, f64, f64) {
        self.audio_time_sec += dt_sec;
        let (yaw, pitch, roll) = controls.effective_angles(dt_sec);
        let epoch = self.engine.stream_epoch();
        let delta = wrap_angle(yaw - self.last_sent_yaw)
            .abs()
            .max((pitch - self.last_sent_pitch).abs())
            .max(wrap_angle(roll - self.last_sent_roll).abs());
        let due = self.force_update
            || (delta >= 0.015 && self.audio_time_sec - self.last_request_sec >= 0.025);
        if due {
            if let Some(orientation) = euler_to_orientation(yaw, pitch, roll) {
                self.worker.request(orientation, epoch);
                self.last_sent_yaw = yaw;
                self.last_sent_pitch = pitch;
                self.last_sent_roll = roll;
                self.last_request_sec = self.audio_time_sec;
                self.force_update = false;
            }
        }
        if let Some(prepared) = self.worker.take_ready(epoch) {
            if let Ok(accepted) = self.engine.apply_prepared(prepared) {
                drop(accepted.retired_kernels);
            }
        }
        (yaw, pitch, roll)
    }

    fn mark_orientation_dirty(&mut self) {
        self.force_update = true;
    }

    fn reset(&mut self) {
        let next_epoch = self.engine.stream_epoch().saturating_add(1);
        if let Ok(initial) = self
            .preparer
            .prepare(ListenerOrientation::IDENTITY, next_epoch, 0)
        {
            if let Ok(dynamic_sources) = initial
                .kernels()
                .iter()
                .map(|kernel| DynamicBinauralSource::new(kernel.source_id(), 1.0))
                .collect::<Result<Vec<_>, _>>()
            {
                let max_block = self.left_buf.len();
                if let Ok(engine) = DynamicBinauralRenderer::new(
                    48_000,
                    initial,
                    dynamic_sources,
                    self.preparer.max_filter_taps(),
                    max_block,
                    DEFAULT_DYNAMIC_BINAURAL_TRANSITION_SAMPLES,
                ) {
                    self.engine = engine;
                    self.worker.reset_epoch(next_epoch);
                }
            }
        }
        self.lfe_delay = SampleDelay::new(self.lfe_delay_samples);
        self.prev_ch_weights.fill(1.0);
        self.prev_lfe_gain = FRAC_1_SQRT_2;
        self.last_sent_yaw = 0.0;
        self.last_sent_pitch = 0.0;
        self.last_sent_roll = 0.0;
        self.audio_time_sec = 0.0;
        self.last_request_sec = -1.0;
        self.force_update = true;
    }

    fn push_virtual_speakers(
        &mut self,
        mix_planar: &[f32],
        ch_count: usize,
        samples: usize,
        sample_rate: u32,
        gain_linear: f32,
        controls: &mut SpatialControls,
        out_pcm: &mut Vec<f32>,
    ) {
        let max_chunk = self.left_buf.len();
        let sr = f64::from(sample_rate.max(1));
        let interactive = controls.walk[0] != 0.0
            || controls.walk[1] != 0.0
            || controls.walk[2] != 0.0
            || controls.focus > 0.0;
        let out_gain = gain_linear * OPENJOC_BINAURAL_REF_GAIN;
        let unity_out = (out_gain - 1.0).abs() < 1.0e-7;
        let mut offset = 0usize;
        while offset < samples {
            let chunk = (samples - offset).min(max_chunk);
            let dt_sec = chunk as f64 / sr;
            let (yaw, pitch, roll) = self.sync_orientation(controls, dt_sec);
            let head = if controls.focus > 0.0 {
                head_rotation(yaw, pitch, roll)
            } else {
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            };
            let inv_chunk = 1.0 / (chunk as f64);
            for c in 0..ch_count {
                let target_w = if interactive {
                    self.channel_interaction_weight(c, &head, controls)
                } else {
                    1.0
                };
                let prev_w = self.prev_ch_weights[c];
                let delta_w = target_w - prev_w;
                let src = &mix_planar[c * samples + offset..c * samples + offset + chunk];
                let plane = &mut self.planar[c][..chunk];
                if delta_w.abs() > 1.0e-6 {
                    let step = delta_w * inv_chunk;
                    let mut w = prev_w;
                    for (dst, &v) in plane.iter_mut().zip(src.iter()) {
                        w += step;
                        *dst = f64::from(v) * w;
                    }
                } else if (target_w - 1.0).abs() > 1.0e-6 {
                    for (dst, &v) in plane.iter_mut().zip(src.iter()) {
                        *dst = f64::from(v) * target_w;
                    }
                } else {
                    for (dst, &v) in plane.iter_mut().zip(src.iter()) {
                        *dst = f64::from(v);
                    }
                }
                self.prev_ch_weights[c] = target_w;
            }
            let left = &mut self.left_buf[..chunk];
            let right = &mut self.right_buf[..chunk];
            let rendered_ok = if self.mappings.len() <= 32 {
                let mut blocks = [BinauralSourceBlock::new(SourceId::new(0), &[]); 32];
                for (dst, &(ch_idx, src_id)) in blocks.iter_mut().zip(&self.mappings) {
                    *dst = BinauralSourceBlock::new(src_id, &self.planar[ch_idx][..chunk]);
                }
                self.engine
                    .render_block(&blocks[..self.mappings.len()], left, right)
                    .is_ok()
            } else {
                let mut blocks = Vec::with_capacity(self.mappings.len());
                for &(ch_idx, src_id) in &self.mappings {
                    blocks.push(BinauralSourceBlock::new(
                        src_id,
                        &self.planar[ch_idx][..chunk],
                    ));
                }
                self.engine.render_block(&blocks, left, right).is_ok()
            };
            if rendered_ok {
                if let Some(lfe_ch) = self.lfe_index {
                    let target_lfe = controls.gains[0] * FRAC_1_SQRT_2;
                    let prev_lfe = self.prev_lfe_gain;
                    let delta_lfe = target_lfe - prev_lfe;
                    let lfe_plane = &self.planar[lfe_ch][..chunk];
                    if delta_lfe.abs() > 1.0e-9 {
                        let step = delta_lfe * inv_chunk;
                        let mut lg = prev_lfe;
                        for i in 0..chunk {
                            lg += step;
                            let lfe_v = self.lfe_delay.process_sample(lfe_plane[i]) * lg;
                            left[i] += lfe_v;
                            right[i] += lfe_v;
                        }
                    } else {
                        for i in 0..chunk {
                            let lfe_v = self.lfe_delay.process_sample(lfe_plane[i]) * target_lfe;
                            left[i] += lfe_v;
                            right[i] += lfe_v;
                        }
                    }
                    self.prev_lfe_gain = target_lfe;
                }
                out_pcm.reserve(chunk * 2);
                if unity_out {
                    for i in 0..chunk {
                        out_pcm.push(left[i] as f32);
                        out_pcm.push(right[i] as f32);
                    }
                } else {
                    for i in 0..chunk {
                        out_pcm.push((left[i] as f32) * out_gain);
                        out_pcm.push((right[i] as f32) * out_gain);
                    }
                }
            }
            offset += chunk;
        }
    }

    fn flush(&mut self, gain_linear: f32, out_pcm: &mut Vec<f32>) {
        let _ = self.engine.begin_drain();
        let max_chunk = self.left_buf.len();
        loop {
            let rem = self.engine.remaining_tail_samples();
            if rem == 0 {
                break;
            }
            let chunk = rem.min(max_chunk);
            let left = &mut self.left_buf[..chunk];
            let right = &mut self.right_buf[..chunk];
            if self.engine.drain_tail_block(left, right).is_err() {
                break;
            }
            let out_gain = gain_linear * OPENJOC_BINAURAL_REF_GAIN;
            out_pcm.reserve(chunk * 2);
            for i in 0..chunk {
                let lv = (left[i] as f32) * out_gain;
                let rv = (right[i] as f32) * out_gain;
                out_pcm.push(if lv.is_finite() { lv } else { 0.0 });
                out_pcm.push(if rv.is_finite() { rv } else { 0.0 });
            }
        }
    }
}

enum BinauralBackend {
    Legacy(BinauralStage),
    OpenJoc(OpenJocBinauralStage),
}

impl BinauralBackend {
    fn delay_samples(&self) -> u32 {
        match self {
            Self::Legacy(stage) => (stage.staged + QMF_HOP_SAMPLES) as u32,
            Self::OpenJoc(stage) => stage.lfe_delay_samples as u32,
        }
    }

    fn hrtf_info(&self) -> (&str, bool, u32, u32) {
        match self {
            Self::Legacy(stage) => (&stage.hrtf_name, stage.hrtf_fallback, 48_000, 0),
            Self::OpenJoc(stage) => (
                &stage.hrtf_name,
                stage.hrtf_fallback,
                48_000,
                stage.hrtf_taps,
            ),
        }
    }

    fn reset(&mut self, controls: &mut SpatialControls) {
        match self {
            Self::Legacy(stage) => stage.reset(controls),
            Self::OpenJoc(stage) => stage.reset(),
        }
    }

    fn mark_orientation_dirty(&mut self) {
        if let Self::OpenJoc(stage) = self {
            stage.mark_orientation_dirty();
        }
    }

    fn push_virtual(
        &mut self,
        mix_planar: &[f32],
        ch_count: usize,
        samples: usize,
        sample_rate: u32,
        gain_linear: f32,
        controls: &mut SpatialControls,
        out_pcm: &mut Vec<f32>,
    ) {
        match self {
            Self::Legacy(stage) => {
                stage.push_virtual_714(
                    mix_planar,
                    samples,
                    sample_rate,
                    gain_linear,
                    controls,
                    out_pcm,
                );
            }
            Self::OpenJoc(stage) => {
                stage.push_virtual_speakers(
                    mix_planar,
                    ch_count,
                    samples,
                    sample_rate,
                    gain_linear,
                    controls,
                    out_pcm,
                );
            }
        }
    }

    fn flush(&mut self, gain_linear: f32, controls: &mut SpatialControls, out_pcm: &mut Vec<f32>) {
        match self {
            Self::Legacy(stage) => stage.flush(gain_linear, controls, out_pcm),
            Self::OpenJoc(stage) => stage.flush(gain_linear, out_pcm),
        }
    }
}

struct Ac4SpatialRenderer {
    layout: &'static SpeakerLayout,
    binaural: Option<BinauralBackend>,
    controls: SpatialControls,
    prev_gains: Vec<[f32; MAX_SPEAKER_CHANNELS]>,
    initialized: bool,
    scratch: Vec<f32>,
    last_scene: Option<[f32; AC4_SCENE_V3_FLOATS]>,
    last_scene_meta: Option<Ac4SceneMeta>,
    cur_spk_gains: [f64; AC4_MAX_CHANNELS],
    cur_master_gain: f64,
    master_gain_init: bool,
    non_finite_samples: u64,
    lim_gain: f64,
    seek_fade_active: bool,
    seek_fade_wait_signal: bool,
    seek_fade_wait_elapsed: usize,
    seek_fade_pos: usize,
    seek_fade_mute_head: usize,
    seek_fade_len: usize,
}

impl Ac4SpatialRenderer {
    fn build(
        layout: &'static SpeakerLayout,
        binaural: Option<BinauralBackend>,
        controls: SpatialControls,
    ) -> Self {
        Self {
            layout,
            binaural,
            cur_spk_gains: controls.gains,
            controls,
            prev_gains: Vec::new(),
            initialized: false,
            scratch: Vec::new(),
            last_scene: None,
            last_scene_meta: None,
            cur_master_gain: 1.0,
            master_gain_init: false,
            non_finite_samples: 0,
            lim_gain: 1.0,
            seek_fade_active: false,
            seek_fade_wait_signal: false,
            seek_fade_wait_elapsed: 0,
            seek_fade_pos: 0,
            seek_fade_mute_head: 0,
            seek_fade_len: 0,
        }
    }

    fn new(
        output_mode: u32,
        engine: u32,
        layout_name: &str,
        hrtf_path: &str,
        profile: u32,
        head_track_mode: u32,
        recenter_sec: f64,
    ) -> Self {
        let mut controls = SpatialControls::default();
        controls.head_track_mode = head_track_mode;
        controls.recenter_sec = recenter_sec.clamp(0.5, 30.0);
        if output_mode == 2 {
            let hq = hrtf_path.trim();
            let wants_jochrtf_file = !hq.is_empty()
                && hq.to_ascii_lowercase().ends_with(".jochrtf")
                && Path::new(hq).is_file();
            let use_openjoc = match engine {
                ENGINE_LEGACY => false,
                ENGINE_OPENJOC => true,
                _ => !wants_jochrtf_file,
            };
            if use_openjoc {
                let vlayout_name = resolve_openjoc_vlayout(layout_name);
                let vlayout = SpeakerLayout::parse(vlayout_name)
                    .unwrap_or_else(|_| SpeakerLayout::default_20());
                if let Ok(oj) =
                    OpenJocBinauralStage::new(hrtf_path, vlayout_name, vlayout.channels, profile)
                {
                    return Self::build(vlayout, Some(BinauralBackend::OpenJoc(oj)), controls);
                }
            }
            if let Some(bin) = BinauralStage::new(hrtf_path, profile) {
                let v714 =
                    SpeakerLayout::parse("7.1.4").unwrap_or_else(|_| SpeakerLayout::default_20());
                return Self::build(v714, Some(BinauralBackend::Legacy(bin)), controls);
            }
            return Self::build(SpeakerLayout::default_20(), None, controls);
        }
        let trimmed = layout_name.trim();
        let target = if trimmed.is_empty() { "5.1" } else { trimmed };
        let layout = SpeakerLayout::parse(target)
            .or_else(|_| SpeakerLayout::parse("5.1"))
            .unwrap_or_else(|_| SpeakerLayout::default_20());
        Self::build(layout, None, controls)
    }

    fn output_channels(&self) -> usize {
        if self.binaural.is_some() {
            2
        } else {
            self.layout.channels
        }
    }

    fn chmap(&self) -> &'static str {
        if self.binaural.is_some() {
            "fl-fr"
        } else {
            self.layout.chmap
        }
    }

    fn hrtf_info(&self) -> (&str, bool, u32, u32) {
        match self.binaural.as_ref() {
            Some(bin) => bin.hrtf_info(),
            None => ("", false, 0, 0),
        }
    }

    fn base_delay_samples(&self) -> u32 {
        self.binaural
            .as_ref()
            .map_or(0, BinauralBackend::delay_samples)
    }

    fn make_empty_decoded(
        &self,
        sample_rate: u32,
        channels: usize,
        chmap: &str,
        concealed_frames: u64,
        gain_db: f32,
    ) -> Ac4Decoded {
        let (hrtf_name, hrtf_fallback, hrtf_sample_rate, hrtf_taps) = self.hrtf_info();
        let (head_mode, recenter_seq, effective_pose, requested_pose, ref_pose) =
            self.controls.pose_snapshot();
        Ac4Decoded {
            sample_rate,
            channels,
            chmap: chmap.to_string(),
            pcm: Vec::new(),
            scenes: Vec::new(),
            non_finite_samples: self.non_finite_samples,
            concealed_frames,
            hrtf_name: hrtf_name.to_string(),
            hrtf_fallback,
            hrtf_sample_rate,
            hrtf_taps,
            base_delay_samples: self.base_delay_samples(),
            head_mode,
            recenter_seq,
            effective_pose,
            requested_pose,
            ref_pose,
            focus: self.controls.focus as f32,
            height: self.controls.height as f32,
            gain_db,
            speaker_count: self.layout.channels.min(16) as u32,
            spatial_mode: None,
            ims_active: false,
            ims_binaural: false,
        }
    }

    fn reset(&mut self) {
        self.prev_gains.clear();
        self.initialized = false;
        self.last_scene = None;
        self.last_scene_meta = None;
        self.cur_spk_gains = self.controls.gains;
        self.master_gain_init = false;
        self.non_finite_samples = 0;
        self.lim_gain = 1.0;
        self.seek_fade_active = true;
        self.seek_fade_wait_signal = true;
        self.seek_fade_wait_elapsed = 0;
        self.seek_fade_pos = 0;
        self.seek_fade_mute_head = 256;
        self.seek_fade_len = 1200;
        if let Some(bin) = self.binaural.as_mut() {
            bin.reset(&mut self.controls);
        }
    }

    fn set_controls(
        &mut self,
        yaw: f64,
        pitch: f64,
        roll: f64,
        x: f64,
        y: f64,
        z: f64,
        focus: f64,
        height: f64,
        gains: Option<([f32; AC4_MAX_CHANNELS], usize)>,
    ) {
        if yaw.is_finite() {
            self.controls.yaw = yaw;
        }
        if pitch.is_finite() {
            self.controls.pitch = pitch;
        }
        if roll.is_finite() {
            self.controls.roll = roll;
        }
        if x.is_finite() {
            self.controls.walk[0] = x;
        }
        if y.is_finite() {
            self.controls.walk[1] = y;
        }
        if z.is_finite() {
            self.controls.walk[2] = z;
        }
        if focus.is_finite() {
            self.controls.focus = focus.clamp(0.0, 1.0);
        }
        if height.is_finite() {
            self.controls.height = height.clamp(0.0, 3.0);
        }
        if let Some((g, count)) = gains {
            let n = count.min(AC4_MAX_CHANNELS);
            for i in 0..n {
                let v = f64::from(g[i]);
                if v.is_finite() {
                    self.controls.gains[i] = v.clamp(0.0, 4.0);
                }
            }
            for i in n..AC4_MAX_CHANNELS {
                self.controls.gains[i] = 1.0;
            }
        }
    }

    fn set_head_tracking(&mut self, mode: u32, recenter_sec: f64, recenter_now: bool) {
        self.controls.head_track_mode = mode;
        if recenter_sec.is_finite() {
            self.controls.recenter_sec = recenter_sec.clamp(0.5, 30.0);
        }
        if recenter_now {
            self.controls.recenter_now();
        }
        if let Some(bin) = self.binaural.as_mut() {
            bin.mark_orientation_dirty();
        }
    }

    fn apply_master_gain_and_limiter(
        &mut self,
        out_pcm: &mut [f32],
        out_start: usize,
        gain_linear: f32,
    ) {
        let out_ch = self.output_channels();
        self.apply_master_gain_and_limiter_ch(out_pcm, out_start, out_ch, gain_linear);
    }

    fn apply_master_gain_and_limiter_ch(
        &mut self,
        out_pcm: &mut [f32],
        out_start: usize,
        out_ch: usize,
        gain_linear: f32,
    ) {
        if out_ch == 0 || out_pcm.len() <= out_start {
            return;
        }
        let target_gain = if gain_linear.is_finite() {
            f64::from(gain_linear)
        } else {
            1.0
        };
        if !self.master_gain_init {
            self.cur_master_gain = target_gain;
            self.master_gain_init = true;
        }
        let frames = (out_pcm.len() - out_start) / out_ch;
        let ramp_len = frames.min(256);
        let start_gain = self.cur_master_gain;
        let gain_delta = target_gain - start_gain;
        let do_gain_ramp = ramp_len > 0 && gain_delta.abs() > 1.0e-6;
        let inv_ramp = if ramp_len > 0 {
            1.0 / (ramp_len as f64)
        } else {
            1.0
        };

        const KNEE: f64 = 0.88;
        const CEIL: f64 = 0.985;
        const SPAN: f64 = CEIL - KNEE;
        const ATTACK: f64 = 0.15;
        const RELEASE: f64 = 0.0004;

        if !self.seek_fade_active
            && !do_gain_ramp
            && self.lim_gain >= 0.999999
            && target_gain.is_finite()
        {
            let thresh = (KNEE / target_gain.abs().max(1.0e-12)) as f32;
            let (sq, max_abs) = sum_sq_max_f32(&out_pcm[out_start..]);
            if sq.is_finite() && max_abs <= thresh {
                if (target_gain - 1.0).abs() >= 1.0e-6 {
                    scale_slice_f32(&mut out_pcm[out_start..], target_gain as f32);
                }
                self.cur_master_gain = target_gain;
                return;
            }
        }

        for (idx, frame) in out_pcm[out_start..].chunks_exact_mut(out_ch).enumerate() {
            let mg = if do_gain_ramp && idx < ramp_len {
                start_gain + gain_delta * ((idx + 1) as f64 * inv_ramp)
            } else {
                target_gain
            };
            let mut peak = 0.0f64;
            for s in frame.iter_mut() {
                let v = f64::from(*s) * mg;
                let fv = if v.is_finite() { v } else { 0.0 };
                *s = fv as f32;
                let a = fv.abs();
                if a > peak {
                    peak = a;
                }
            }
            if self.seek_fade_active {
                if self.seek_fade_wait_signal {
                    if peak > 3.0e-5 {
                        self.seek_fade_wait_signal = false;
                    } else {
                        self.seek_fade_wait_elapsed += 1;
                        if self.seek_fade_wait_elapsed >= 4096 {
                            self.seek_fade_active = false;
                        } else {
                            for s in frame.iter_mut() {
                                *s = 0.0;
                            }
                            continue;
                        }
                    }
                }
                if self.seek_fade_active {
                    let pos = self.seek_fade_pos;
                    let mute_head = self.seek_fade_mute_head;
                    let len = self.seek_fade_len;
                    self.seek_fade_pos = pos + 1;
                    let fade = if pos < mute_head {
                        0.0
                    } else if pos < mute_head + len {
                        let t = (pos - mute_head) as f64 / (len as f64);
                        0.5 * (1.0 - (PI * t).cos())
                    } else {
                        self.seek_fade_active = false;
                        1.0
                    };
                    if fade < 1.0 {
                        for s in frame.iter_mut() {
                            *s = (f64::from(*s) * fade) as f32;
                        }
                        peak *= fade;
                    }
                }
            }
            let target_lim = if peak > KNEE {
                let soft_peak = KNEE + SPAN * ((peak - KNEE) / SPAN).tanh();
                soft_peak / peak
            } else {
                1.0
            };
            if target_lim < self.lim_gain {
                self.lim_gain += (target_lim - self.lim_gain) * ATTACK;
            } else {
                self.lim_gain += (target_lim - self.lim_gain) * RELEASE;
            }
            if self.lim_gain < 0.999999 {
                let g = self.lim_gain;
                for s in frame.iter_mut() {
                    let mut v = f64::from(*s) * g;
                    let a = v.abs();
                    if a > CEIL {
                        v = v.signum() * (KNEE + SPAN * ((a - KNEE) / SPAN).tanh());
                    }
                    *s = v as f32;
                }
            }
        }
        self.cur_master_gain = target_gain;
    }

    fn render_scene(
        &mut self,
        scene: &AjocSceneFrame,
        gain_linear: f32,
        gain_db: f32,
        out_pcm: &mut Vec<f32>,
    ) {
        let samples = scene.samples;
        if samples == 0 {
            return;
        }
        let ch_count = self.layout.channels;
        let needed = samples * ch_count;
        if self.scratch.len() < needed {
            self.scratch.resize(needed, 0.0);
        }
        let mix = &mut self.scratch[..needed];
        mix.fill(0.0);

        let n_obj = scene.objects.len();
        if self.prev_gains.len() != n_obj {
            self.prev_gains = vec![[0.0; MAX_SPEAKER_CHANNELS]; n_obj];
            self.initialized = false;
        }

        let mut scene_out = [0.0f32; AC4_SCENE_V3_FLOATS];
        let is_openjoc_binaural = matches!(self.binaural, Some(BinauralBackend::OpenJoc(_)));
        let visible_count = n_obj.min(AC4_MAX_OBJECTS);
        let mut any_non_finite = false;

        for o in 0..n_obj {
            let (u, v, z_signed, base_gain) = if let Some(m) = scene.meta.get(o) {
                (
                    (f64::from(m.x) / 62.0).clamp(0.0, 1.0),
                    (f64::from(m.y) / 62.0).clamp(0.0, 1.0),
                    (f64::from(m.z) / 15.0).clamp(-1.0, 1.0),
                    if m.active { f64::from(m.gain) } else { 0.0 },
                )
            } else {
                (0.5, 0.0, 0.0, 1.0)
            };
            let src = &scene.objects[o];
            let n = samples.min(src.len());
            let (sum_sq_f32, _) = sum_sq_max_f32(&src[..n]);
            let sum_sq = if sum_sq_f32.is_finite() {
                f64::from(sum_sq_f32)
            } else {
                let mut acc = 0.0f64;
                for &raw in &src[..n] {
                    let s = f64::from(raw);
                    if s.is_finite() {
                        acc += s * s;
                    } else {
                        any_non_finite = true;
                        self.non_finite_samples = self.non_finite_samples.saturating_add(1);
                    }
                }
                acc
            };
            let raw_rms = if n > 0 { (sum_sq / n as f64).sqrt() } else { 0.0 };
            let eff_rms = raw_rms * base_gain.abs();
            if o < AC4_MAX_OBJECTS {
                scene_out[o * 3] = (u * 2.0 - 1.0) as f32;
                scene_out[o * 3 + 1] = (1.0 - v * 2.0) as f32;
                scene_out[o * 3 + 2] = z_signed as f32;
                scene_out[AC4_MAX_OBJECTS * 3 + 1 + o] = eff_rms as f32;
            }
        }

        let n_subblocks = if scene.subblocks.is_empty() {
            1
        } else {
            scene.subblocks.len()
        };
        for b_idx in 0..n_subblocks {
            let s_start = (b_idx * samples) / n_subblocks;
            let s_end = ((b_idx + 1) * samples) / n_subblocks;
            if s_end <= s_start {
                continue;
            }
            let sub_len = s_end - s_start;
            let inv_sub = 1.0f32 / (sub_len as f32);
            let sub_meta: &[AjocObjectState] = if scene.subblocks.is_empty() {
                &scene.meta
            } else {
                &scene.subblocks[b_idx]
            };
            for o in 0..n_obj {
                let (u, v, w_pan, base_gain) = if let Some(m) = sub_meta.get(o) {
                    (
                        (f64::from(m.x) / 62.0).clamp(0.0, 1.0),
                        (f64::from(m.y) / 62.0).clamp(0.0, 1.0),
                        (f64::from(m.z.max(0)) / 15.0).clamp(0.0, 1.0),
                        if m.active { f64::from(m.gain) } else { 0.0 },
                    )
                } else {
                    (0.5, 0.0, 0.0, 1.0)
                };
                let ctrl_gain = if self.binaural.is_some() && o + 1 < AC4_MAX_CHANNELS {
                    self.controls.gains[o + 1]
                } else {
                    1.0
                };
                let obj_gain = base_gain * ctrl_gain;
                let w_render = if is_openjoc_binaural {
                    (w_pan * self.controls.height).clamp(0.0, 1.0)
                } else {
                    w_pan
                };
                let target64 = compute_object_gains(self.layout, u, v, w_render, obj_gain);
                let mut target = [0.0f32; MAX_SPEAKER_CHANNELS];
                for c in 0..ch_count {
                    target[c] = target64[c] as f32;
                }
                let prev = if self.initialized {
                    self.prev_gains[o]
                } else {
                    target
                };
                let mut active_chs = [0usize; MAX_SPEAKER_CHANNELS];
                let mut active_len = 0usize;
                let mut prev_e = 0.0f32;
                let mut target_e = 0.0f32;
                let mut changed = false;
                for c in 0..ch_count {
                    let pc = prev[c];
                    let tc = target[c];
                    if pc != 0.0 || tc != 0.0 {
                        active_chs[active_len] = c;
                        active_len += 1;
                        prev_e += pc * pc;
                        target_e += tc * tc;
                        if (tc - pc).abs() > 1.0e-7 {
                            changed = true;
                        }
                    }
                }
                let src = &scene.objects[o];
                let n_end = s_end.min(src.len());
                if active_len > 0 && n_end > s_start {
                    if changed {
                        let prev_norm = prev_e.sqrt();
                        let target_norm = target_e.sqrt();
                        let mut g_cur = [0.0f32; MAX_SPEAKER_CHANNELS];
                        for (k, &c) in active_chs[..active_len].iter().enumerate() {
                            g_cur[k] = prev[c];
                        }
                        let mut i0 = s_start;
                        while i0 < n_end {
                            let i1 = (i0 + 16).min(n_end);
                            let inv_seg = 1.0f32 / ((i1 - i0) as f32);
                            let t1 = (i1 - s_start) as f32 * inv_sub;
                            let omt1 = 1.0 - t1;
                            let mut g_next = [0.0f32; MAX_SPEAKER_CHANNELS];
                            let mut lin_e = 0.0f32;
                            for (k, &c) in active_chs[..active_len].iter().enumerate() {
                                let g = prev[c] * omt1 + target[c] * t1;
                                g_next[k] = g;
                                lin_e += g * g;
                            }
                            let amp_want = prev_norm * omt1 + target_norm * t1;
                            let norm_scale = if lin_e > 1.0e-18 && amp_want > 1.0e-9 {
                                (amp_want / lin_e.sqrt()).min(std::f32::consts::SQRT_2)
                            } else {
                                1.0
                            };
                            for g in g_next.iter_mut().take(active_len) {
                                *g *= norm_scale;
                            }
                            let src_seg = &src[i0..i1];
                            for (k, &c) in active_chs[..active_len].iter().enumerate() {
                                let g0 = g_cur[k];
                                let g1 = g_next[k];
                                let dg = (g1 - g0) * inv_seg;
                                let dst = &mut mix[c * samples + i0..c * samples + i1];
                                if !any_non_finite {
                                    mix_add_ramp_f32(dst, src_seg, g0, dg);
                                } else {
                                    let mut g = g0;
                                    for (d, &s) in dst.iter_mut().zip(src_seg.iter()) {
                                        g += dg;
                                        if s.is_finite() {
                                            *d += s * g;
                                        }
                                    }
                                }
                                g_cur[k] = g1;
                            }
                            i0 = i1;
                        }
                    } else {
                        let src_slice = &src[s_start..n_end];
                        for &c in &active_chs[..active_len] {
                            let g = target[c];
                            if g != 0.0 {
                                let dst = &mut mix[c * samples + s_start..c * samples + n_end];
                                if !any_non_finite {
                                    mix_add_scaled_f32(dst, src_slice, g);
                                } else {
                                    for (d, &s) in dst.iter_mut().zip(src_slice.iter()) {
                                        if s.is_finite() {
                                            *d += s * g;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                self.prev_gains[o] = target;
            }
            self.initialized = true;
        }

        let mut lfe_rms = 0.0f64;
        if let Some(lfe_pcm) = scene.lfe.as_ref() {
            let n = samples.min(lfe_pcm.len());
            let (lfe_sq_f32, _) = sum_sq_max_f32(&lfe_pcm[..n]);
            let lfe_ok = lfe_sq_f32.is_finite();
            let lfe_sq = if lfe_ok {
                if let Some(lfe_ch) = self.layout.lfe_channel {
                    let dst = &mut mix[lfe_ch * samples..lfe_ch * samples + n];
                    mix_add_scaled_f32(dst, &lfe_pcm[..n], 1.0);
                } else if ch_count >= 2 {
                    let (ch0, rest) = mix.split_at_mut(samples);
                    let ch1 = &mut rest[..samples];
                    mix_add_scaled_f32(&mut ch0[..n], &lfe_pcm[..n], 0.25);
                    mix_add_scaled_f32(&mut ch1[..n], &lfe_pcm[..n], 0.25);
                }
                f64::from(lfe_sq_f32)
            } else {
                let mut acc = 0.0f64;
                if let Some(lfe_ch) = self.layout.lfe_channel {
                    let dst = &mut mix[lfe_ch * samples..lfe_ch * samples + n];
                    for i in 0..n {
                        let s = lfe_pcm[i];
                        if s.is_finite() {
                            acc += f64::from(s) * f64::from(s);
                            dst[i] += s;
                        } else {
                            self.non_finite_samples = self.non_finite_samples.saturating_add(1);
                        }
                    }
                } else if ch_count >= 2 {
                    let (ch0, rest) = mix.split_at_mut(samples);
                    let ch1 = &mut rest[..samples];
                    for i in 0..n {
                        let s = lfe_pcm[i];
                        if s.is_finite() {
                            acc += f64::from(s) * f64::from(s);
                            let v = s * 0.25;
                            ch0[i] += v;
                            ch1[i] += v;
                        } else {
                            self.non_finite_samples = self.non_finite_samples.saturating_add(1);
                        }
                    }
                }
                acc
            };
            if n > 0 {
                lfe_rms = (lfe_sq / n as f64).sqrt();
            }
        }

        scene_out[AC4_MAX_OBJECTS * 3] = lfe_rms as f32;
        scene_out[125] = self.controls.walk[0] as f32;
        scene_out[126] = self.controls.walk[1] as f32;
        scene_out[127] = self.controls.walk[2] as f32;

        let out_start = out_pcm.len();
        let spk_n = ch_count.min(16);
        let mut speaker_rms = [0.0f32; 16];
        let is_binaural = self.binaural.is_some();

        let is_concealed_frame = n_obj == 0 && scene.lfe.is_none();
        if is_binaural {
            let mg = if gain_linear.is_finite() {
                gain_linear.abs()
            } else {
                1.0
            };
            let inv_s = 1.0f32 / (samples as f32);
            for c in 0..spk_n {
                let plane = &mix[c * samples..(c + 1) * samples];
                let (sq, _) = sum_sq_max_f32(plane);
                speaker_rms[c] = if sq.is_finite() {
                    (sq * inv_s).sqrt() * mg
                } else {
                    0.0
                };
            }
            if let Some(bin) = self.binaural.as_mut() {
                bin.push_virtual(
                    mix,
                    ch_count,
                    samples,
                    scene.sample_rate,
                    1.0,
                    &mut self.controls,
                    out_pcm,
                );
            }
            if is_concealed_frame && self.seek_fade_wait_signal {
                self.seek_fade_wait_elapsed = 0;
            }
            self.apply_master_gain_and_limiter(out_pcm, out_start, gain_linear);
            if is_concealed_frame && self.seek_fade_wait_signal {
                self.seek_fade_wait_elapsed = 0;
            }
        } else {
            let unity_spk = (0..ch_count.min(AC4_MAX_CHANNELS)).all(|c| {
                (self.cur_spk_gains[c] - 1.0).abs() < 1.0e-7
                    && (self.controls.gains[c] - 1.0).abs() < 1.0e-7
            });
            let target_gain = if gain_linear.is_finite() {
                f64::from(gain_linear)
            } else {
                1.0
            };
            if !self.master_gain_init {
                self.cur_master_gain = target_gain;
                self.master_gain_init = true;
            }
            let can_fast = !self.seek_fade_active
                && unity_spk
                && (target_gain - self.cur_master_gain).abs() <= 1.0e-6
                && self.lim_gain >= 0.999999;
            let mut used_fast = false;
            if can_fast {
                let thresh = (0.88 / target_gain.abs().max(1.0e-12)) as f32;
                let mut ch_sq = [0.0f32; 16];
                let mut all_fast = true;
                for c in 0..ch_count {
                    let (sq, max_abs) = sum_sq_max_f32(&mix[c * samples..(c + 1) * samples]);
                    all_fast &= sq.is_finite() && max_abs <= thresh;
                    if c < 16 {
                        ch_sq[c] = sq;
                    }
                }
                if all_fast {
                    let mg = target_gain as f32;
                    interleave_planar_scaled_into(mix, ch_count, samples, mg, out_pcm);
                    self.cur_master_gain = target_gain;
                    let inv_s = 1.0 / (samples as f64);
                    let mg_abs = mg.abs();
                    for c in 0..spk_n {
                        speaker_rms[c] = (f64::from(ch_sq[c]) * inv_s).sqrt() as f32 * mg_abs;
                    }
                    used_fast = true;
                }
            }
            if !used_fast {
                if unity_spk {
                    interleave_planar_scaled_into(mix, ch_count, samples, 1.0, out_pcm);
                } else {
                    out_pcm.reserve(needed);
                    let spk_ramp = samples.min(256);
                    let inv_spk_ramp = 1.0 / (spk_ramp.max(1) as f64);
                    for i in 0..samples {
                        let t = if i < spk_ramp {
                            (i + 1) as f64 * inv_spk_ramp
                        } else {
                            1.0
                        };
                        for c in 0..ch_count {
                            let ch_gain = if c < AC4_MAX_CHANNELS {
                                self.cur_spk_gains[c]
                                    + (self.controls.gains[c] - self.cur_spk_gains[c]) * t
                            } else {
                                1.0
                            };
                            let sv = mix[c * samples + i] * (ch_gain as f32);
                            out_pcm.push(if sv.is_finite() { sv } else { 0.0 });
                        }
                    }
                    for c in 0..ch_count.min(AC4_MAX_CHANNELS) {
                        self.cur_spk_gains[c] = self.controls.gains[c];
                    }
                }
                if is_concealed_frame && self.seek_fade_wait_signal {
                    self.seek_fade_wait_elapsed = 0;
                }
                self.apply_master_gain_and_limiter(out_pcm, out_start, gain_linear);
                if is_concealed_frame && self.seek_fade_wait_signal {
                    self.seek_fade_wait_elapsed = 0;
                }
                let out_frames = (out_pcm.len() - out_start) / ch_count.max(1);
                if out_frames > 0 {
                    let mut spk_sq = [0.0f64; 16];
                    for frame in out_pcm[out_start..].chunks_exact(ch_count) {
                        for c in 0..spk_n {
                            let v = f64::from(frame[c]);
                            if v.is_finite() {
                                spk_sq[c] += v * v;
                            }
                        }
                    }
                    let inv_f = 1.0 / (out_frames as f64);
                    for c in 0..spk_n {
                        speaker_rms[c] = (spk_sq[c] * inv_f).sqrt() as f32;
                    }
                }
            }
        }

        let renderer_delay = self.base_delay_samples();
        let (head_mode, recenter_seq, effective_pose, requested_pose, ref_pose) =
            self.controls.pose_snapshot();
        self.last_scene = Some(scene_out);
        self.last_scene_meta = Some(Ac4SceneMeta {
            confirmed: scene.confirmed && n_obj > 0,
            presentation_id: scene.presentation_id,
            substream_id: scene.substream_index,
            sequence: scene.sequence,
            source_object_count: n_obj as u32,
            visible_group_count: visible_count as u32,
            delay_samples: scene.delay_samples.saturating_add(renderer_delay),
            sample_rate: scene.sample_rate.max(1),
            block_samples: samples as u32,
            speaker_count: spk_n as u32,
            speaker_rms,
            head_mode,
            recenter_seq,
            effective_pose,
            requested_pose,
            ref_pose,
            focus: self.controls.focus as f32,
            height: self.controls.height as f32,
            gain_db,
            ims_active: false,
            ims_binaural: false,
        });
    }

    fn flush(&mut self, gain_linear: f32, out_pcm: &mut Vec<f32>) {
        let out_start = out_pcm.len();
        if let Some(bin) = self.binaural.as_mut() {
            bin.flush(1.0, &mut self.controls, out_pcm);
        }
        self.apply_master_gain_and_limiter(out_pcm, out_start, gain_linear);
    }
}

fn build_decoder(
    extradata: &[u8],
    presentation_id: i32,
    dialogue_enhancement_db: i32,
) -> Ac4Decoder {
    let mut params = CodecParameters::audio(CodecId::new("ac4"));
    params.sample_rate = Some(48_000);
    params.channels = Some(2);
    let mut dec = Ac4Decoder::new(&params);
    if !extradata.is_empty() {
        dec.set_extradata(extradata);
    }
    if presentation_id >= 0 {
        dec.set_preferred_presentation(presentation_id);
    }
    dec.set_error_concealment(true);
    dec.set_latency_mode(LatencyMode::Raw);
    dec.set_decoding_mode(DecodingMode::Full);
    dec.set_ajoc_scene_only(true);
    if dialogue_enhancement_db > 0 {
        dec.set_dialogue_enhancement_gain_db(dialogue_enhancement_db.clamp(0, 12) as f32);
    }
    dec
}

enum Ac4Cmd {
    Push {
        data: Vec<u8>,
        pcm_buf: Vec<f32>,
    },
    Flush,
    Reset,
    SetGain(f64),
    SetControls {
        yaw: f64,
        pitch: f64,
        roll: f64,
        x: f64,
        y: f64,
        z: f64,
        focus: f64,
        height: f64,
        gains: Option<([f32; AC4_MAX_CHANNELS], usize)>,
    },
    SetHeadTracking {
        mode: u32,
        recenter_sec: f64,
        recenter_now: bool,
    },
    SetImsProfile(String),
    SetImsMode(bool),
    SetImsTuning(Ac4ImsTuning),
    Shutdown,
}

struct Ac4Decoded {
    sample_rate: u32,
    channels: usize,
    chmap: String,
    pcm: Vec<f32>,
    scenes: Vec<(usize, [f32; AC4_SCENE_V3_FLOATS], Ac4SceneMeta)>,
    non_finite_samples: u64,
    concealed_frames: u64,
    hrtf_name: String,
    hrtf_fallback: bool,
    hrtf_sample_rate: u32,
    hrtf_taps: u32,
    base_delay_samples: u32,
    head_mode: u32,
    recenter_seq: u32,
    effective_pose: [f32; 3],
    requested_pose: [f32; 3],
    ref_pose: [f32; 3],
    focus: f32,
    height: f32,
    gain_db: f32,
    speaker_count: u32,
    spatial_mode: Option<bool>,
    ims_active: bool,
    ims_binaural: bool,
}

fn make_ims_decoded(
    ims: &ImsDecoder,
    pcm: Vec<f32>,
    scenes: Vec<(usize, [f32; AC4_SCENE_V3_FLOATS], Ac4SceneMeta)>,
    gain_db: f32,
) -> Ac4Decoded {
    let binaural = ims.is_binaural();
    Ac4Decoded {
        sample_rate: 48_000,
        channels: 2,
        chmap: String::from("fl-fr"),
        pcm,
        scenes,
        non_finite_samples: 0,
        concealed_frames: 0,
        hrtf_name: ims.hrtf_display_name(),
        hrtf_fallback: ims.hrtf_fallback(),
        hrtf_sample_rate: if binaural { 48_000 } else { 0 },
        hrtf_taps: ims.hrtf_taps(),
        base_delay_samples: ims.delay_samples() as u32,
        head_mode: HEAD_TRACK_OFF,
        recenter_seq: 0,
        effective_pose: [0.0; 3],
        requested_pose: [0.0; 3],
        ref_pose: [0.0; 3],
        focus: 0.0,
        height: 1.0,
        gain_db,
        speaker_count: 2,
        spatial_mode: Some(true),
        ims_active: true,
        ims_binaural: binaural,
    }
}

fn build_ims_scene(
    ims: &ImsDecoder,
    pcm: &[f32],
    frames: usize,
    sequence: u32,
    gain_db: f32,
) -> ([f32; AC4_SCENE_V3_FLOATS], Ac4SceneMeta) {
    let tel = ims.telemetry();
    let mut scene = [0.0f32; AC4_SCENE_V3_FLOATS];
    for i in 0..19 {
        let v = tel.band_ratios[i];
        scene[AC4_MAX_OBJECTS * 3 + 1 + i] = if v.is_finite() { v } else { 0.0 };
    }
    scene[113] = if tel.direct_rms.is_finite() {
        tel.direct_rms
    } else {
        0.0
    };
    scene[114] = if tel.room_rms.is_finite() {
        tel.room_rms
    } else {
        0.0
    };
    scene[115] = tel.active_room as f32;

    let mut l_sq = 0.0f64;
    let mut r_sq = 0.0f64;
    if frames > 0 && pcm.len() >= frames * 2 {
        for pair in pcm[..frames * 2].chunks_exact(2) {
            let l = f64::from(pair[0]);
            let r = f64::from(pair[1]);
            if l.is_finite() {
                l_sq += l * l;
            }
            if r.is_finite() {
                r_sq += r * r;
            }
        }
    }
    let inv = if frames > 0 {
        1.0 / (frames as f64)
    } else {
        0.0
    };
    let mut speaker_rms = [0.0f32; 16];
    speaker_rms[0] = (l_sq * inv).sqrt() as f32;
    speaker_rms[1] = (r_sq * inv).sqrt() as f32;
    speaker_rms[2] = scene[113];
    speaker_rms[3] = scene[114];

    let meta = Ac4SceneMeta {
        confirmed: true,
        presentation_id: 0,
        substream_id: 0,
        sequence,
        source_object_count: 0,
        visible_group_count: 19,
        delay_samples: ims.delay_samples() as u32,
        sample_rate: 48_000,
        block_samples: frames as u32,
        speaker_count: 2,
        speaker_rms,
        head_mode: HEAD_TRACK_OFF,
        recenter_seq: 0,
        effective_pose: [0.0; 3],
        requested_pose: [0.0; 3],
        ref_pose: [0.0; 3],
        focus: 0.0,
        height: 1.0,
        gain_db,
        ims_active: true,
        ims_binaural: ims.is_binaural(),
    };
    (scene, meta)
}

fn ingest_frame(
    dec: &mut Ac4Decoder,
    renderer: &mut Ac4SpatialRenderer,
    af: AudioFrame,
    gain_linear: f32,
    gain_db: f32,
    sample_rate: &mut u32,
    channels: &mut usize,
    chmap: &mut String,
    pcm: &mut Vec<f32>,
    scenes: &mut Vec<(usize, [f32; AC4_SCENE_V3_FLOATS], Ac4SceneMeta)>,
    spatial_mode: &mut Option<bool>,
) {
    if let Some(info) = dec.last_info.as_ref() {
        if info.sample_rate > 0 {
            *sample_rate = info.sample_rate;
        }
    }
    if let Some(scene) = dec.take_last_ajoc_scene() {
        *spatial_mode = Some(true);
        if scene.sample_rate > 0 {
            *sample_rate = scene.sample_rate;
        }
        let target_ch = renderer.output_channels();
        let target_map = renderer.chmap();
        if target_ch != *channels || chmap.as_str() != target_map {
            pcm.clear();
            scenes.clear();
            *channels = target_ch;
            *chmap = target_map.to_string();
        }
        let frame_offset = if target_ch > 0 {
            pcm.len() / target_ch
        } else {
            0
        };
        renderer.render_scene(&scene, gain_linear, gain_db, pcm);
        if let (Some(sc), Some(meta)) = (renderer.last_scene.take(), renderer.last_scene_meta.take())
        {
            scenes.push((frame_offset, sc, meta));
        }
        return;
    }
    let Some(plane) = af.data.first() else {
        return;
    };
    let n_samples = af.samples as usize;
    if n_samples == 0 || plane.len() < 2 {
        return;
    }
    let total_i16 = plane.len() / 2;
    let ch = if total_i16 >= n_samples {
        total_i16 / n_samples
    } else {
        *channels
    };
    if ch == 0 {
        return;
    }
    *spatial_mode = Some(false);
    if renderer.initialized {
        renderer.reset();
    }
    if ch != *channels {
        pcm.clear();
        scenes.clear();
        *channels = ch;
        *chmap = chmap_for_channels(ch).to_string_lossy().into_owned();
    }
    let out_start = pcm.len();
    let used_bytes = n_samples * ch * 2;
    let slice = &plane[..used_bytes.min(plane.len())];
    pcm.reserve(n_samples * ch);
    const SCALE: f32 = 1.0_f32 / 32768.0_f32;
    for chunk in slice.chunks_exact(2) {
        let s = i16::from_le_bytes([chunk[0], chunk[1]]) as f32 * SCALE;
        pcm.push(if s.is_finite() { s } else { 0.0 });
    }
    renderer.apply_master_gain_and_limiter_ch(pcm, out_start, ch, gain_linear);
}

#[allow(clippy::too_many_arguments)]
fn drain_worker(
    dec: &mut Ac4Decoder,
    renderer: &mut Ac4SpatialRenderer,
    gain_linear: f32,
    gain_db: f32,
    sample_rate: &mut u32,
    channels: &mut usize,
    chmap: &mut String,
    flush_tail: bool,
    mut pcm: Vec<f32>,
) -> Result<Ac4Decoded, String> {
    pcm.clear();
    let mut scenes = Vec::new();
    let mut spatial_mode = None;
    loop {
        match dec.receive_frame() {
            Ok(Frame::Audio(af)) => {
                ingest_frame(
                    dec,
                    renderer,
                    af,
                    gain_linear,
                    gain_db,
                    sample_rate,
                    channels,
                    chmap,
                    &mut pcm,
                    &mut scenes,
                    &mut spatial_mode,
                );
            }
            Ok(_) => {}
            Err(Error::NeedMore) | Err(Error::Eof) => {
                if flush_tail && renderer.initialized {
                    renderer.flush(gain_linear, &mut pcm);
                }
                let mut decoded = renderer.make_empty_decoded(
                    *sample_rate,
                    *channels,
                    chmap,
                    dec.concealed_frames(),
                    gain_db,
                );
                decoded.pcm = pcm;
                decoded.scenes = scenes;
                decoded.spatial_mode = spatial_mode;
                return Ok(decoded);
            }
            Err(err) => return Err(err.to_string()),
        }
    }
}

pub struct Ac4Stream {
    cmd_tx: Option<mpsc::Sender<Ac4Cmd>>,
    resp_rx: mpsc::Receiver<Result<Ac4Decoded, String>>,
    worker: Option<thread::JoinHandle<()>>,
    sample_rate: u32,
    channels: usize,
    chmap_cstr: CString,
    pcm_buf: Vec<f32>,
    pcm_recycle: Vec<f32>,
    pcm_offset: usize,
    produced_frames: u64,
    pulled_frames: u64,
    next_frame_id: u64,
    scene_epoch: u32,
    scene_queue: VecDeque<Ac4SceneEntry>,
    ready_scene: Option<Ac4SceneEntry>,
    non_finite_samples: u64,
    concealed_frames: u64,
    hrtf_name: String,
    hrtf_fallback: bool,
    hrtf_sample_rate: u32,
    hrtf_taps: u32,
    base_delay_samples: u32,
    last_head_mode: u32,
    last_recenter_seq: u32,
    last_effective_pose: [f32; 3],
    last_requested_pose: [f32; 3],
    last_ref_pose: [f32; 3],
    last_focus: f32,
    last_height: f32,
    last_gain_db: f32,
    last_speaker_count: u32,
    non_spatial: bool,
    non_spatial_emit_cooldown: u32,
    ims_active: bool,
    ims_binaural: bool,
}

impl Ac4Stream {
    fn new(
        extradata: Vec<u8>,
        presentation_id: i32,
        dialogue_enhancement_db: i32,
        output_mode: u32,
        engine: u32,
        layout: String,
        hrtf_path: String,
        profile: u32,
        head_track_mode: u32,
        recenter_sec: f64,
        gain_db: f64,
    ) -> Result<Self, String> {
        let mut cur_gain_db = if gain_db.is_finite() {
            gain_db.clamp(-60.0, 12.0) as f32
        } else {
            0.0
        };
        let mut gain_linear = gain_db_to_linear(f64::from(cur_gain_db));
        let (cmd_tx, cmd_rx) = mpsc::channel::<Ac4Cmd>();
        let (resp_tx, resp_rx) = mpsc::channel::<Result<Ac4Decoded, String>>();

        let worker = thread::Builder::new()
            .name("ac4-decoder".into())
            .stack_size(AC4_STACK_BYTES)
            .spawn(move || {
                let mut dec = build_decoder(&extradata, presentation_id, dialogue_enhancement_db);
                let mut renderer = Ac4SpatialRenderer::new(
                    output_mode,
                    engine,
                    &layout,
                    &hrtf_path,
                    profile,
                    head_track_mode,
                    recenter_sec,
                );
                let mut ims_dec: Option<ImsDecoder> = None;
                let mut ims_checked = false;
                let mut ims_profile = String::new();
                let mut ims_hrtf = hrtf_path;
                let mut ims_binaural = output_mode == 2;
                let mut ims_tuning = Ac4ImsTuning::default();
                let mut ims_seq: u32 = 0;
                let mut sample_rate: u32 = 48_000;
                let mut channels: usize = renderer.output_channels();
                let mut chmap: String = renderer.chmap().to_string();
                let _ = resp_tx.send(Ok(renderer.make_empty_decoded(
                    sample_rate,
                    channels,
                    &chmap,
                    0,
                    cur_gain_db,
                )));
                while let Ok(cmd) = cmd_rx.recv() {
                    let res = match cmd {
                        Ac4Cmd::Push { data, mut pcm_buf } => {
                            if !ims_checked {
                                ims_checked = true;
                                if probe_ims_packet(&data) {
                                    let profile_opt = if ims_profile.is_empty() {
                                        None
                                    } else {
                                        Some(ims_profile.as_str())
                                    };
                                    if let Ok(mut ims) = ImsDecoder::new(profile_opt, ims_binaural) {
                                        ims.set_tuning(ims_tuning);
                                        if !ims_hrtf.trim().is_empty() {
                                            let _ = ims.set_hrtf(&ims_hrtf);
                                        }
                                        ims_dec = Some(ims);
                                        sample_rate = 48_000;
                                        channels = 2;
                                        chmap = String::from("fl-fr");
                                    }
                                }
                            }
                            if let Some(ims) = ims_dec.as_mut() {
                                pcm_buf.clear();
                                match ims.decode_frame(&data, &mut pcm_buf) {
                                    Ok(frames) => {
                                        renderer.apply_master_gain_and_limiter_ch(
                                            &mut pcm_buf,
                                            0,
                                            2,
                                            gain_linear,
                                        );
                                        let mut scenes = Vec::new();
                                        if frames > 0 {
                                            ims_seq = ims_seq.wrapping_add(1);
                                            let (sc, meta) = build_ims_scene(
                                                ims,
                                                &pcm_buf,
                                                frames,
                                                ims_seq,
                                                cur_gain_db,
                                            );
                                            scenes.push((0, sc, meta));
                                        }
                                        Ok(make_ims_decoded(ims, pcm_buf, scenes, cur_gain_db))
                                    }
                                    Err(err) => Err(err),
                                }
                            } else {
                                let pkt = Packet::new(
                                    0,
                                    TimeBase::new(1, i64::from(sample_rate.max(1))),
                                    data,
                                );
                                match dec.send_packet(&pkt) {
                                    Ok(()) => drain_worker(
                                        &mut dec,
                                        &mut renderer,
                                        gain_linear,
                                        cur_gain_db,
                                        &mut sample_rate,
                                        &mut channels,
                                        &mut chmap,
                                        false,
                                        pcm_buf,
                                    ),
                                    Err(err) => Err(err.to_string()),
                                }
                            }
                        }
                        Ac4Cmd::Flush => {
                            if let Some(ims) = ims_dec.as_mut() {
                                let mut pcm = Vec::new();
                                match ims.drain(&mut pcm) {
                                    Ok(_) => {
                                        renderer.apply_master_gain_and_limiter_ch(
                                            &mut pcm,
                                            0,
                                            2,
                                            gain_linear,
                                        );
                                        Ok(make_ims_decoded(ims, pcm, Vec::new(), cur_gain_db))
                                    }
                                    Err(err) => Err(err),
                                }
                            } else {
                                match dec.flush() {
                                    Ok(()) => drain_worker(
                                        &mut dec,
                                        &mut renderer,
                                        gain_linear,
                                        cur_gain_db,
                                        &mut sample_rate,
                                        &mut channels,
                                        &mut chmap,
                                        true,
                                        Vec::new(),
                                    ),
                                    Err(err) => Err(err.to_string()),
                                }
                            }
                        }
                        Ac4Cmd::Reset => {
                            renderer.reset();
                            if let Some(ims) = ims_dec.as_mut() {
                                let _ = ims.reset();
                                ims_seq = 0;
                                sample_rate = 48_000;
                                channels = 2;
                                chmap = String::from("fl-fr");
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                ims_checked = false;
                                dec = build_decoder(
                                    &extradata,
                                    presentation_id,
                                    dialogue_enhancement_db,
                                );
                                dec.require_iframe();
                                channels = renderer.output_channels();
                                chmap = renderer.chmap().to_string();
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    0,
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::SetGain(db) => {
                            if db.is_finite() {
                                cur_gain_db = db.clamp(-60.0, 12.0) as f32;
                            }
                            gain_linear = gain_db_to_linear(f64::from(cur_gain_db));
                            if let Some(ims) = ims_dec.as_ref() {
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    dec.concealed_frames(),
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::SetControls {
                            yaw,
                            pitch,
                            roll,
                            x,
                            y,
                            z,
                            focus,
                            height,
                            gains,
                        } => {
                            renderer.set_controls(yaw, pitch, roll, x, y, z, focus, height, gains);
                            if let Some(ims) = ims_dec.as_ref() {
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    dec.concealed_frames(),
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::SetHeadTracking {
                            mode,
                            recenter_sec,
                            recenter_now,
                        } => {
                            renderer.set_head_tracking(mode, recenter_sec, recenter_now);
                            if let Some(ims) = ims_dec.as_ref() {
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    dec.concealed_frames(),
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::SetImsProfile(profile_name) => {
                            let trimmed = profile_name.trim();
                            let lower = trimmed.to_ascii_lowercase();
                            if lower.ends_with(".sofa")
                                || lower.ends_with(".jochrtf")
                                || lower == "none"
                                || lower == "off"
                            {
                                ims_hrtf = if lower == "none" || lower == "off" {
                                    String::new()
                                } else {
                                    trimmed.to_string()
                                };
                                if let Some(ims) = ims_dec.as_mut() {
                                    match ims.set_hrtf(&ims_hrtf) {
                                        Ok(_) => Ok(make_ims_decoded(
                                            ims,
                                            Vec::new(),
                                            Vec::new(),
                                            cur_gain_db,
                                        )),
                                        Err(err) => Err(err),
                                    }
                                } else {
                                    Ok(renderer.make_empty_decoded(
                                        sample_rate,
                                        channels,
                                        &chmap,
                                        dec.concealed_frames(),
                                        cur_gain_db,
                                    ))
                                }
                            } else {
                                ims_profile = profile_name;
                                ims_hrtf.clear();
                                if let Some(ims) = ims_dec.as_mut() {
                                    let opt = if ims_profile.is_empty() {
                                        None
                                    } else {
                                        Some(ims_profile.as_str())
                                    };
                                    match ims.set_profile(opt) {
                                        Ok(_) => Ok(make_ims_decoded(
                                            ims,
                                            Vec::new(),
                                            Vec::new(),
                                            cur_gain_db,
                                        )),
                                        Err(err) => Err(err),
                                    }
                                } else {
                                    Ok(renderer.make_empty_decoded(
                                        sample_rate,
                                        channels,
                                        &chmap,
                                        dec.concealed_frames(),
                                        cur_gain_db,
                                    ))
                                }
                            }
                        }
                        Ac4Cmd::SetImsMode(enabled) => {
                            ims_binaural = enabled;
                            if let Some(ims) = ims_dec.as_mut() {
                                ims.set_binaural(ims_binaural);
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    dec.concealed_frames(),
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::SetImsTuning(tuning) => {
                            ims_tuning = tuning;
                            if let Some(ims) = ims_dec.as_mut() {
                                ims.set_tuning(ims_tuning);
                                Ok(make_ims_decoded(ims, Vec::new(), Vec::new(), cur_gain_db))
                            } else {
                                Ok(renderer.make_empty_decoded(
                                    sample_rate,
                                    channels,
                                    &chmap,
                                    dec.concealed_frames(),
                                    cur_gain_db,
                                ))
                            }
                        }
                        Ac4Cmd::Shutdown => break,
                    };
                    if resp_tx.send(res).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| format!("failed to spawn ac4 worker thread: {e}"))?;

        match resp_rx.recv() {
            Ok(Ok(init)) => {
                let chmap_cstr = CString::new(init.chmap.as_str())
                    .unwrap_or_else(|_| chmap_for_channels(init.channels));
                Ok(Self {
                    cmd_tx: Some(cmd_tx),
                    resp_rx,
                    worker: Some(worker),
                    sample_rate: init.sample_rate,
                    channels: init.channels,
                    chmap_cstr,
                    pcm_buf: Vec::with_capacity(4096 * init.channels.max(2)),
                    pcm_recycle: Vec::with_capacity(4096 * init.channels.max(2)),
                    pcm_offset: 0,
                    produced_frames: 0,
                    pulled_frames: 0,
                    next_frame_id: 0,
                    scene_epoch: 1,
                    scene_queue: VecDeque::with_capacity(16),
                    ready_scene: None,
                    non_finite_samples: 0,
                    concealed_frames: 0,
                    hrtf_name: init.hrtf_name,
                    hrtf_fallback: init.hrtf_fallback,
                    hrtf_sample_rate: init.hrtf_sample_rate,
                    hrtf_taps: init.hrtf_taps,
                    base_delay_samples: init.base_delay_samples,
                    last_head_mode: init.head_mode,
                    last_recenter_seq: init.recenter_seq,
                    last_effective_pose: init.effective_pose,
                    last_requested_pose: init.requested_pose,
                    last_ref_pose: init.ref_pose,
                    last_focus: init.focus,
                    last_height: init.height,
                    last_gain_db: init.gain_db,
                    last_speaker_count: init.speaker_count,
                    non_spatial: false,
                    non_spatial_emit_cooldown: 0,
                    ims_active: false,
                    ims_binaural: output_mode == 2,
                })
            }
            Ok(Err(e)) => Err(e),
            Err(_) => Err("ac4 worker thread exited during init".into()),
        }
    }

    fn apply_decoded(&mut self, mut decoded: Ac4Decoded) {
        if decoded.sample_rate > 0 {
            self.sample_rate = decoded.sample_rate;
        }
        match decoded.spatial_mode {
            Some(true) => {
                self.non_spatial = false;
                self.non_spatial_emit_cooldown = 0;
            }
            Some(false) => {
                if !self.non_spatial {
                    self.non_spatial = true;
                    self.non_spatial_emit_cooldown = 0;
                }
            }
            None => {}
        }
        self.ims_active = decoded.ims_active;
        self.ims_binaural = decoded.ims_binaural;
        self.hrtf_name = decoded.hrtf_name;
        self.hrtf_fallback = decoded.hrtf_fallback;
        self.hrtf_sample_rate = decoded.hrtf_sample_rate;
        self.hrtf_taps = decoded.hrtf_taps;
        self.non_finite_samples = decoded.non_finite_samples;
        self.concealed_frames = decoded.concealed_frames;
        self.base_delay_samples = decoded.base_delay_samples;
        self.last_head_mode = decoded.head_mode;
        self.last_recenter_seq = decoded.recenter_seq;
        self.last_effective_pose = decoded.effective_pose;
        self.last_requested_pose = decoded.requested_pose;
        self.last_ref_pose = decoded.ref_pose;
        self.last_focus = decoded.focus;
        self.last_height = decoded.height;
        self.last_gain_db = decoded.gain_db;
        self.last_speaker_count = decoded.speaker_count;
        if decoded.channels > 0
            && (decoded.channels != self.channels
                || decoded.chmap.as_bytes() != self.chmap_cstr.as_bytes())
        {
            let next_map = CString::new(decoded.chmap.as_str())
                .unwrap_or_else(|_| chmap_for_channels(decoded.channels));
            self.pcm_buf.clear();
            self.pcm_offset = 0;
            self.scene_queue.clear();
            self.ready_scene = None;
            self.produced_frames = self.pulled_frames;
            self.channels = decoded.channels;
            self.chmap_cstr = next_map;
        } else if self.pcm_offset > 0 && self.pcm_offset >= self.pcm_buf.len() {
            self.pcm_buf.clear();
            self.pcm_offset = 0;
        }
        let base_frame = self.produced_frames;
        if !decoded.pcm.is_empty() {
            let added_frames = decoded.pcm.len() / self.channels.max(1);
            if self.pcm_buf.is_empty() {
                self.pcm_offset = 0;
                let mut old = std::mem::replace(&mut self.pcm_buf, decoded.pcm);
                old.clear();
                if old.capacity() >= self.pcm_recycle.capacity() {
                    self.pcm_recycle = old;
                }
            } else {
                self.pcm_buf.extend_from_slice(&decoded.pcm);
                decoded.pcm.clear();
                if decoded.pcm.capacity() >= self.pcm_recycle.capacity() {
                    self.pcm_recycle = decoded.pcm;
                }
            }
            self.produced_frames = self.produced_frames.saturating_add(added_frames as u64);
        } else if decoded.pcm.capacity() > self.pcm_recycle.capacity() {
            self.pcm_recycle = decoded.pcm;
        }
        for (rel_frame, scene, meta) in decoded.scenes {
            self.next_frame_id = self.next_frame_id.saturating_add(1);
            self.scene_queue.push_back(Ac4SceneEntry {
                start_frame: base_frame.saturating_add(rel_frame as u64),
                frame_id: self.next_frame_id,
                scene,
                meta,
            });
            while self.scene_queue.len() > 64 {
                self.scene_queue.pop_front();
            }
        }
    }

    fn send_cmd(&mut self, cmd: Ac4Cmd) -> Result<Ac4Decoded, String> {
        let Some(tx) = self.cmd_tx.as_ref() else {
            return Err("ac4 worker closed".into());
        };
        tx.send(cmd).map_err(|_| "ac4 worker disconnected".to_string())?;
        self.resp_rx
            .recv()
            .map_err(|_| "ac4 worker exited unexpectedly".to_string())?
    }

    fn push(&mut self, data: &[u8]) -> Result<(), String> {
        if data.is_empty() {
            return Ok(());
        }
        if self.pcm_offset >= self.pcm_buf.len() {
            self.pcm_buf.clear();
            self.pcm_offset = 0;
        }
        let pcm_buf = if self.pcm_recycle.capacity() > 0 {
            std::mem::take(&mut self.pcm_recycle)
        } else if self.pcm_buf.is_empty() {
            std::mem::take(&mut self.pcm_buf)
        } else {
            Vec::new()
        };
        let decoded = self.send_cmd(Ac4Cmd::Push {
            data: data.to_vec(),
            pcm_buf,
        })?;
        self.apply_decoded(decoded);
        Ok(())
    }

    fn flush(&mut self) -> Result<(), String> {
        let decoded = self.send_cmd(Ac4Cmd::Flush)?;
        self.apply_decoded(decoded);
        Ok(())
    }

    fn reset(&mut self) {
        self.scene_epoch = self.scene_epoch.wrapping_add(1).max(1);
        if let Ok(decoded) = self.send_cmd(Ac4Cmd::Reset) {
            self.apply_decoded(decoded);
        }
        self.pcm_buf.clear();
        self.pcm_offset = 0;
        self.produced_frames = 0;
        self.pulled_frames = 0;
        self.scene_queue.clear();
        self.ready_scene = None;
        self.non_finite_samples = 0;
        self.concealed_frames = 0;
        self.non_spatial = false;
        self.non_spatial_emit_cooldown = 0;
    }

    fn buffered_frames(&self) -> usize {
        if self.channels == 0 {
            return 0;
        }
        self.pcm_buf.len().saturating_sub(self.pcm_offset) / self.channels
    }

    fn pull(&mut self, out: &mut [f32], max_frames: usize) -> usize {
        if max_frames == 0 || self.channels == 0 {
            return 0;
        }
        let avail = self.buffered_frames();
        let frames = avail.min(max_frames);
        let samples = frames * self.channels;
        out[..samples].copy_from_slice(&self.pcm_buf[self.pcm_offset..self.pcm_offset + samples]);
        self.pcm_offset += samples;
        if self.pcm_offset >= self.pcm_buf.len() {
            self.pcm_buf.clear();
            self.pcm_offset = 0;
        } else if self.pcm_offset >= 16384 {
            self.pcm_buf.drain(..self.pcm_offset);
            self.pcm_offset = 0;
        }
        if frames > 0 {
            let end_frame = self.pulled_frames.saturating_add(frames as u64);
            while self
                .scene_queue
                .front()
                .is_some_and(|e| e.start_frame < end_frame)
            {
                self.ready_scene = self.scene_queue.pop_front();
            }
            self.pulled_frames = end_frame;
        }
        frames
    }

    fn take_scene(&mut self) -> Option<([f32; AC4_SCENE_V3_FLOATS], Ac4SceneInfo)> {
        let entry = self.ready_scene.take()?;
        let info = Ac4SceneInfo {
            frame_id: entry.frame_id,
            confirmed: u32::from(entry.meta.confirmed),
            presentation_id: entry.meta.presentation_id,
            substream_id: entry.meta.substream_id,
            sequence: entry.meta.sequence,
            source_object_count: entry.meta.source_object_count,
            visible_group_count: entry.meta.visible_group_count,
            delay_samples: entry.meta.delay_samples,
            buffered_samples: self.buffered_frames() as u32,
            non_finite_samples: self.non_finite_samples.min(u64::from(u32::MAX)) as u32,
            dropped_or_concealed: self.concealed_frames.min(u64::from(u32::MAX)) as u32,
        };
        Some((entry.scene, info))
    }
}

impl Drop for Ac4Stream {
    fn drop(&mut self) {
        if let Some(tx) = self.cmd_tx.take() {
            let _ = tx.send(Ac4Cmd::Shutdown);
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }
    }
}

#[no_mangle]
pub extern "C" fn ac4_version() -> u32 {
    6
}

#[no_mangle]
pub extern "C" fn ac4_last_error_cstr() -> *const c_char {
    AC4_LAST_ERROR.with(|slot| {
        let buf = slot.borrow();
        if buf.is_empty() {
            b"\0".as_ptr() as *const c_char
        } else {
            buf.as_ptr() as *const c_char
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn ac4_open_v3(
    extradata: *const u8,
    extradata_size: usize,
    presentation_id: i32,
    dialogue_enhancement_db: i32,
    _drc_mode: u32,
    output_mode: u32,
    engine: u32,
    layout: *const c_char,
    hrtf_path: *const c_char,
    profile: u32,
    head_track_mode: u32,
    recenter_sec: f64,
    gain_db: f64,
) -> *mut Ac4Stream {
    let extradata_vec = if !extradata.is_null() && extradata_size > 0 {
        std::slice::from_raw_parts(extradata, extradata_size).to_vec()
    } else {
        Vec::new()
    };
    let layout_str = if layout.is_null() {
        String::from("5.1")
    } else {
        CStr::from_ptr(layout)
            .to_str()
            .unwrap_or("5.1")
            .to_string()
    };
    let hrtf_str = if hrtf_path.is_null() {
        String::new()
    } else {
        CStr::from_ptr(hrtf_path)
            .to_str()
            .unwrap_or("")
            .to_string()
    };
    match Ac4Stream::new(
        extradata_vec,
        presentation_id,
        dialogue_enhancement_db,
        output_mode,
        engine,
        layout_str,
        hrtf_str,
        profile,
        head_track_mode,
        recenter_sec,
        gain_db,
    ) {
        Ok(stream) => Box::into_raw(Box::new(stream)),
        Err(err) => {
            set_ac4_error(err);
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_open_v2(
    extradata: *const u8,
    extradata_size: usize,
    presentation_id: i32,
    dialogue_enhancement_db: i32,
    drc_mode: u32,
    output_mode: u32,
    layout: *const c_char,
    hrtf_path: *const c_char,
    profile: u32,
    head_track_mode: u32,
    recenter_sec: f64,
    gain_db: f64,
) -> *mut Ac4Stream {
    ac4_open_v3(
        extradata,
        extradata_size,
        presentation_id,
        dialogue_enhancement_db,
        drc_mode,
        output_mode,
        ENGINE_AUTO,
        layout,
        hrtf_path,
        profile,
        head_track_mode,
        recenter_sec,
        gain_db,
    )
}

#[no_mangle]
pub unsafe extern "C" fn ac4_open(
    extradata: *const u8,
    extradata_size: usize,
    presentation_id: i32,
    dialogue_enhancement_db: i32,
    drc_mode: u32,
    output_mode: u32,
    layout: *const c_char,
    gain_db: f64,
) -> *mut Ac4Stream {
    ac4_open_v2(
        extradata,
        extradata_size,
        presentation_id,
        dialogue_enhancement_db,
        drc_mode,
        output_mode,
        layout,
        std::ptr::null(),
        1,
        1,
        4.0,
        gain_db,
    )
}

#[no_mangle]
pub unsafe extern "C" fn ac4_close(stream: *mut Ac4Stream) {
    if !stream.is_null() {
        drop(Box::from_raw(stream));
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_reset(stream: *mut Ac4Stream) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    stream.reset();
    0
}

#[no_mangle]
pub unsafe extern "C" fn ac4_push(
    stream: *mut Ac4Stream,
    data: *const u8,
    len: usize,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    if data.is_null() && len > 0 {
        return report_ac4("null ac4 buffer");
    }
    let bytes = if len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(data, len)
    };
    match stream.push(bytes) {
        Ok(()) => 0,
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_flush(stream: *mut Ac4Stream) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    match stream.flush() {
        Ok(()) => 0,
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_pull(
    stream: *mut Ac4Stream,
    out: *mut f32,
    max_samples: u32,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    let max_frames = max_samples as usize;
    if out.is_null() && max_frames > 0 {
        return report_ac4("null output buffer");
    }
    let total = max_frames.saturating_mul(stream.channels);
    let buffer = if total == 0 {
        &mut []
    } else {
        std::slice::from_raw_parts_mut(out, total)
    };
    stream.pull(buffer, max_frames) as i32
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_gain(stream: *mut Ac4Stream, gain_db: f64) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    match stream.send_cmd(Ac4Cmd::SetGain(gain_db)) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_controls_v2(
    stream: *mut Ac4Stream,
    yaw: f64,
    pitch: f64,
    roll: f64,
    x: f64,
    y: f64,
    z: f64,
    focus: f64,
    height: f64,
    gains: *const f32,
    gains_len: u32,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    let gains_arr = if gains.is_null() || gains_len == 0 {
        None
    } else {
        let mut arr = [1.0f32; AC4_MAX_CHANNELS];
        let n = (gains_len as usize).min(AC4_MAX_CHANNELS);
        arr[..n].copy_from_slice(std::slice::from_raw_parts(gains, n));
        Some((arr, n))
    };
    match stream.send_cmd(Ac4Cmd::SetControls {
        yaw,
        pitch,
        roll,
        x,
        y,
        z,
        focus,
        height,
        gains: gains_arr,
    }) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_controls(
    stream: *mut Ac4Stream,
    yaw: f64,
    pitch: f64,
    roll: f64,
    x: f64,
    y: f64,
    z: f64,
    focus: f64,
    height: f64,
    gains: *const f32,
) -> i32 {
    ac4_set_controls_v2(
        stream,
        yaw,
        pitch,
        roll,
        x,
        y,
        z,
        focus,
        height,
        gains,
        OUTPUT_CHANNELS as u32,
    )
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_head_tracking(
    stream: *mut Ac4Stream,
    mode: u32,
    recenter_sec: f64,
    recenter_now: u32,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    match stream.send_cmd(Ac4Cmd::SetHeadTracking {
        mode,
        recenter_sec,
        recenter_now: recenter_now != 0,
    }) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_is_ims(stream: *const Ac4Stream) -> u32 {
    match stream.as_ref() {
        Some(stream) if stream.ims_active => 1,
        _ => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_ims_profile(
    stream: *mut Ac4Stream,
    profile_path: *const c_char,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    let name = if profile_path.is_null() {
        String::new()
    } else {
        match CStr::from_ptr(profile_path).to_str() {
            Ok(s) => s.trim().to_string(),
            Err(_) => return report_ac4("invalid UTF-8 in ims profile"),
        }
    };
    match stream.send_cmd(Ac4Cmd::SetImsProfile(name)) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_ims_mode(stream: *mut Ac4Stream, binaural: u32) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    match stream.send_cmd(Ac4Cmd::SetImsMode(binaural != 0)) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_set_ims_tuning(
    stream: *mut Ac4Stream,
    room_mix: f32,
    direct_mix: f32,
    room_tilt: f32,
    room_size: f32,
    decay: f32,
    hf_damp: f32,
    diffusion: f32,
    predelay: i32,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    let tuning = Ac4ImsTuning {
        room_mix: if room_mix.is_finite() { room_mix } else { 1.0 },
        direct_mix: if direct_mix.is_finite() {
            direct_mix
        } else {
            1.0
        },
        room_tilt: if room_tilt.is_finite() {
            room_tilt
        } else {
            0.0
        },
        room_size: if room_size.is_finite() {
            room_size
        } else {
            1.0
        },
        decay: if decay.is_finite() { decay } else { 1.0 },
        hf_damp: if hf_damp.is_finite() { hf_damp } else { 0.0 },
        diffusion: if diffusion.is_finite() {
            diffusion
        } else {
            -1.0
        },
        predelay,
    };
    match stream.send_cmd(Ac4Cmd::SetImsTuning(tuning)) {
        Ok(decoded) => {
            stream.apply_decoded(decoded);
            0
        }
        Err(err) => report_ac4(err),
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_scene_v3(
    stream: *mut Ac4Stream,
    out: *mut f32,
    info: *mut Ac4SceneInfo,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return 0;
    };
    if out.is_null() {
        return 0;
    }
    let Some((scene, meta)) = stream.take_scene() else {
        return 0;
    };
    std::slice::from_raw_parts_mut(out, AC4_SCENE_V3_FLOATS).copy_from_slice(&scene);
    if !info.is_null() {
        *info = meta;
    }
    1
}

#[no_mangle]
pub unsafe extern "C" fn ac4_scene_v2(
    stream: *mut Ac4Stream,
    out: *mut f32,
    info: *mut Ac4SceneInfo,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return 0;
    };
    if out.is_null() {
        return 0;
    }
    let Some((scene, meta)) = stream.take_scene() else {
        return 0;
    };
    let dst = std::slice::from_raw_parts_mut(out, SCENE_FLOATS);
    dst.fill(0.0);
    dst[..45].copy_from_slice(&scene[..45]);
    dst[45] = scene[AC4_MAX_OBJECTS * 3];
    dst[46..61].copy_from_slice(&scene[AC4_MAX_OBJECTS * 3 + 1..AC4_MAX_OBJECTS * 3 + 16]);
    dst[61..64].copy_from_slice(&scene[125..128]);
    if !info.is_null() {
        *info = meta;
    }
    1
}

#[no_mangle]
pub unsafe extern "C" fn ac4_scene(stream: *mut Ac4Stream, out: *mut f32) -> i32 {
    ac4_scene_v2(stream, out, std::ptr::null_mut())
}

#[no_mangle]
pub unsafe extern "C" fn ac4_buffered(stream: *mut Ac4Stream) -> i32 {
    match stream.as_ref() {
        Some(stream) => stream.buffered_frames() as i32,
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_sample_rate(stream: *mut Ac4Stream) -> u32 {
    match stream.as_ref() {
        Some(stream) => stream.sample_rate,
        None => 48_000,
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_output_channels(stream: *mut Ac4Stream) -> u32 {
    match stream.as_ref() {
        Some(stream) => stream.channels as u32,
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn ac4_pack_scene(
    stream: *mut Ac4Stream,
    pts: f64,
    profile: u32,
    binaural: u32,
    control_seq: u32,
    out_buf: *mut u8,
    out_cap: usize,
    out_meta: *mut JocSceneMeta,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report_ac4("null stream");
    };
    if out_buf.is_null() || out_cap < JOC_SCENE_V2_EXT_BYTES {
        return report_ac4("scene output buffer too small");
    }
    let Some(entry) = stream.ready_scene.take() else {
        if !stream.non_spatial {
            return 0;
        }
        if stream.non_spatial_emit_cooldown > 0 {
            stream.non_spatial_emit_cooldown -= 1;
            return 0;
        }
        stream.non_spatial_emit_cooldown = 32;
        let dst = std::slice::from_raw_parts_mut(out_buf, out_cap);
        let scene = [0.0f32; AC4_SCENE_V3_FLOATS];
        let ext = SceneExtPayload {
            frame_id: 0,
            scene_epoch: stream.scene_epoch,
            control_seq,
            presentation_id: -1,
            substream_id: 0,
            sequence: 0,
            source_object_count: 0,
            visible_object_count: 0,
            delay_samples: 0,
            buffered_samples: stream.buffered_frames() as u32,
            sample_rate: stream.sample_rate,
            block_samples: 0,
            non_finite_samples: 0,
            dropped_or_concealed: 0,
            head_mode: stream.last_head_mode,
            recenter_seq: stream.last_recenter_seq,
            hrtf_sample_rate: stream.hrtf_sample_rate,
            hrtf_taps: stream.hrtf_taps,
            speaker_count: 0,
            effective_pose: stream.last_effective_pose,
            requested_pose: stream.last_requested_pose,
            ref_pose: stream.last_ref_pose,
            focus: stream.last_focus,
            height: stream.last_height,
            gain_db: 0.0,
            speaker_rms: [0.0; 16],
            hrtf_name: &stream.hrtf_name,
        };
        let flags = AC4_SCENE_FLAG_NON_SPATIAL
            | if binaural != 0 {
                JOC_SCENE_FLAG_BINAURAL
            } else {
                0
            };
        let Some(written) = pack_scene_v2_ext(dst, flags, profile, pts, 0, &scene, &ext) else {
            return report_ac4("scene pack failed");
        };
        if !out_meta.is_null() {
            *out_meta = JocSceneMeta {
                frame_id: 0,
                scene_epoch: ext.scene_epoch,
                confirmed: 0,
                presentation_id: -1,
                substream_id: 0,
                sequence: 0,
                source_object_count: 0,
                visible_object_count: 0,
                delay_samples: 0,
                buffered_samples: ext.buffered_samples,
                sample_rate: ext.sample_rate,
                block_samples: 0,
                non_finite_samples: 0,
                dropped_or_concealed: 0,
                hrtf_fallback: 0,
                speaker_count: 0,
            };
        }
        return written as i32;
    };
    let dst = std::slice::from_raw_parts_mut(out_buf, out_cap);
    let buffered = stream.buffered_frames() as u32;
    let non_finite = stream.non_finite_samples.min(u64::from(u32::MAX)) as u32;
    let concealed = stream.concealed_frames.min(u64::from(u32::MAX)) as u32;
    let ext = SceneExtPayload {
        frame_id: entry.frame_id,
        scene_epoch: stream.scene_epoch,
        control_seq,
        presentation_id: entry.meta.presentation_id,
        substream_id: entry.meta.substream_id,
        sequence: entry.meta.sequence,
        source_object_count: entry.meta.source_object_count,
        visible_object_count: entry.meta.visible_group_count,
        delay_samples: entry.meta.delay_samples,
        buffered_samples: buffered,
        sample_rate: entry.meta.sample_rate,
        block_samples: entry.meta.block_samples,
        non_finite_samples: non_finite,
        dropped_or_concealed: concealed,
        head_mode: entry.meta.head_mode,
        recenter_seq: entry.meta.recenter_seq,
        hrtf_sample_rate: stream.hrtf_sample_rate,
        hrtf_taps: stream.hrtf_taps,
        speaker_count: entry.meta.speaker_count,
        effective_pose: entry.meta.effective_pose,
        requested_pose: entry.meta.requested_pose,
        ref_pose: entry.meta.ref_pose,
        focus: entry.meta.focus,
        height: entry.meta.height,
        gain_db: entry.meta.gain_db,
        speaker_rms: entry.meta.speaker_rms,
        hrtf_name: &stream.hrtf_name,
    };
    let mut flags = if entry.meta.ims_active {
        JOC_SCENE_FLAG_IMS
            | if entry.meta.ims_binaural {
                JOC_SCENE_FLAG_BINAURAL
            } else {
                0
            }
    } else if binaural != 0 {
        JOC_SCENE_FLAG_BINAURAL
    } else {
        0
    };
    if entry.meta.confirmed {
        flags |= JOC_SCENE_FLAG_CONFIRMED;
    }
    if stream.hrtf_fallback {
        flags |= JOC_SCENE_FLAG_HRTF_FALLBACK;
    }
    let Some(written) = pack_scene_v2_ext(
        dst,
        flags,
        profile,
        pts,
        entry.meta.visible_group_count,
        &entry.scene,
        &ext,
    ) else {
        return report_ac4("scene pack failed");
    };
    if !out_meta.is_null() {
        *out_meta = JocSceneMeta {
            frame_id: ext.frame_id,
            scene_epoch: ext.scene_epoch,
            confirmed: u32::from(entry.meta.confirmed),
            presentation_id: ext.presentation_id,
            substream_id: ext.substream_id,
            sequence: ext.sequence,
            source_object_count: ext.source_object_count,
            visible_object_count: ext.visible_object_count,
            delay_samples: ext.delay_samples,
            buffered_samples: ext.buffered_samples,
            sample_rate: ext.sample_rate,
            block_samples: ext.block_samples,
            non_finite_samples: ext.non_finite_samples,
            dropped_or_concealed: ext.dropped_or_concealed,
            hrtf_fallback: u32::from(stream.hrtf_fallback),
            speaker_count: ext.speaker_count,
        };
    }
    written as i32
}

#[no_mangle]
pub unsafe extern "C" fn ac4_pack_reset_scene(
    stream: *mut Ac4Stream,
    pts: f64,
    profile: u32,
    binaural: u32,
    control_seq: u32,
    out_buf: *mut u8,
    out_cap: usize,
    out_meta: *mut JocSceneMeta,
) -> i32 {
    let Some(stream) = stream.as_ref() else {
        return report_ac4("null stream");
    };
    if out_buf.is_null() || out_cap < JOC_SCENE_V2_EXT_BYTES {
        return report_ac4("scene output buffer too small");
    }
    let dst = std::slice::from_raw_parts_mut(out_buf, out_cap);
    let scene = [0.0f32; AC4_SCENE_V3_FLOATS];
    let ext = SceneExtPayload {
        frame_id: 0,
        scene_epoch: stream.scene_epoch,
        control_seq,
        presentation_id: -1,
        substream_id: 0,
        sequence: 0,
        source_object_count: 0,
        visible_object_count: 0,
        delay_samples: stream.base_delay_samples,
        buffered_samples: 0,
        sample_rate: stream.sample_rate,
        block_samples: 0,
        non_finite_samples: 0,
        dropped_or_concealed: 0,
        head_mode: stream.last_head_mode,
        recenter_seq: stream.last_recenter_seq,
        hrtf_sample_rate: stream.hrtf_sample_rate,
        hrtf_taps: stream.hrtf_taps,
        speaker_count: stream.last_speaker_count,
        effective_pose: stream.last_effective_pose,
        requested_pose: stream.last_requested_pose,
        ref_pose: stream.last_ref_pose,
        focus: stream.last_focus,
        height: stream.last_height,
        gain_db: stream.last_gain_db,
        speaker_rms: [0.0; 16],
        hrtf_name: &stream.hrtf_name,
    };
    let mut flags = JOC_SCENE_FLAG_RESET
        | if stream.ims_active {
            JOC_SCENE_FLAG_IMS
                | if stream.ims_binaural {
                    JOC_SCENE_FLAG_BINAURAL
                } else {
                    0
                }
        } else if binaural != 0 {
            JOC_SCENE_FLAG_BINAURAL
        } else {
            0
        };
    if stream.hrtf_fallback {
        flags |= JOC_SCENE_FLAG_HRTF_FALLBACK;
    }
    let Some(written) = pack_scene_v2_ext(dst, flags, profile, pts, 0, &scene, &ext) else {
        return report_ac4("scene pack failed");
    };
    if !out_meta.is_null() {
        *out_meta = JocSceneMeta {
            frame_id: 0,
            scene_epoch: ext.scene_epoch,
            confirmed: 0,
            presentation_id: -1,
            substream_id: 0,
            sequence: 0,
            source_object_count: 0,
            visible_object_count: 0,
            delay_samples: ext.delay_samples,
            buffered_samples: 0,
            sample_rate: ext.sample_rate,
            block_samples: 0,
            non_finite_samples: 0,
            dropped_or_concealed: 0,
            hrtf_fallback: u32::from(stream.hrtf_fallback),
            speaker_count: ext.speaker_count,
        };
    }
    written as i32
}

#[no_mangle]
pub unsafe extern "C" fn ac4_chmap_cstr(stream: *mut Ac4Stream) -> *const c_char {
    match stream.as_ref() {
        Some(stream) => stream.chmap_cstr.as_ptr(),
        None => b"\0".as_ptr() as *const c_char,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_test_scene(n_obj: usize, samples: usize, inject_nan: bool) -> AjocSceneFrame {
        let mut objects = Vec::with_capacity(n_obj);
        let mut meta = Vec::with_capacity(n_obj);
        for o in 0..n_obj {
            let mut pcm = vec![0.25f32; samples];
            if inject_nan && o == 0 && samples > 4 {
                pcm[2] = f32::NAN;
                pcm[3] = f32::INFINITY;
            }
            objects.push(pcm);
            meta.push(AjocObjectState {
                active: true,
                x: if o % 2 == 0 { 0 } else { 62 },
                y: 0,
                z: 0,
                gain: 1.0,
            });
        }
        let subblocks = vec![meta.clone(), meta.clone()];
        AjocSceneFrame {
            sample_rate: 48_000,
            samples,
            lfe: Some(vec![0.1f32; samples]),
            objects,
            meta,
            subblocks,
            confirmed: true,
            presentation_id: 0,
            substream_index: 0,
            sequence: 11,
            delay_samples: 320,
        }
    }

    #[test]
    fn speaker_render_tracks_rms_and_sanitizes_non_finite() {
        let mut renderer = Ac4SpatialRenderer::new(1, ENGINE_AUTO, "5.1", "", 1, 1, 4.0);
        let scene = make_test_scene(20, 512, true);
        let mut out = Vec::new();
        renderer.render_scene(&scene, 1.0, 0.0, &mut out);
        assert_eq!(out.len(), 512 * 6);
        assert!(out.iter().all(|v| v.is_finite()));
        assert_eq!(renderer.non_finite_samples, 2);
        let meta = renderer.last_scene_meta.expect("meta missing");
        assert!(meta.confirmed);
        assert_eq!(meta.source_object_count, 20);
        assert_eq!(meta.visible_group_count, 20);
        assert_eq!(meta.speaker_count, 6);
        assert!(meta.speaker_rms[0] > 0.01);
        assert!(meta.speaker_rms[1] > 0.01);
        assert!(meta.speaker_rms[3] > 0.01);

        renderer.reset();
        assert_eq!(renderer.non_finite_samples, 0);
        assert!(renderer.last_scene.is_none());
        assert!(renderer.last_scene_meta.is_none());
    }

    #[test]
    fn spatial_controls_audio_clock_recenter_and_off_mode() {
        let mut ctrl = SpatialControls::default();
        ctrl.head_track_mode = HEAD_TRACK_AIRPODS;
        ctrl.recenter_sec = 2.0;
        ctrl.yaw = 0.8;
        let (y0, _, _) = ctrl.effective_angles(0.0);
        assert!((y0 - 0.8).abs() < 1e-6);
        for _ in 0..40 {
            ctrl.effective_angles(0.1);
        }
        assert!(ctrl.eff_yaw.abs() < 0.25);
        ctrl.recenter_now();
        assert_eq!(ctrl.recenter_seq, 1);
        assert!(ctrl.eff_yaw.abs() < 1e-6);
        ctrl.head_track_mode = HEAD_TRACK_OFF;
        let (y_off, _, _) = ctrl.effective_angles(0.05);
        assert_eq!(y_off, 0.0);
    }

    #[test]
    fn openjoc_sofa_missing_file_falls_back_to_builtin_d2() {
        let stage = OpenJocBinauralStage::new(
            "/nonexistent/path/missing.sofa",
            "7.1.4",
            12,
            1,
        )
        .expect("fallback should succeed");
        assert!(stage.hrtf_fallback);
        assert_eq!(stage.hrtf_name, "D2 (fallback)");
        assert!(stage.hrtf_taps > 0);
    }
}