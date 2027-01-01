use std::cell::RefCell;
use std::ffi::CStr;
use std::os::raw::c_char;

use joc_core::sofa_binaural::head_rotation;
use joc_core::stream::{BinauralProfile, Mode, Stream, StreamConfig, StreamInfo};

mod embedded_hrtf {
    include!(concat!(env!("OUT_DIR"), "/embedded_hrtf.rs"));
}

mod ac4;
mod ims;
mod openjoc_backend;
use openjoc_backend::{
    should_use_openjoc, OpenJocEngine, ENGINE_LEGACY, HEAD_TRACK_AIRPODS, HEAD_TRACK_FIXED,
    HEAD_TRACK_OFF,
};

pub const JOC_SCENE_MAGIC: u32 = 0x5343_4F4A;
pub const JOC_EXT_MAGIC: u32 = 0x5843_4F4A;
pub const JOC_EXT_VERSION: u16 = 1;
pub const JOC_EXT_BYTES: usize = 232;
pub const JOC_SCENE_V1_BASE_BYTES: usize = 280;
pub const JOC_SCENE_V2_BASE_BYTES: usize = 544;
pub const JOC_SCENE_V1_EXT_BYTES: usize = JOC_SCENE_V1_BASE_BYTES + JOC_EXT_BYTES;
pub const JOC_SCENE_V2_EXT_BYTES: usize = JOC_SCENE_V2_BASE_BYTES + JOC_EXT_BYTES;

pub const JOC_SCENE_FLAG_BINAURAL: u32 = 1 << 0;
pub const JOC_SCENE_FLAG_CONFIRMED: u32 = 1 << 1;
pub const JOC_SCENE_FLAG_RESET: u32 = 1 << 2;
pub const JOC_SCENE_FLAG_HAS_EXT: u32 = 1 << 3;
pub const JOC_SCENE_FLAG_HRTF_FALLBACK: u32 = 1 << 4;
pub const JOC_SCENE_FLAG_IMS: u32 = 1 << 6;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct JocSceneMeta {
    pub frame_id: u64,
    pub scene_epoch: u32,
    pub confirmed: u32,
    pub presentation_id: i32,
    pub substream_id: u32,
    pub sequence: u32,
    pub source_object_count: u32,
    pub visible_object_count: u32,
    pub delay_samples: u32,
    pub buffered_samples: u32,
    pub sample_rate: u32,
    pub block_samples: u32,
    pub non_finite_samples: u32,
    pub dropped_or_concealed: u32,
    pub hrtf_fallback: u32,
    pub speaker_count: u32,
}

pub(crate) struct SceneExtPayload<'a> {
    pub frame_id: u64,
    pub scene_epoch: u32,
    pub control_seq: u32,
    pub presentation_id: i32,
    pub substream_id: u32,
    pub sequence: u32,
    pub source_object_count: u32,
    pub visible_object_count: u32,
    pub delay_samples: u32,
    pub buffered_samples: u32,
    pub sample_rate: u32,
    pub block_samples: u32,
    pub non_finite_samples: u32,
    pub dropped_or_concealed: u32,
    pub head_mode: u32,
    pub recenter_seq: u32,
    pub hrtf_sample_rate: u32,
    pub hrtf_taps: u32,
    pub speaker_count: u32,
    pub effective_pose: [f32; 3],
    pub requested_pose: [f32; 3],
    pub ref_pose: [f32; 3],
    pub focus: f32,
    pub height: f32,
    pub gain_db: f32,
    pub speaker_rms: [f32; 16],
    pub hrtf_name: &'a str,
}

#[inline]
fn sanitize_f32(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

#[inline]
fn sanitize_f64(v: f64) -> f64 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}

#[inline]
fn put_u16(buf: &mut [u8], off: usize, v: u16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_u32(buf: &mut [u8], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_i32(buf: &mut [u8], off: usize, v: i32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_u64(buf: &mut [u8], off: usize, v: u64) {
    buf[off..off + 8].copy_from_slice(&v.to_le_bytes());
}

#[inline]
fn put_f32(buf: &mut [u8], off: usize, v: f32) {
    buf[off..off + 4].copy_from_slice(&sanitize_f32(v).to_le_bytes());
}

#[inline]
fn put_f64(buf: &mut [u8], off: usize, v: f64) {
    buf[off..off + 8].copy_from_slice(&sanitize_f64(v).to_le_bytes());
}

fn write_ext_block(dst: &mut [u8], ext: &SceneExtPayload<'_>) {
    put_u32(dst, 0, JOC_EXT_MAGIC);
    put_u16(dst, 4, JOC_EXT_VERSION);
    put_u16(dst, 6, JOC_EXT_BYTES as u16);
    put_u64(dst, 8, ext.frame_id);
    put_u32(dst, 16, ext.scene_epoch);
    put_u32(dst, 20, ext.control_seq);
    put_i32(dst, 24, ext.presentation_id);
    put_u32(dst, 28, ext.substream_id);
    put_u32(dst, 32, ext.sequence);
    put_u32(dst, 36, ext.source_object_count);
    put_u32(dst, 40, ext.visible_object_count);
    put_u32(dst, 44, ext.delay_samples);
    put_u32(dst, 48, ext.buffered_samples);
    put_u32(dst, 52, ext.sample_rate);
    put_u32(dst, 56, ext.block_samples);
    put_u32(dst, 60, ext.non_finite_samples);
    put_u32(dst, 64, ext.dropped_or_concealed);
    put_u32(dst, 68, ext.head_mode);
    put_u32(dst, 72, ext.recenter_seq);
    put_u32(dst, 76, ext.hrtf_sample_rate);
    put_u32(dst, 80, ext.hrtf_taps);
    put_u32(dst, 84, ext.speaker_count);
    put_f32(dst, 88, ext.effective_pose[0]);
    put_f32(dst, 92, ext.effective_pose[1]);
    put_f32(dst, 96, ext.effective_pose[2]);
    put_f32(dst, 100, ext.requested_pose[0]);
    put_f32(dst, 104, ext.requested_pose[1]);
    put_f32(dst, 108, ext.requested_pose[2]);
    put_f32(dst, 112, ext.ref_pose[0]);
    put_f32(dst, 116, ext.ref_pose[1]);
    put_f32(dst, 120, ext.ref_pose[2]);
    put_f32(dst, 124, ext.focus);
    put_f32(dst, 128, ext.height);
    put_f32(dst, 132, ext.gain_db);
    for i in 0..16 {
        put_f32(dst, 136 + i * 4, ext.speaker_rms[i]);
    }
    dst[200..232].fill(0);
    let name_bytes = ext.hrtf_name.as_bytes();
    let copy_len = name_bytes.len().min(32);
    dst[200..200 + copy_len].copy_from_slice(&name_bytes[..copy_len]);
}

pub(crate) fn pack_scene_v1_ext(
    out: &mut [u8],
    flags: u32,
    profile: u32,
    pts: f64,
    scene: &[f32; SCENE_FLOATS],
    ext: &SceneExtPayload<'_>,
) -> Option<usize> {
    if out.len() < JOC_SCENE_V1_EXT_BYTES {
        return None;
    }
    put_u32(out, 0, JOC_SCENE_MAGIC);
    put_u32(out, 4, 1);
    put_u32(out, 8, flags | JOC_SCENE_FLAG_HAS_EXT);
    put_u32(out, 12, profile);
    put_f64(out, 16, pts);
    for (i, &val) in scene.iter().enumerate() {
        put_f32(out, 24 + i * 4, val);
    }
    write_ext_block(
        &mut out[JOC_SCENE_V1_BASE_BYTES..JOC_SCENE_V1_EXT_BYTES],
        ext,
    );
    Some(JOC_SCENE_V1_EXT_BYTES)
}

pub(crate) fn pack_scene_v2_ext(
    out: &mut [u8],
    flags: u32,
    profile: u32,
    pts: f64,
    object_count: u32,
    scene: &[f32; 128],
    ext: &SceneExtPayload<'_>,
) -> Option<usize> {
    if out.len() < JOC_SCENE_V2_EXT_BYTES {
        return None;
    }
    put_u32(out, 0, JOC_SCENE_MAGIC);
    put_u32(out, 4, 2);
    put_u32(out, 8, flags | JOC_SCENE_FLAG_HAS_EXT);
    put_u32(out, 12, profile);
    put_f64(out, 16, pts);
    put_u32(out, 24, object_count);
    put_u32(out, 28, 0);
    for (i, &val) in scene.iter().enumerate() {
        put_f32(out, 32 + i * 4, val);
    }
    write_ext_block(
        &mut out[JOC_SCENE_V2_BASE_BYTES..JOC_SCENE_V2_EXT_BYTES],
        ext,
    );
    Some(JOC_SCENE_V2_EXT_BYTES)
}

fn wrap_pi(mut a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    let pi = std::f64::consts::PI;
    let tau = std::f64::consts::TAU;
    while a > pi {
        a -= tau;
    }
    while a < -pi {
        a += tau;
    }
    a
}

struct LegacyHeadTrack {
    mode: u32,
    recenter_sec: f64,
    raw_yaw: f64,
    raw_pitch: f64,
    raw_roll: f64,
    ref_yaw: f64,
    ref_pitch: f64,
    eff_yaw: f64,
    eff_pitch: f64,
    eff_roll: f64,
    last_raw_yaw: f64,
    last_raw_pitch: f64,
    audio_time_sec: f64,
    still_since_sec: f64,
}

impl LegacyHeadTrack {
    fn new(mode: u32, recenter_sec: f64) -> Self {
        Self {
            mode,
            recenter_sec: if recenter_sec.is_finite() && recenter_sec > 0.0 {
                recenter_sec.clamp(0.5, 30.0)
            } else {
                4.0
            },
            raw_yaw: 0.0,
            raw_pitch: 0.0,
            raw_roll: 0.0,
            ref_yaw: 0.0,
            ref_pitch: 0.0,
            eff_yaw: 0.0,
            eff_pitch: 0.0,
            eff_roll: 0.0,
            last_raw_yaw: 0.0,
            last_raw_pitch: 0.0,
            audio_time_sec: 0.0,
            still_since_sec: 0.0,
        }
    }

    fn set_mode(&mut self, mode: u32, recenter_sec: f64, recenter_now: bool) {
        let prev_mode = self.mode;
        self.mode = mode;
        if recenter_sec.is_finite() && recenter_sec > 0.0 {
            self.recenter_sec = recenter_sec.clamp(0.5, 30.0);
        }
        if recenter_now {
            self.ref_yaw = self.raw_yaw;
            self.ref_pitch = self.raw_pitch;
            self.last_raw_yaw = self.raw_yaw;
            self.last_raw_pitch = self.raw_pitch;
            self.still_since_sec = self.audio_time_sec;
        } else if prev_mode == HEAD_TRACK_AIRPODS && mode == HEAD_TRACK_FIXED {
            self.ref_yaw = 0.0;
            self.ref_pitch = 0.0;
        }
    }

    fn set_pose(&mut self, yaw: f64, pitch: f64, roll: f64) {
        let dy = wrap_pi(yaw - self.last_raw_yaw).abs();
        let dp = (pitch - self.last_raw_pitch).abs();
        if dy > 0.015 || dp > 0.015 {
            self.still_since_sec = self.audio_time_sec;
            self.last_raw_yaw = yaw;
            self.last_raw_pitch = pitch;
        }
        self.raw_yaw = yaw;
        self.raw_pitch = pitch;
        self.raw_roll = roll;
    }

    fn step(&mut self, dt_sec: f64) -> (f64, f64, f64) {
        let dt = if dt_sec.is_finite() {
            dt_sec.clamp(0.0, 0.25)
        } else {
            0.0
        };
        self.audio_time_sec += dt;
        let (eff_yaw, eff_pitch, eff_roll) = match self.mode {
            HEAD_TRACK_OFF => (0.0, 0.0, 0.0),
            HEAD_TRACK_AIRPODS => {
                let dy = wrap_pi(self.raw_yaw - self.ref_yaw);
                let dp = self.raw_pitch - self.ref_pitch;
                let dwell = self.audio_time_sec - self.still_since_sec;
                if dt > 0.0 && dwell >= 0.6 {
                    let tau = self.recenter_sec.max(0.5);
                    let alpha = 1.0 - (-dt / tau).exp();
                    self.ref_yaw = wrap_pi(self.ref_yaw + dy * alpha);
                    self.ref_pitch += dp * alpha;
                }
                let ry = wrap_pi(self.raw_yaw - self.ref_yaw);
                let rp = (self.raw_pitch - self.ref_pitch).clamp(-1.2, 1.2) * 0.75;
                let rr = self.raw_roll.clamp(-0.8, 0.8) * 0.5;
                (ry, rp, rr)
            }
            _ => {
                let ry = wrap_pi(self.raw_yaw - self.ref_yaw);
                let rp = (self.raw_pitch - self.ref_pitch).clamp(-1.45, 1.45);
                let rr = self.raw_roll.clamp(-1.45, 1.45);
                (ry, rp, rr)
            }
        };
        self.eff_yaw = eff_yaw;
        self.eff_pitch = eff_pitch;
        self.eff_roll = eff_roll;
        (eff_yaw, eff_pitch, eff_roll)
    }

    fn reset(&mut self) {
        if self.mode == HEAD_TRACK_AIRPODS {
            self.ref_yaw = self.raw_yaw;
            self.ref_pitch = self.raw_pitch;
        }
        self.audio_time_sec = 0.0;
        self.still_since_sec = 0.0;
    }

    fn effective_pose(&self) -> [f32; 3] {
        [
            self.eff_yaw as f32,
            self.eff_pitch as f32,
            self.eff_roll as f32,
        ]
    }

    fn ref_pose(&self) -> [f32; 3] {
        [self.ref_yaw as f32, self.ref_pitch as f32, 0.0]
    }
}

enum JocBackend {
    Legacy(Box<Stream>),
    OpenJoc(Box<OpenJocEngine>),
}

pub struct JocStream {
    backend: JocBackend,
    scene_epoch: u32,
    legacy_frame_id: u64,
    legacy_delay_samples: u32,
    legacy_ht: LegacyHeadTrack,
    head_mode: u32,
    recenter_seq: u32,
    requested_pose: [f32; 3],
    walk: [f32; 3],
    focus: f32,
    height: f32,
    gain_db: f32,
    hrtf_name: String,
    hrtf_fallback: bool,
    speaker_rms: [f32; 16],
}

impl JocStream {
    fn new_legacy(
        stream: Box<Stream>,
        gain_db: f64,
        object_delay: u32,
        hrtf_name: String,
        hrtf_fallback: bool,
        head_mode: u32,
        recenter_sec: f64,
    ) -> Self {
        Self {
            backend: JocBackend::Legacy(stream),
            scene_epoch: 1,
            legacy_frame_id: 0,
            legacy_delay_samples: object_delay,
            legacy_ht: LegacyHeadTrack::new(head_mode, recenter_sec),
            head_mode,
            recenter_seq: 0,
            requested_pose: [0.0; 3],
            walk: [0.0; 3],
            focus: 0.0,
            height: 1.0,
            gain_db: if gain_db.is_finite() {
                gain_db.clamp(-60.0, 12.0) as f32
            } else {
                0.0
            },
            hrtf_name,
            hrtf_fallback,
            speaker_rms: [0.0; 16],
        }
    }

    fn new_openjoc(eng: Box<OpenJocEngine>, gain_db: f64, head_mode: u32) -> Self {
        Self {
            backend: JocBackend::OpenJoc(eng),
            scene_epoch: 1,
            legacy_frame_id: 0,
            legacy_delay_samples: 0,
            legacy_ht: LegacyHeadTrack::new(head_mode, 4.0),
            head_mode,
            recenter_seq: 0,
            requested_pose: [0.0; 3],
            walk: [0.0; 3],
            focus: 0.0,
            height: 1.0,
            gain_db: if gain_db.is_finite() {
                gain_db.clamp(-60.0, 12.0) as f32
            } else {
                0.0
            },
            hrtf_name: String::new(),
            hrtf_fallback: false,
            speaker_rms: [0.0; 16],
        }
    }
}

const BIG_STACK_BYTES: usize = 16 * 1024 * 1024;

pub const SCENE_FLOATS: usize = 15 * 3 + 16 + 3;

thread_local! {
    static LAST_ERROR: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

fn set_error(message: impl Into<String>) {
    let text = message.into();
    LAST_ERROR.with(|slot| {
        let mut buf = slot.borrow_mut();
        buf.clear();
        buf.reserve(text.len() + 1);
        for b in text.bytes() {
            buf.push(if b == 0 { b' ' } else { b });
        }
        buf.push(0);
    });
}

fn report(error: impl core::fmt::Display) -> i32 {
    set_error(error.to_string());
    -1
}

fn run_on_big_stack<T, F>(f: F) -> Result<T, String>
where
    T: Send + 'static,
    F: FnOnce() -> T + Send + 'static,
{
    let handle = std::thread::Builder::new()
        .name("joc-native-stack".into())
        .stack_size(BIG_STACK_BYTES)
        .spawn(f)
        .map_err(|e| format!("failed to spawn big-stack thread: {e}"))?;
    handle
        .join()
        .map_err(|_| "big-stack thread panicked".to_string())
}

struct SendStreamPtr(*mut Stream);
unsafe impl Send for SendStreamPtr {}

#[no_mangle]
pub extern "C" fn joc_version() -> u32 {
    4
}

#[no_mangle]
pub extern "C" fn joc_error_ptr() -> *const u8 {
    LAST_ERROR.with(|slot| {
        let buf = slot.borrow();
        if buf.is_empty() {
            b"\0".as_ptr()
        } else {
            buf.as_ptr()
        }
    })
}

#[no_mangle]
pub extern "C" fn joc_error_len() -> usize {
    LAST_ERROR.with(|slot| slot.borrow().len().saturating_sub(1))
}

#[no_mangle]
pub extern "C" fn joc_last_error_cstr() -> *const c_char {
    joc_error_ptr() as *const c_char
}

fn open_with_bytes(
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf: Option<Vec<u8>>,
    speaker_layout: String,
    hrtf_name: String,
    hrtf_fallback: bool,
    head_track_mode: u32,
    recenter_sec: f64,
) -> *mut JocStream {
    let profile = match profile {
        0 => BinauralProfile::Near,
        2 => BinauralProfile::Far,
        _ => BinauralProfile::Mid,
    };
    let stream_mode = match mode {
        1 => Mode::Binaural,
        2 => Mode::Objects16,
        _ => Mode::Speaker,
    };
    let config = StreamConfig {
        mode: stream_mode,
        speaker_layout,
        gain_db,
        object_delay_samples: object_delay,
        tail_seconds,
        binaural_profile: profile,
        hrtf,
    };

    match run_on_big_stack(move || Stream::new(config).map(Box::new).map_err(|e| e.to_string())) {
        Ok(Ok(stream)) => Box::into_raw(Box::new(JocStream::new_legacy(
            stream,
            gain_db,
            object_delay,
            hrtf_name,
            hrtf_fallback,
            head_track_mode,
            recenter_sec,
        ))),
        Ok(Err(error)) | Err(error) => {
            set_error(error);
            std::ptr::null_mut()
        }
    }
}

unsafe fn parse_layout_arg(layout: *const c_char) -> Result<String, ()> {
    if layout.is_null() {
        return Ok(String::from("2.0"));
    }
    let Ok(s) = CStr::from_ptr(layout).to_str() else {
        set_error("invalid UTF-8 in layout");
        return Err(());
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        Ok(String::from("2.0"))
    } else {
        Ok(trimmed.to_string())
    }
}

unsafe fn parse_optional_cstr(ptr: *const c_char, field: &str) -> Result<Option<String>, ()> {
    if ptr.is_null() {
        return Ok(None);
    }
    let Ok(s) = CStr::from_ptr(ptr).to_str() else {
        set_error(format!("invalid UTF-8 in {field}"));
        return Err(());
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        Ok(None)
    } else {
        Ok(Some(trimmed.to_string()))
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_open_ex(
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf: *const u8,
    hrtf_len: usize,
    layout: *const c_char,
) -> *mut JocStream {
    let Ok(speaker_layout) = parse_layout_arg(layout) else {
        return std::ptr::null_mut();
    };
    let hrtf_bytes = if hrtf.is_null() || hrtf_len == 0 {
        None
    } else {
        Some(std::slice::from_raw_parts(hrtf, hrtf_len).to_vec())
    };
    open_with_bytes(
        mode,
        gain_db,
        profile,
        object_delay,
        tail_seconds,
        hrtf_bytes,
        speaker_layout,
        String::from("memory"),
        false,
        HEAD_TRACK_FIXED,
        4.0,
    )
}

#[no_mangle]
pub unsafe extern "C" fn joc_open(
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf: *const u8,
    hrtf_len: usize,
) -> *mut JocStream {
    joc_open_ex(
        mode,
        gain_db,
        profile,
        object_delay,
        tail_seconds,
        hrtf,
        hrtf_len,
        std::ptr::null(),
    )
}

#[no_mangle]
pub unsafe extern "C" fn joc_open_file_v2(
    engine: u32,
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf_path: *const c_char,
    layout: *const c_char,
    layout_file: *const c_char,
    head_track_mode: u32,
    recenter_sec: f64,
) -> *mut JocStream {
    let Ok(speaker_layout) = parse_layout_arg(layout) else {
        return std::ptr::null_mut();
    };
    let Ok(hrtf_opt) = parse_optional_cstr(hrtf_path, "hrtf_path") else {
        return std::ptr::null_mut();
    };
    let Ok(layout_file_opt) = parse_optional_cstr(layout_file, "layout_file") else {
        return std::ptr::null_mut();
    };
    let query = hrtf_opt.as_deref().unwrap_or("");

    if should_use_openjoc(
        engine,
        mode,
        query,
        &speaker_layout,
        layout_file_opt.as_deref(),
        head_track_mode,
    ) {
        return match OpenJocEngine::new(
            mode,
            gain_db,
            query,
            &speaker_layout,
            layout_file_opt.as_deref(),
            head_track_mode,
            recenter_sec,
        ) {
            Ok(eng) => Box::into_raw(Box::new(JocStream::new_openjoc(
                Box::new(eng),
                gain_db,
                head_track_mode,
            ))),
            Err(err) => {
                set_error(err);
                std::ptr::null_mut()
            }
        };
    }

    let mut hrtf_name = String::new();
    let mut hrtf_fallback = false;
    let mut is_external_file = false;
    let hrtf_bytes = if mode == 1 {
        if !query.is_empty() && std::path::Path::new(query).is_file() {
            is_external_file = true;
            let file_label = std::path::Path::new(query)
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or(query)
                .to_string();
            match std::fs::read(query) {
                Ok(bytes) => {
                    hrtf_name = file_label;
                    Some(bytes)
                }
                Err(err) => {
                    if let Some((fb_name, fb_bytes)) = embedded_hrtf::lookup_embedded_hrtf(None) {
                        hrtf_name = format!("{fb_name} (fallback)");
                        hrtf_fallback = true;
                        is_external_file = false;
                        Some(fb_bytes.to_vec())
                    } else {
                        set_error(format!("failed to read HRTF file '{query}': {err}"));
                        return std::ptr::null_mut();
                    }
                }
            }
        } else if let Some((name, bytes)) = embedded_hrtf::lookup_embedded_hrtf(Some(query)) {
            hrtf_name = name.to_string();
            Some(bytes.to_vec())
        } else {
            let available = embedded_hrtf::embedded_hrtf_names();
            if available.is_empty() {
                set_error(format!(
                    "HRTF '{query}' not found and no embedded .jochrtf files were compiled in"
                ));
            } else {
                set_error(format!(
                    "HRTF '{query}' not found; available embedded HRTFs: {available}"
                ));
            }
            return std::ptr::null_mut();
        }
    } else {
        None
    };

    let ptr = open_with_bytes(
        mode,
        gain_db,
        profile,
        object_delay,
        tail_seconds,
        hrtf_bytes,
        speaker_layout.clone(),
        hrtf_name,
        hrtf_fallback,
        head_track_mode,
        recenter_sec,
    );
    if ptr.is_null() && mode == 1 && is_external_file {
        if let Some((fb_name, fb_bytes)) = embedded_hrtf::lookup_embedded_hrtf(None) {
            return open_with_bytes(
                mode,
                gain_db,
                profile,
                object_delay,
                tail_seconds,
                Some(fb_bytes.to_vec()),
                speaker_layout,
                format!("{fb_name} (fallback)"),
                true,
                head_track_mode,
                recenter_sec,
            );
        }
    }
    ptr
}

#[no_mangle]
pub unsafe extern "C" fn joc_open_file_ex(
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf_path: *const c_char,
    layout: *const c_char,
) -> *mut JocStream {
    joc_open_file_v2(
        ENGINE_LEGACY,
        mode,
        gain_db,
        profile,
        object_delay,
        tail_seconds,
        hrtf_path,
        layout,
        std::ptr::null(),
        HEAD_TRACK_FIXED,
        4.0,
    )
}

#[no_mangle]
pub unsafe extern "C" fn joc_open_file(
    mode: u32,
    gain_db: f64,
    profile: u32,
    object_delay: u32,
    tail_seconds: f64,
    hrtf_path: *const c_char,
) -> *mut JocStream {
    joc_open_file_ex(
        mode,
        gain_db,
        profile,
        object_delay,
        tail_seconds,
        hrtf_path,
        std::ptr::null(),
    )
}

#[no_mangle]
pub unsafe extern "C" fn joc_needs_bed_pcm(stream: *const JocStream) -> u32 {
    match stream.as_ref().map(|s| &s.backend) {
        Some(JocBackend::Legacy(_)) => 1,
        Some(JocBackend::OpenJoc(eng)) => u32::from(eng.needs_bed_pcm()),
        _ => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_engine_name_cstr(stream: *const JocStream) -> *const c_char {
    match stream.as_ref().map(|s| &s.backend) {
        Some(JocBackend::Legacy(_)) => b"legacy\0".as_ptr() as *const c_char,
        Some(JocBackend::OpenJoc(_)) => b"openjoc\0".as_ptr() as *const c_char,
        None => b"none\0".as_ptr() as *const c_char,
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_close(stream: *mut JocStream) {
    if !stream.is_null() {
        drop(Box::from_raw(stream));
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_reset(stream: *mut JocStream) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    stream.scene_epoch = stream.scene_epoch.wrapping_add(1).max(1);
    stream.legacy_frame_id = 0;
    stream.speaker_rms = [0.0; 16];
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            stream.legacy_ht.reset();
            let (ey, ep, er) = stream.legacy_ht.step(0.0);
            let ptr = SendStreamPtr(legacy.as_mut() as *mut Stream);
            let rc = match run_on_big_stack(move || {
                let ptr = ptr;
                (*ptr.0).reset();
            }) {
                Ok(()) => 0,
                Err(error) => report(error),
            };
            if rc == 0 {
                if let Some(mut controls) = legacy.controls() {
                    controls.head = head_rotation(ey, ep, er);
                    legacy.set_controls(&controls);
                }
            }
            rc
        }
        JocBackend::OpenJoc(eng) => match eng.reset() {
            Ok(()) => 0,
            Err(error) => report(error),
        },
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_push_eac3(
    stream: *mut JocStream,
    data: *const u8,
    len: usize,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if data.is_null() && len > 0 {
        return report("null eac3 buffer");
    }
    let bytes = if len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(data, len)
    };
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => match legacy.push_eac3(bytes) {
            Ok(()) => 0,
            Err(error) => report(error),
        },
        JocBackend::OpenJoc(eng) => match eng.push_eac3(bytes) {
            Ok(()) => 0,
            Err(error) => report(error),
        },
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_push_pcm(
    stream: *mut JocStream,
    pcm: *const f32,
    frames: usize,
    channels: usize,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if pcm.is_null() && frames > 0 {
        return report("null pcm buffer");
    }
    let total = frames.saturating_mul(channels);
    let samples = if total == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(pcm, total)
    };
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            if stream.legacy_ht.mode == HEAD_TRACK_AIRPODS && frames > 0 {
                let (ey, ep, er) = stream.legacy_ht.step(frames as f64 / 48_000.0);
                if let Some(mut controls) = legacy.controls() {
                    controls.head = head_rotation(ey, ep, er);
                    legacy.set_controls(&controls);
                }
            }
            match legacy.push_pcm(samples, channels) {
                Ok(()) => 0,
                Err(error) => report(error),
            }
        }
        JocBackend::OpenJoc(eng) => match eng.push_pcm(samples, channels) {
            Ok(()) => 0,
            Err(error) => report(error),
        },
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_output_channels(stream: *const JocStream) -> u32 {
    match stream.as_ref().map(|s| &s.backend) {
        Some(JocBackend::Legacy(legacy)) => legacy.info().output_channels,
        Some(JocBackend::OpenJoc(eng)) => eng.output_channels(),
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_chmap_cstr(stream: *const JocStream) -> *const c_char {
    let Some(stream) = stream.as_ref() else {
        return b"\0".as_ptr() as *const c_char;
    };
    match &stream.backend {
        JocBackend::Legacy(legacy) => {
            let bytes: &[u8] = match legacy.chmap() {
                "fl-fr" => b"fl-fr\0",
                "fl-fr-lfe" => b"fl-fr-lfe\0",
                "fl-fr-fc-lfe" => b"fl-fr-fc-lfe\0",
                "5.1" => b"5.1\0",
                "5.1(side)" => b"5.1(side)\0",
                "7.1" => b"7.1\0",
                "fl-fr-fc-lfe-bl-br-tfl-tfr" => b"fl-fr-fc-lfe-bl-br-tfl-tfr\0",
                "fl-fr-fc-lfe-bl-br-tfl-tfr-tbl-tbr" => b"fl-fr-fc-lfe-bl-br-tfl-tfr-tbl-tbr\0",
                "fl-fr-fc-lfe-bl-br-sl-sr-tfl-tfr" => b"fl-fr-fc-lfe-bl-br-sl-sr-tfl-tfr\0",
                "fl-fr-fc-lfe-bl-br-sl-sr-tfl-tfr-tbl-tbr" => {
                    b"fl-fr-fc-lfe-bl-br-sl-sr-tfl-tfr-tbl-tbr\0"
                }
                "fl-fr-fc-lfe-bl-br-sl-sr-flc-frc-tfl-tfr-tbl-tbr" => {
                    b"fl-fr-fc-lfe-bl-br-sl-sr-flc-frc-tfl-tfr-tbl-tbr\0"
                }
                "fl-fr-fc-lfe-bl-br-sl-sr-flc-frc-tfl-tfr-tsl-tsr-tbl-tbr" => {
                    b"fl-fr-fc-lfe-bl-br-sl-sr-flc-frc-tfl-tfr-tsl-tsr-tbl-tbr\0"
                }
                _ => b"\0",
            };
            bytes.as_ptr() as *const c_char
        }
        JocBackend::OpenJoc(eng) => eng.chmap_cstr(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_pull(
    stream: *mut JocStream,
    out: *mut f32,
    max_frames: usize,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if out.is_null() && max_frames > 0 {
        return report("null output buffer");
    }
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            let chs = legacy.info().output_channels as usize;
            let total = max_frames.saturating_mul(chs);
            let buffer = if total == 0 {
                &mut []
            } else {
                std::slice::from_raw_parts_mut(out, total)
            };
            match legacy.pull(buffer, max_frames) {
                Ok(count) => {
                    if count > 0 && chs > 0 {
                        let spk_n = chs.min(16);
                        let mut ch_sq = [0.0f64; 16];
                        for frame in buffer[..count * chs].chunks_exact(chs) {
                            for c in 0..spk_n {
                                let v = f64::from(frame[c]);
                                if v.is_finite() {
                                    ch_sq[c] += v * v;
                                }
                            }
                        }
                        let inv = 1.0 / (count as f64);
                        for c in 0..spk_n {
                            stream.speaker_rms[c] = (ch_sq[c] * inv).sqrt() as f32;
                        }
                        for c in spk_n..16 {
                            stream.speaker_rms[c] = 0.0;
                        }
                    }
                    count as i32
                }
                Err(error) => report(error),
            }
        }
        JocBackend::OpenJoc(eng) => {
            let chs = eng.output_channels() as usize;
            let total = max_frames.saturating_mul(chs);
            let buffer = if total == 0 {
                &mut []
            } else {
                std::slice::from_raw_parts_mut(out, total)
            };
            match eng.pull(buffer, max_frames) {
                Ok(count) => count as i32,
                Err(error) => report(error),
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_set_gain(stream: *mut JocStream, gain_db: f64) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if gain_db.is_finite() {
        stream.gain_db = gain_db.clamp(-60.0, 12.0) as f32;
    }
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            legacy.set_gain_db(gain_db);
            0
        }
        JocBackend::OpenJoc(eng) => {
            eng.set_gain_db(gain_db);
            0
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_set_head_tracking(
    stream: *mut JocStream,
    mode: u32,
    recenter_sec: f64,
    recenter_now: u32,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    stream.head_mode = mode;
    if recenter_now != 0 {
        stream.recenter_seq = stream.recenter_seq.wrapping_add(1);
    }
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            stream
                .legacy_ht
                .set_mode(mode, recenter_sec, recenter_now != 0);
            let (ey, ep, er) = stream.legacy_ht.step(0.0);
            if let Some(mut controls) = legacy.controls() {
                controls.head = head_rotation(ey, ep, er);
                legacy.set_controls(&controls);
            }
            0
        }
        JocBackend::OpenJoc(eng) => {
            eng.set_head_tracking(mode, recenter_sec, recenter_now != 0);
            0
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_set_controls(
    stream: *mut JocStream,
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
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    let finite = |value: f64| if value.is_finite() { value } else { 0.0 };
    let fyaw = finite(yaw);
    let fpitch = finite(pitch);
    let froll = finite(roll);
    let fx = finite(x);
    let fy = finite(y);
    let fz = finite(z);
    let ffocus = if focus.is_finite() {
        focus.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let fheight = if height.is_finite() {
        height.clamp(0.0, 3.0)
    } else {
        1.0
    };
    stream.requested_pose = [fyaw as f32, fpitch as f32, froll as f32];
    stream.walk = [fx as f32, fy as f32, fz as f32];
    stream.focus = ffocus as f32;
    stream.height = fheight as f32;
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            stream.legacy_ht.set_pose(fyaw, fpitch, froll);
            let (ey, ep, er) = stream.legacy_ht.step(0.0);
            if let Some(mut controls) = legacy.controls() {
                controls.head = head_rotation(ey, ep, er);
                controls.walk = [fx, fy, fz];
                controls.focus = ffocus;
                controls.height = fheight;
                if !gains.is_null() {
                    for (slot, value) in controls
                        .gains
                        .iter_mut()
                        .zip(std::slice::from_raw_parts(gains, 16))
                    {
                        *slot = f64::from(*value);
                    }
                }
                legacy.set_controls(&controls);
                return 0;
            }
            if !gains.is_null() {
                let mut obj_gains = [1.0f64; 16];
                for (slot, value) in obj_gains
                    .iter_mut()
                    .zip(std::slice::from_raw_parts(gains, 16))
                {
                    *slot = f64::from(*value);
                }
                legacy.set_object_gains(&obj_gains);
            }
            0
        }
        JocBackend::OpenJoc(eng) => {
            eng.set_full_controls(fyaw, fpitch, froll, fx, fy, fz, ffocus, fheight);
            if !gains.is_null() {
                let mut obj_gains = [1.0f64; 16];
                for (slot, value) in obj_gains
                    .iter_mut()
                    .zip(std::slice::from_raw_parts(gains, 16))
                {
                    *slot = f64::from(*value);
                }
                eng.set_object_gains(&obj_gains);
            }
            0
        }
    }
}

fn extract_legacy_scene(legacy: &mut Stream) -> Option<[f32; SCENE_FLOATS]> {
    let mut out = [0.0f32; SCENE_FLOATS];
    if let (Some(scene), Some(controls)) = (legacy.take_scene(), legacy.controls()) {
        for (index, position) in scene.positions.iter().enumerate() {
            for axis in 0..3 {
                out[index * 3 + axis] = position[axis] as f32;
            }
        }
        for (index, level) in scene.levels.iter().enumerate() {
            out[45 + index] = *level as f32;
        }
        for axis in 0..3 {
            out[61 + axis] = controls.walk[axis] as f32;
        }
        return Some(out);
    }
    if let Some((positions, levels)) = legacy.take_speaker_scene() {
        for (index, position) in positions.iter().enumerate() {
            for axis in 0..3 {
                out[index * 3 + axis] = position[axis] as f32;
            }
        }
        for (index, level) in levels.iter().enumerate() {
            out[45 + index] = *level as f32;
        }
        return Some(out);
    }
    None
}

#[no_mangle]
pub unsafe extern "C" fn joc_scene(stream: *mut JocStream, out: *mut f32) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if out.is_null() {
        return report("null scene buffer");
    }
    let out = std::slice::from_raw_parts_mut(out, SCENE_FLOATS);
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            if let Some(scene) = extract_legacy_scene(legacy) {
                out.copy_from_slice(&scene);
                1
            } else {
                0
            }
        }
        JocBackend::OpenJoc(eng) => eng.take_scene(out),
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_pack_scene(
    stream: *mut JocStream,
    pts: f64,
    profile: u32,
    binaural: u32,
    control_seq: u32,
    out_buf: *mut u8,
    out_cap: usize,
    out_meta: *mut JocSceneMeta,
) -> i32 {
    let Some(stream) = stream.as_mut() else {
        return report("null stream");
    };
    if out_buf.is_null() || out_cap < JOC_SCENE_V1_EXT_BYTES {
        return report("scene output buffer too small");
    }
    let dst = std::slice::from_raw_parts_mut(out_buf, out_cap);
    match &mut stream.backend {
        JocBackend::Legacy(legacy) => {
            let Some(scene) = extract_legacy_scene(legacy) else {
                return 0;
            };
            stream.legacy_frame_id = stream.legacy_frame_id.saturating_add(1);
            let info = legacy.info();
            let confirmed = info.frames_out > 0
                && info.oamd_payloads > 0
                && info.frames_in > info.missing_joc_frames;
            let eff_pose = stream.legacy_ht.effective_pose();
            let ref_pose = stream.legacy_ht.ref_pose();
            let buffered = legacy.buffered_frames() as u32;
            let non_finite = info.non_finite.min(u64::from(u32::MAX)) as u32;
            let spk_count = info.output_channels.min(16);
            let ext = SceneExtPayload {
                frame_id: stream.legacy_frame_id,
                scene_epoch: stream.scene_epoch,
                control_seq,
                presentation_id: -1,
                substream_id: 0,
                sequence: info.frames_out as u32,
                source_object_count: 15,
                visible_object_count: 15,
                delay_samples: stream.legacy_delay_samples,
                buffered_samples: buffered,
                sample_rate: 48_000,
                block_samples: 1536,
                non_finite_samples: non_finite,
                dropped_or_concealed: info.missing_joc_frames as u32,
                head_mode: stream.head_mode,
                recenter_seq: stream.recenter_seq,
                hrtf_sample_rate: if binaural != 0 { 48_000 } else { 0 },
                hrtf_taps: 0,
                speaker_count: spk_count,
                effective_pose: eff_pose,
                requested_pose: stream.requested_pose,
                ref_pose,
                focus: stream.focus,
                height: stream.height,
                gain_db: stream.gain_db,
                speaker_rms: stream.speaker_rms,
                hrtf_name: &stream.hrtf_name,
            };
            let mut flags = if binaural != 0 {
                JOC_SCENE_FLAG_BINAURAL
            } else {
                0
            };
            if confirmed {
                flags |= JOC_SCENE_FLAG_CONFIRMED;
            }
            if stream.hrtf_fallback {
                flags |= JOC_SCENE_FLAG_HRTF_FALLBACK;
            }
            let Some(written) = pack_scene_v1_ext(dst, flags, profile, pts, &scene, &ext) else {
                return report("scene pack failed");
            };
            if !out_meta.is_null() {
                *out_meta = JocSceneMeta {
                    frame_id: ext.frame_id,
                    scene_epoch: ext.scene_epoch,
                    confirmed: u32::from(confirmed),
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
        JocBackend::OpenJoc(eng) => {
            let Some(snap) = eng.take_scene_snapshot() else {
                return 0;
            };
            let mut scene = [0.0f32; SCENE_FLOATS];
            for i in 0..15 {
                scene[i * 3] = snap.positions[i][0];
                scene[i * 3 + 1] = snap.positions[i][1];
                scene[i * 3 + 2] = snap.positions[i][2];
            }
            scene[45..61].copy_from_slice(&snap.levels);
            scene[61..64].copy_from_slice(&snap.walk);
            let ext = SceneExtPayload {
                frame_id: snap.frame_id,
                scene_epoch: stream.scene_epoch,
                control_seq,
                presentation_id: -1,
                substream_id: 0,
                sequence: snap.frame_id as u32,
                source_object_count: snap.source_object_count,
                visible_object_count: snap.object_count,
                delay_samples: snap.delay_samples,
                buffered_samples: snap.buffered_samples,
                sample_rate: snap.sample_rate,
                block_samples: snap.block_samples,
                non_finite_samples: snap.non_finite_samples,
                dropped_or_concealed: 0,
                head_mode: snap.head_mode,
                recenter_seq: snap.recenter_seq,
                hrtf_sample_rate: snap.hrtf_sample_rate,
                hrtf_taps: snap.hrtf_taps,
                speaker_count: snap.speaker_count,
                effective_pose: snap.effective_pose,
                requested_pose: snap.requested_pose,
                ref_pose: snap.ref_pose,
                focus: snap.focus,
                height: snap.height,
                gain_db: snap.gain_db,
                speaker_rms: snap.speaker_rms,
                hrtf_name: &snap.hrtf_name,
            };
            let mut flags = if binaural != 0 {
                JOC_SCENE_FLAG_BINAURAL
            } else {
                0
            };
            if snap.confirmed {
                flags |= JOC_SCENE_FLAG_CONFIRMED;
            }
            if snap.hrtf_fallback {
                flags |= JOC_SCENE_FLAG_HRTF_FALLBACK;
            }
            let Some(written) = pack_scene_v1_ext(dst, flags, profile, pts, &scene, &ext) else {
                return report("scene pack failed");
            };
            if !out_meta.is_null() {
                *out_meta = JocSceneMeta {
                    frame_id: ext.frame_id,
                    scene_epoch: ext.scene_epoch,
                    confirmed: u32::from(snap.confirmed),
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
                    hrtf_fallback: u32::from(snap.hrtf_fallback),
                    speaker_count: ext.speaker_count,
                };
            }
            written as i32
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_pack_reset_scene(
    stream: *mut JocStream,
    pts: f64,
    profile: u32,
    binaural: u32,
    control_seq: u32,
    out_buf: *mut u8,
    out_cap: usize,
    out_meta: *mut JocSceneMeta,
) -> i32 {
    let Some(stream) = stream.as_ref() else {
        return report("null stream");
    };
    if out_buf.is_null() || out_cap < JOC_SCENE_V1_EXT_BYTES {
        return report("scene output buffer too small");
    }
    let dst = std::slice::from_raw_parts_mut(out_buf, out_cap);
    let scene = [0.0f32; SCENE_FLOATS];
    let mut flags = JOC_SCENE_FLAG_RESET
        | if binaural != 0 {
            JOC_SCENE_FLAG_BINAURAL
        } else {
            0
        };
    let (ext, hrtf_fallback, hrtf_name_owned) = match &stream.backend {
        JocBackend::Legacy(legacy) => {
            let spk_count = legacy.info().output_channels.min(16);
            let ext = SceneExtPayload {
                frame_id: 0,
                scene_epoch: stream.scene_epoch,
                control_seq,
                presentation_id: -1,
                substream_id: 0,
                sequence: 0,
                source_object_count: 0,
                visible_object_count: 0,
                delay_samples: stream.legacy_delay_samples,
                buffered_samples: 0,
                sample_rate: 48_000,
                block_samples: 1536,
                non_finite_samples: 0,
                dropped_or_concealed: 0,
                head_mode: stream.head_mode,
                recenter_seq: stream.recenter_seq,
                hrtf_sample_rate: if binaural != 0 { 48_000 } else { 0 },
                hrtf_taps: 0,
                speaker_count: spk_count,
                effective_pose: stream.legacy_ht.effective_pose(),
                requested_pose: stream.requested_pose,
                ref_pose: stream.legacy_ht.ref_pose(),
                focus: stream.focus,
                height: stream.height,
                gain_db: stream.gain_db,
                speaker_rms: [0.0; 16],
                hrtf_name: "",
            };
            (ext, stream.hrtf_fallback, stream.hrtf_name.clone())
        }
        JocBackend::OpenJoc(eng) => {
            let snap = eng.current_state_snapshot();
            let ext = SceneExtPayload {
                frame_id: 0,
                scene_epoch: stream.scene_epoch,
                control_seq,
                presentation_id: -1,
                substream_id: 0,
                sequence: 0,
                source_object_count: 0,
                visible_object_count: 0,
                delay_samples: snap.delay_samples,
                buffered_samples: 0,
                sample_rate: snap.sample_rate,
                block_samples: snap.block_samples,
                non_finite_samples: 0,
                dropped_or_concealed: 0,
                head_mode: snap.head_mode,
                recenter_seq: snap.recenter_seq,
                hrtf_sample_rate: snap.hrtf_sample_rate,
                hrtf_taps: snap.hrtf_taps,
                speaker_count: snap.speaker_count,
                effective_pose: snap.effective_pose,
                requested_pose: snap.requested_pose,
                ref_pose: snap.ref_pose,
                focus: snap.focus,
                height: snap.height,
                gain_db: snap.gain_db,
                speaker_rms: [0.0; 16],
                hrtf_name: "",
            };
            (ext, snap.hrtf_fallback, snap.hrtf_name)
        }
    };
    if hrtf_fallback {
        flags |= JOC_SCENE_FLAG_HRTF_FALLBACK;
    }
    let ext = SceneExtPayload {
        hrtf_name: &hrtf_name_owned,
        ..ext
    };
    let Some(written) = pack_scene_v1_ext(dst, flags, profile, pts, &scene, &ext) else {
        return report("scene pack failed");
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
            block_samples: ext.block_samples,
            non_finite_samples: 0,
            dropped_or_concealed: 0,
            hrtf_fallback: u32::from(hrtf_fallback),
            speaker_count: ext.speaker_count,
        };
    }
    written as i32
}

#[no_mangle]
pub unsafe extern "C" fn joc_flush_pending(stream: *mut JocStream) -> i32 {
    match stream.as_mut().map(|s| &mut s.backend) {
        Some(JocBackend::Legacy(legacy)) => match legacy.flush_pending() {
            Ok(()) => 0,
            Err(error) => report(error),
        },
        Some(JocBackend::OpenJoc(eng)) => match eng.flush_pending() {
            Ok(()) => 0,
            Err(error) => report(error),
        },
        None => report("null stream"),
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_buffered(stream: *mut JocStream) -> i32 {
    match stream.as_ref().map(|s| &s.backend) {
        Some(JocBackend::Legacy(legacy)) => legacy.buffered_frames() as i32,
        Some(JocBackend::OpenJoc(eng)) => eng.buffered_frames() as i32,
        None => 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_flush(stream: *mut JocStream) -> i32 {
    match stream.as_mut().map(|s| &mut s.backend) {
        Some(JocBackend::Legacy(legacy)) => match legacy.flush() {
            Ok(()) => 0,
            Err(error) => report(error),
        },
        Some(JocBackend::OpenJoc(eng)) => match eng.flush() {
            Ok(()) => 0,
            Err(error) => report(error),
        },
        None => report("null stream"),
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct JocStatus {
    pub frames_in: u64,
    pub frames_out: u64,
    pub samples_in: u64,
    pub samples_out: u64,
    pub output_channels: u32,
    pub missing_joc_frames: u32,
    pub objects_clamped_frames: u32,
    pub chanmap_pair_mismatch_frames: u32,
    pub bed_mask_mismatch_frames: u32,
    pub oamd_payloads: u32,
    pub peak: f64,
    pub over_unity: u64,
    pub non_finite: u64,
    pub ended: u32,
    pub buffered_frames: u32,
    pub tail_capacity: u32,
}

fn status_of(info: StreamInfo) -> JocStatus {
    JocStatus {
        frames_in: info.frames_in,
        frames_out: info.frames_out,
        samples_in: info.samples_in,
        samples_out: info.samples_out,
        output_channels: info.output_channels,
        missing_joc_frames: info.missing_joc_frames as u32,
        objects_clamped_frames: info.objects_clamped_frames as u32,
        chanmap_pair_mismatch_frames: info.chanmap_pair_mismatch_frames as u32,
        bed_mask_mismatch_frames: info.bed_mask_mismatch_frames as u32,
        oamd_payloads: info.oamd_payloads as u32,
        peak: info.peak,
        over_unity: info.over_unity,
        non_finite: info.non_finite,
        ended: u32::from(info.ended),
        buffered_frames: 0,
        tail_capacity: 0,
    }
}

#[no_mangle]
pub unsafe extern "C" fn joc_status(stream: *mut JocStream, out: *mut JocStatus) -> i32 {
    let Some(stream) = stream.as_ref() else {
        return report("null stream");
    };
    let Some(out) = out.as_mut() else {
        return report("null status");
    };
    match &stream.backend {
        JocBackend::Legacy(legacy) => {
            let mut status = status_of(legacy.info());
            status.buffered_frames = legacy.buffered_frames() as u32;
            status.tail_capacity = legacy.tail_capacity();
            *out = status;
            0
        }
        JocBackend::OpenJoc(eng) => {
            *out = eng.status();
            0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_ext<'a>() -> SceneExtPayload<'a> {
        SceneExtPayload {
            frame_id: 42,
            scene_epoch: 3,
            control_seq: 99,
            presentation_id: 1,
            substream_id: 2,
            sequence: 77,
            source_object_count: 20,
            visible_object_count: 20,
            delay_samples: 960,
            buffered_samples: 512,
            sample_rate: 48_000,
            block_samples: 1920,
            non_finite_samples: 0,
            dropped_or_concealed: 1,
            head_mode: 2,
            recenter_seq: 5,
            hrtf_sample_rate: 48_000,
            hrtf_taps: 256,
            speaker_count: 12,
            effective_pose: [0.25, -0.1, 0.05],
            requested_pose: [0.5, -0.1, 0.05],
            ref_pose: [0.25, 0.0, 0.0],
            focus: 0.4,
            height: 1.5,
            gain_db: -3.0,
            speaker_rms: [
                0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ],
            hrtf_name: "HRIR_SONICOM_48000.sofa",
        }
    }

    #[test]
    fn pack_v1_ext_layout_and_nan_sanitization() {
        let mut buf = [0u8; JOC_SCENE_V1_EXT_BYTES];
        let mut scene = [0.0f32; SCENE_FLOATS];
        scene[0] = f32::NAN;
        scene[45] = 0.75;
        let ext = sample_ext();
        let written = pack_scene_v1_ext(
            &mut buf,
            JOC_SCENE_FLAG_BINAURAL | JOC_SCENE_FLAG_CONFIRMED,
            1,
            f64::NAN,
            &scene,
            &ext,
        )
        .unwrap();
        assert_eq!(written, 512);
        assert_eq!(u32::from_le_bytes(buf[0..4].try_into().unwrap()), JOC_SCENE_MAGIC);
        assert_eq!(u32::from_le_bytes(buf[4..8].try_into().unwrap()), 1);
        assert_eq!(
            u32::from_le_bytes(buf[8..12].try_into().unwrap()),
            JOC_SCENE_FLAG_BINAURAL | JOC_SCENE_FLAG_CONFIRMED | JOC_SCENE_FLAG_HAS_EXT
        );
        assert_eq!(f64::from_le_bytes(buf[16..24].try_into().unwrap()), 0.0);
        assert_eq!(f32::from_le_bytes(buf[24..28].try_into().unwrap()), 0.0);
        assert_eq!(
            f32::from_le_bytes(buf[24 + 45 * 4..24 + 46 * 4].try_into().unwrap()),
            0.75
        );
        let e = &buf[JOC_SCENE_V1_BASE_BYTES..];
        assert_eq!(u32::from_le_bytes(e[0..4].try_into().unwrap()), JOC_EXT_MAGIC);
        assert_eq!(u16::from_le_bytes(e[4..6].try_into().unwrap()), JOC_EXT_VERSION);
        assert_eq!(u16::from_le_bytes(e[6..8].try_into().unwrap()), JOC_EXT_BYTES as u16);
        assert_eq!(u64::from_le_bytes(e[8..16].try_into().unwrap()), 42);
        assert_eq!(u32::from_le_bytes(e[16..20].try_into().unwrap()), 3);
        assert_eq!(u32::from_le_bytes(e[20..24].try_into().unwrap()), 99);
        assert_eq!(f32::from_le_bytes(e[112..116].try_into().unwrap()), 0.25);
        assert_eq!(f32::from_le_bytes(e[136..140].try_into().unwrap()), 0.1);
        assert!(e[200..232].starts_with(b"HRIR_SONICOM_48000.sofa"));
    }

    #[test]
    fn pack_v2_ext_layout_and_reset_flag() {
        let mut buf = [0u8; JOC_SCENE_V2_EXT_BYTES];
        let scene = [0.0f32; 128];
        let ext = sample_ext();
        let written = pack_scene_v2_ext(
            &mut buf,
            JOC_SCENE_FLAG_RESET | JOC_SCENE_FLAG_HRTF_FALLBACK,
            2,
            12.5,
            20,
            &scene,
            &ext,
        )
        .unwrap();
        assert_eq!(written, 776);
        assert_eq!(u32::from_le_bytes(buf[4..8].try_into().unwrap()), 2);
        assert_eq!(
            u32::from_le_bytes(buf[8..12].try_into().unwrap()),
            JOC_SCENE_FLAG_RESET | JOC_SCENE_FLAG_HRTF_FALLBACK | JOC_SCENE_FLAG_HAS_EXT
        );
        assert_eq!(u32::from_le_bytes(buf[24..28].try_into().unwrap()), 20);
        let e = &buf[JOC_SCENE_V2_BASE_BYTES..];
        assert_eq!(u32::from_le_bytes(e[0..4].try_into().unwrap()), JOC_EXT_MAGIC);
        assert_eq!(u32::from_le_bytes(e[44..48].try_into().unwrap()), 960);
    }
}