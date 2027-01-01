use std::f64::consts::FRAC_1_SQRT_2;
use std::ffi::CString;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use joc_core::sofa_binaural::{head_rotation, source_offset};
use joc_core::speaker::SpeakerLayout as CoreSpeakerLayout;
use joc_core::stream::{
    BinauralProfile, Mode as CoreMode, Stream as CoreStream, StreamConfig as CoreStreamConfig,
};
use openjoc_api::admission::{
    inspect_complete_access_unit, AdmissionPolicy, JocClassification,
};
use openjoc_api::{
    BinauralConfig, BinauralLfePolicy, BuiltinHrtf, DialnormMode, DownmixPolicy, DrcPolicy,
    ListenerOrientation, ListenerOrientationPreparer, OpenJocConfig, OpenJocPacket,
    OpenJocPcmFrame, OpenJocSession, PreparedBinauralUpdate, RenderMode, ValidationProfile,
};
use openjoc_render::{
    BinauralSourceBlock, DynamicBinauralRenderer, DynamicBinauralSource, SampleDelay, SourceId,
    DEFAULT_DYNAMIC_BINAURAL_TRANSITION_SAMPLES, MAX_DYNAMIC_BINAURAL_BLOCK_SAMPLES,
};
use openjoc_scene::{SpeakerGeometry, SpeakerLayout};

use crate::JocStatus;

pub const ENGINE_LEGACY: u32 = 1;
pub const ENGINE_OPENJOC: u32 = 2;

pub const MODE_BINAURAL: u32 = 1;
pub const MODE_OBJECTS16: u32 = 2;

pub const HEAD_TRACK_OFF: u32 = 0;
pub const HEAD_TRACK_FIXED: u32 = 1;
pub const HEAD_TRACK_AIRPODS: u32 = 2;

const MIN_HRIR_UPDATE_INTERVAL_SEC: f64 = 0.025;
const MIN_HRIR_ANGLE_RAD: f64 = 0.015;
const PROFILE_LOG_INTERVAL_FRAMES: u64 = 64;

struct WorkerShared {
    shutdown: bool,
    epoch: u64,
    next_seq: u64,
    requested: Option<(ListenerOrientation, u64, u64)>,
    ready: Option<PreparedBinauralUpdate>,
}

struct OrientationWorker {
    shared: Arc<(Mutex<WorkerShared>, Condvar)>,
    ready_flag: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl OrientationWorker {
    fn new(preparer: ListenerOrientationPreparer, initial_epoch: u64) -> Self {
        let shared = Arc::new((
            Mutex::new(WorkerShared {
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
            .name("openjoc-hrir-prep".into())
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

impl Drop for OrientationWorker {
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

struct HeadTrackState {
    mode: u32,
    recenter_sec: f64,
    recenter_seq: u32,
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
    last_request_sec: f64,
    last_sent_yaw: f64,
    last_sent_pitch: f64,
    last_sent_roll: f64,
    force_send: bool,
    pose_dirty: bool,
}

impl HeadTrackState {
    fn new(mode: u32, recenter_sec: f64) -> Self {
        Self {
            mode,
            recenter_sec: recenter_sec.clamp(0.5, 30.0),
            recenter_seq: 0,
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
            last_request_sec: -1.0,
            last_sent_yaw: 0.0,
            last_sent_pitch: 0.0,
            last_sent_roll: 0.0,
            force_send: false,
            pose_dirty: false,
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
            self.recenter_seq = self.recenter_seq.wrapping_add(1);
        } else if prev_mode == HEAD_TRACK_AIRPODS && mode == HEAD_TRACK_FIXED {
            self.ref_yaw = 0.0;
            self.ref_pitch = 0.0;
        }
        if self.mode == HEAD_TRACK_OFF {
            self.eff_yaw = 0.0;
            self.eff_pitch = 0.0;
            self.eff_roll = 0.0;
        }
        self.force_send = true;
    }

    fn set_pose(&mut self, yaw: f64, pitch: f64, roll: f64) {
        if (yaw - self.raw_yaw).abs() <= 1e-6
            && (pitch - self.raw_pitch).abs() <= 1e-6
            && (roll - self.raw_roll).abs() <= 1e-6
        {
            return;
        }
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
        self.pose_dirty = true;
    }

    fn step_and_orientation(&mut self, dt_sec: f64) -> Option<ListenerOrientation> {
        let dt = if dt_sec.is_finite() {
            dt_sec.clamp(0.0, 0.25)
        } else {
            0.0
        };
        self.audio_time_sec += dt;

        if self.mode == HEAD_TRACK_OFF {
            self.eff_yaw = 0.0;
            self.eff_pitch = 0.0;
            self.eff_roll = 0.0;
            if !self.force_send
                && self.last_sent_yaw.abs() <= 1e-6
                && self.last_sent_pitch.abs() <= 1e-6
                && self.last_sent_roll.abs() <= 1e-6
            {
                self.pose_dirty = false;
                return None;
            }
            self.force_send = false;
            self.pose_dirty = false;
            self.last_request_sec = self.audio_time_sec;
            self.last_sent_yaw = 0.0;
            self.last_sent_pitch = 0.0;
            self.last_sent_roll = 0.0;
            return Some(ListenerOrientation::IDENTITY);
        }

        if self.mode != HEAD_TRACK_AIRPODS && !self.force_send && !self.pose_dirty {
            return None;
        }

        if self.mode == HEAD_TRACK_AIRPODS && !self.force_send && !self.pose_dirty {
            let dy = wrap_pi(self.raw_yaw - self.ref_yaw).abs();
            let dp = (self.raw_pitch - self.ref_pitch).abs();
            let rr = self.raw_roll.clamp(-0.8, 0.8) * 0.5;
            if dy < 1e-4
                && dp < 1e-4
                && self.last_sent_yaw.abs() < 1e-4
                && self.last_sent_pitch.abs() < 1e-4
                && (rr - self.last_sent_roll).abs() < 1e-4
            {
                return None;
            }
        }

        let (eff_yaw, eff_pitch, eff_roll) = match self.mode {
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

        let delta = wrap_pi(eff_yaw - self.last_sent_yaw)
            .abs()
            .max((eff_pitch - self.last_sent_pitch).abs())
            .max((eff_roll - self.last_sent_roll).abs());
        if !self.force_send {
            if delta < MIN_HRIR_ANGLE_RAD {
                self.pose_dirty = false;
                return None;
            }
            if self.audio_time_sec - self.last_request_sec < MIN_HRIR_UPDATE_INTERVAL_SEC {
                return None;
            }
        }
        self.force_send = false;
        self.pose_dirty = false;
        self.last_request_sec = self.audio_time_sec;
        self.last_sent_yaw = eff_yaw;
        self.last_sent_pitch = eff_pitch;
        self.last_sent_roll = eff_roll;
        euler_to_orientation(eff_yaw, eff_pitch, eff_roll)
    }

    fn reset(&mut self) {
        if self.mode == HEAD_TRACK_AIRPODS {
            self.ref_yaw = self.raw_yaw;
            self.ref_pitch = self.raw_pitch;
        }
        self.eff_yaw = 0.0;
        self.eff_pitch = 0.0;
        self.eff_roll = 0.0;
        self.audio_time_sec = 0.0;
        self.still_since_sec = 0.0;
        self.last_request_sec = -1.0;
        self.last_sent_yaw = 0.0;
        self.last_sent_pitch = 0.0;
        self.last_sent_roll = 0.0;
        self.force_send = self.mode != HEAD_TRACK_OFF;
        self.pose_dirty = false;
    }

    fn state_snapshot(&self) -> (u32, u32, [f32; 3], [f32; 3], [f32; 3]) {
        (
            self.mode,
            self.recenter_seq,
            [self.eff_yaw as f32, self.eff_pitch as f32, self.eff_roll as f32],
            [self.raw_yaw as f32, self.raw_pitch as f32, self.raw_roll as f32],
            [self.ref_yaw as f32, self.ref_pitch as f32, 0.0],
        )
    }
}

struct StageProfiler {
    enabled: bool,
    frames: u64,
    audio_samples: u64,
    sample_rate: u32,
    eac3_decode: Duration,
    joc_recon: Duration,
    bridge_ctrl: Duration,
    spatial_render: Duration,
    binaural_render: Duration,
    pcm_conv: Duration,
    hrir_requests: u64,
    hrir_applied: u64,
}

impl StageProfiler {
    fn from_env() -> Self {
        let enabled = std::env::var("OPENJOC_PROFILE")
            .is_ok_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));
        Self {
            enabled,
            frames: 0,
            audio_samples: 0,
            sample_rate: 48_000,
            eac3_decode: Duration::ZERO,
            joc_recon: Duration::ZERO,
            bridge_ctrl: Duration::ZERO,
            spatial_render: Duration::ZERO,
            binaural_render: Duration::ZERO,
            pcm_conv: Duration::ZERO,
            hrir_requests: 0,
            hrir_applied: 0,
        }
    }

    fn reset(&mut self) {
        self.frames = 0;
        self.audio_samples = 0;
        self.eac3_decode = Duration::ZERO;
        self.joc_recon = Duration::ZERO;
        self.bridge_ctrl = Duration::ZERO;
        self.spatial_render = Duration::ZERO;
        self.binaural_render = Duration::ZERO;
        self.pcm_conv = Duration::ZERO;
        self.hrir_requests = 0;
        self.hrir_applied = 0;
    }

    fn record_push(&mut self, session: &mut OpenJocSession) {
        if !self.enabled {
            return;
        }
        if let Some(d) = session.take_decode_stage_timing() {
            self.eac3_decode += d.eac3_decode;
            self.joc_recon += d.joc_reconstruction;
            self.audio_samples += u64::from(d.input_sample_count);
            if d.sample_rate > 0 {
                self.sample_rate = d.sample_rate;
            }
        }
        if let Some(r) = session.take_render_stage_timing() {
            self.bridge_ctrl += r.bridge_control_assembly;
            self.spatial_render += r.spatial_bridge_render;
            self.binaural_render += r.binaural_render;
            self.pcm_conv += r.pcm_conversion;
        }
        self.frames += 1;
        if self.frames >= PROFILE_LOG_INTERVAL_FRAMES && self.audio_samples > 0 {
            let audio_sec = self.audio_samples as f64 / f64::from(self.sample_rate.max(1));
            let pct = |d: Duration| (d.as_secs_f64() / audio_sec) * 100.0;
            let total = self.eac3_decode
                + self.joc_recon
                + self.bridge_ctrl
                + self.spatial_render
                + self.binaural_render
                + self.pcm_conv;
            eprintln!(
                "[openjoc-profile] frames={} audio={:.2}s | cpu_sum={:.1}% (eac3={:.1}% joc={:.1}% ctrl={:.1}% spk={:.1}% bin={:.1}% pcm={:.1}%) | hrir_req={} hrir_applied={}",
                self.frames,
                audio_sec,
                pct(total),
                pct(self.eac3_decode),
                pct(self.joc_recon),
                pct(self.bridge_ctrl),
                pct(self.spatial_render),
                pct(self.binaural_render),
                pct(self.pcm_conv),
                self.hrir_requests,
                self.hrir_applied,
            );
            self.reset();
        }
    }

    }

fn wrap_pi(mut a: f64) -> f64 {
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

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

fn map_label_to_mpv(label: &str) -> Option<&'static str> {
    match label.to_ascii_lowercase().as_str() {
        "fl" | "l" => Some("fl"),
        "fr" | "r" => Some("fr"),
        "fc" | "c" => Some("fc"),
        "lfe" | "lfe1" => Some("lfe"),
        "lfe2" => Some("lfe2"),
        "bl" | "lb" => Some("bl"),
        "br" | "rb" => Some("br"),
        "flc" => Some("flc"),
        "frc" => Some("frc"),
        "bc" => Some("bc"),
        "ls" | "sl" | "sil" => Some("sl"),
        "rs" | "sr" | "sir" => Some("sr"),
        "tc" | "tpc" => Some("tc"),
        "tfl" | "ltf" | "tpfl" => Some("tfl"),
        "tfc" | "tpfc" => Some("tfc"),
        "tfr" | "rtf" | "tpfr" => Some("tfr"),
        "tbl" | "ltr" | "tpbl" => Some("tbl"),
        "tbc" | "tpbc" => Some("tbc"),
        "tbr" | "rtr" | "tpbr" => Some("tbr"),
        "tsl" | "ltm" | "tpsil" => Some("tsl"),
        "tsr" | "rtm" | "tpsir" => Some("tsr"),
        "wl" | "lw" => Some("wl"),
        "wr" | "rw" => Some("wr"),
        "bfc" | "btfc" => Some("bfc"),
        "bfl" | "btfl" => Some("bfl"),
        "bfr" | "btfr" => Some("bfr"),
        _ => None,
    }
}

fn build_mpv_chmap(render_mode: RenderMode, labels: &[String]) -> CString {
    if render_mode == RenderMode::Binaural || render_mode == RenderMode::Stereo {
        return CString::new("fl-fr").unwrap_or_default();
    }
    let mut mapped = Vec::with_capacity(labels.len());
    for label in labels {
        let Some(mpv_sp) = map_label_to_mpv(label) else {
            return CString::new("").unwrap_or_default();
        };
        if mapped.contains(&mpv_sp) {
            return CString::new("").unwrap_or_default();
        }
        mapped.push(mpv_sp);
    }
    CString::new(mapped.join("-")).unwrap_or_default()
}

fn load_custom_layout_json(path: &str) -> Result<SpeakerLayout, String> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("failed to read layout file '{path}': {e}"))?;
    let val: serde_json::Value =
        serde_json::from_str(&text).map_err(|e| format!("invalid JSON in '{path}': {e}"))?;
    let name = val
        .get("name")
        .and_then(|v| v.as_str())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or("custom");
    let arr = val
        .get("speakers")
        .or_else(|| val.get("channels"))
        .and_then(|v| v.as_array())
        .ok_or_else(|| format!("layout JSON '{path}' missing 'speakers' array"))?;
    if arr.is_empty() || arr.len() > 64 {
        return Err(format!(
            "layout JSON '{path}' speaker count {} out of range 1..=64",
            arr.len()
        ));
    }
    let mut speakers = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let label = item
            .get("label")
            .or_else(|| item.get("name"))
            .or_else(|| item.get("id"))
            .and_then(|v| v.as_str())
            .map(str::to_string)
            .unwrap_or_else(|| format!("CH{}", idx + 1));
        let az = item
            .get("azimuth_deg")
            .or_else(|| item.get("azimuth"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let el = item
            .get("elevation_deg")
            .or_else(|| item.get("elevation"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let is_lfe = item.get("lfe").and_then(|v| v.as_bool()).unwrap_or(false)
            || item
                .get("role")
                .and_then(|v| v.as_str())
                .is_some_and(|r| r.eq_ignore_ascii_case("lfe"));
        let geom = if is_lfe {
            SpeakerGeometry::lfe(&label, az, el)
        } else {
            SpeakerGeometry::full_range(&label, az, el)
        };
        speakers.push(geom);
    }
    SpeakerLayout::custom(name, speakers)
        .map_err(|e| format!("invalid custom layout '{path}': {e}"))
}

pub fn should_use_openjoc(
    engine: u32,
    mode: u32,
    hrtf_query: &str,
    layout: &str,
    layout_file: Option<&str>,
    head_track_mode: u32,
) -> bool {
    match engine {
        ENGINE_LEGACY => false,
        ENGINE_OPENJOC => true,
        _ => {
            if mode == MODE_OBJECTS16 {
                return false;
            }
            if layout_file.is_some_and(|p| !p.trim().is_empty()) {
                return true;
            }
            if head_track_mode == HEAD_TRACK_AIRPODS && mode == MODE_BINAURAL {
                return true;
            }
            let lower_hrtf = hrtf_query.trim().to_ascii_lowercase();
            if lower_hrtf.ends_with(".sofa")
                || matches!(lower_hrtf.as_str(), "d1" | "ku100" | "kemar")
            {
                return true;
            }
            let lower_layout = layout.trim().to_ascii_lowercase();
            if lower_layout.ends_with(".json")
                || matches!(lower_layout.as_str(), "22.2" | "7.1.6" | "9.1" | "9.1.2")
            {
                return true;
            }
            false
        }
    }
}

pub struct OpenJocSceneSnapshot {
    pub frame_id: u64,
    pub positions: [[f32; 3]; 15],
    pub levels: [f32; 16],
    pub walk: [f32; 3],
    pub object_count: u32,
    pub source_object_count: u32,
    pub confirmed: bool,
    pub delay_samples: u32,
    pub buffered_samples: u32,
    pub sample_rate: u32,
    pub block_samples: u32,
    pub non_finite_samples: u32,
    pub head_mode: u32,
    pub recenter_seq: u32,
    pub effective_pose: [f32; 3],
    pub requested_pose: [f32; 3],
    pub ref_pose: [f32; 3],
    pub focus: f32,
    pub height: f32,
    pub gain_db: f32,
    pub hrtf_sample_rate: u32,
    pub hrtf_taps: u32,
    pub hrtf_fallback: bool,
    pub hrtf_name: String,
    pub speaker_count: u32,
    pub speaker_rms: [f32; 16],
}

fn make_base_openjoc_config() -> OpenJocConfig {
    OpenJocConfig {
        downmix: DownmixPolicy::Auto,
        drc: DrcPolicy::Disabled,
        dialnorm: DialnormMode::Analog,
        validation_profile: ValidationProfile::Auto,
        ..OpenJocConfig::default()
    }
}

fn open_binaural_session(
    vlayout: &str,
    bcfg: BinauralConfig,
    is_dynamic_binaural: bool,
) -> Result<OpenJocSession, String> {
    let mut config = make_base_openjoc_config();
    config.render_mode = RenderMode::Binaural;
    config.speaker_layout = vlayout.to_string();
    config.binaural = Some(bcfg);
    if is_dynamic_binaural {
        OpenJocSession::new_with_listener_orientation(config).map_err(|e| e.to_string())
    } else {
        OpenJocSession::new(config).map_err(|e| e.to_string())
    }
}

const FAST_STACK_BYTES: usize = 16 * 1024 * 1024;

fn run_on_big_stack<T, F>(f: F) -> Result<T, String>
where
    T: Send + 'static,
    F: FnOnce() -> T + Send + 'static,
{
    let handle = thread::Builder::new()
        .name("openjoc-core-stack".into())
        .stack_size(FAST_STACK_BYTES)
        .spawn(f)
        .map_err(|e| format!("failed to spawn big-stack thread: {e}"))?;
    handle
        .join()
        .map_err(|_| "big-stack thread panicked".to_string())
}

struct SendCorePtr(*mut CoreStream);
unsafe impl Send for SendCorePtr {}

fn resolve_fast_binaural_vlayout(layout_trimmed: &str) -> Option<&'static str> {
    if layout_trimmed.is_empty() || layout_trimmed == "2.0" {
        return Some("7.1.4");
    }
    match layout_trimmed {
        "5.1" => Some("5.1"),
        "5.1.2" => Some("5.1.2"),
        "5.1.4" => Some("5.1.4"),
        "7.1" => Some("7.1"),
        "7.1.2" => Some("7.1.2"),
        "7.1.4" => Some("7.1.4"),
        "9.1.4" => Some("9.1.4"),
        _ => None,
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

struct FastBinauralCore {
    core: Box<CoreStream>,
    preparer: ListenerOrientationPreparer,
    engine: DynamicBinauralRenderer,
    mappings: Vec<(usize, SourceId)>,
    lfe_index: Option<usize>,
    lfe_delay_samples: usize,
    lfe_delay: SampleDelay,
    vch: usize,
    ch_positions: Vec<Option<[f64; 3]>>,
    prev_ch_weights: Vec<f64>,
    vspk_buf: Vec<f32>,
    planar: Vec<Vec<f64>>,
    left_buf: Vec<f64>,
    right_buf: Vec<f64>,
    has_real_levels: bool,
}

impl FastBinauralCore {
    fn build(bcfg: &BinauralConfig, vlayout: &str) -> Result<(Self, u32, u32, OrientationWorker), String> {
        let core_layout = CoreSpeakerLayout::parse(vlayout).map_err(|e| e.to_string())?;
        let vch = core_layout.channels;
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
        if mappings.iter().any(|&(ch_idx, _)| ch_idx >= vch) {
            return Err("openjoc binaural layout channel index out of range".into());
        }
        let lfe_index = preparer.lfe_channel_index().filter(|&idx| idx < vch);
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
        let vlayout_owned = vlayout.to_string();
        let core = run_on_big_stack(move || {
            let cfg = CoreStreamConfig {
                mode: CoreMode::Speaker,
                speaker_layout: vlayout_owned,
                gain_db: 0.0,
                object_delay_samples: 1473,
                tail_seconds: 5.0,
                binaural_profile: BinauralProfile::Mid,
                hrtf: None,
            };
            CoreStream::new(cfg).map(Box::new).map_err(|e| e.to_string())
        })??;
        let worker = OrientationWorker::new(preparer.clone(), 0);
        let ch_positions = virtual_speaker_positions(vlayout, vch);
        let fb = Self {
            core,
            preparer,
            engine,
            mappings,
            lfe_index,
            lfe_delay_samples,
            lfe_delay: SampleDelay::new(lfe_delay_samples),
            vch,
            ch_positions,
            prev_ch_weights: vec![1.0; vch],
            vspk_buf: vec![0.0; max_block * vch],
            planar: vec![vec![0.0; max_block]; vch],
            left_buf: vec![0.0; max_block],
            right_buf: vec![0.0; max_block],
            has_real_levels: false,
        };
        Ok((fb, hrtf_taps, lfe_delay_samples as u32, worker))
    }

    fn channel_interaction_weight(
        &self,
        ch_idx: usize,
        head: &[[f64; 3]; 3],
        walk: [f64; 3],
        focus: f64,
        height: f64,
    ) -> f64 {
        let has_walk = walk[0] != 0.0 || walk[1] != 0.0 || walk[2] != 0.0;
        let has_focus = focus > 0.0;
        if !has_walk && !has_focus {
            return 1.0;
        }
        let Some(base_pos) = self.ch_positions.get(ch_idx).and_then(|p| *p) else {
            return 1.0;
        };
        let pos = [base_pos[0], base_pos[1], (base_pos[2] * height).clamp(-1.0, 1.0)];
        let offset = source_offset(&pos, 1);
        let vx = offset[0] - walk[0];
        let vy = offset[1] - walk[1];
        let vz = offset[2] - walk[2];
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
                10.0_f64.powf(6.0 * focus / 20.0)
            } else {
                let face = head[1];
                let cosine =
                    ((face[0] * vx + face[1] * vy + face[2] * vz) / dist).clamp(-1.0, 1.0);
                let weight = ((cosine + 1.0) * 0.5).powi(4);
                10.0_f64.powf(focus * (-15.0 + 21.0 * weight) / 20.0)
            }
        } else {
            1.0
        };
        dist_gain * focus_gain
    }

    fn reset(&mut self, worker: Option<&OrientationWorker>) -> Result<(), String> {
        let ptr = SendCorePtr(self.core.as_mut() as *mut CoreStream);
        run_on_big_stack(move || unsafe {
            let ptr = ptr;
            (*ptr.0).reset();
        })?;
        let next_epoch = self.engine.stream_epoch().saturating_add(1);
        let initial = self
            .preparer
            .prepare(ListenerOrientation::IDENTITY, next_epoch, 0)
            .map_err(|e| e.to_string())?;
        let dynamic_sources = initial
            .kernels()
            .iter()
            .map(|kernel| DynamicBinauralSource::new(kernel.source_id(), 1.0))
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| e.to_string())?;
        let max_block = self.left_buf.len();
        self.engine = DynamicBinauralRenderer::new(
            48_000,
            initial,
            dynamic_sources,
            self.preparer.max_filter_taps(),
            max_block,
            DEFAULT_DYNAMIC_BINAURAL_TRANSITION_SAMPLES,
        )
        .map_err(|e| e.to_string())?;
        if let Some(worker) = worker {
            worker.reset_epoch(next_epoch);
        }
        self.lfe_delay = SampleDelay::new(self.lfe_delay_samples);
        self.prev_ch_weights.fill(1.0);
        self.has_real_levels = false;
        Ok(())
    }
}

#[allow(clippy::too_many_arguments)]
fn ingest_stereo_f64(
    left: &[f64],
    right: &[f64],
    gain_linear: f32,
    cur_gain_linear: &mut f32,
    lim_gain: &mut f64,
    pcm_buf: &mut Vec<f32>,
    pcm_offset: &mut usize,
    peak: &mut f64,
    over_unity: &mut u64,
    non_finite: &mut u64,
    speaker_rms: &mut [f32; 16],
    speaker_count: &mut u32,
    last_rms: &mut f32,
) {
    let frames = left.len().min(right.len());
    if frames == 0 {
        return;
    }
    if *pcm_offset > 0 && *pcm_offset >= pcm_buf.len() {
        pcm_buf.clear();
        *pcm_offset = 0;
    }
    let ramp_len = frames.min(256);
    let start_g = *cur_gain_linear;
    let delta_g = gain_linear - start_g;
    let do_ramp = ramp_len > 0 && delta_g.abs() > 1.0e-6;
    let inv_ramp = if ramp_len > 0 { 1.0 / (ramp_len as f32) } else { 1.0 };

    const KNEE: f64 = 0.88;
    const CEIL: f64 = 0.985;
    const SPAN: f64 = CEIL - KNEE;
    const ATTACK: f64 = 0.15;
    const RELEASE: f64 = 0.0004;

    let mut l_sq = 0.0_f64;
    let mut r_sq = 0.0_f64;
    pcm_buf.reserve(frames * 2);

    if !do_ramp && *lim_gain >= 0.999999 {
        let g = f64::from(gain_linear);
        let thresh = KNEE / g.abs().max(1.0e-12);
        let mut fast_ok = true;
        for i in 0..frames {
            let l = left[i];
            let r = right[i];
            fast_ok &= l.abs() <= thresh && r.abs() <= thresh;
        }
        if fast_ok {
            let mut max_a = *peak;
            for i in 0..frames {
                let lv = left[i] * g;
                let rv = right[i] * g;
                pcm_buf.push(lv as f32);
                pcm_buf.push(rv as f32);
                let al = lv.abs();
                let ar = rv.abs();
                if al > max_a {
                    max_a = al;
                }
                if ar > max_a {
                    max_a = ar;
                }
                l_sq += lv * lv;
                r_sq += rv * rv;
            }
            *peak = max_a;
            *cur_gain_linear = gain_linear;
            *speaker_count = 2;
            let inv_f = 1.0 / (frames as f64);
            speaker_rms[0] = (l_sq * inv_f).sqrt() as f32;
            speaker_rms[1] = (r_sq * inv_f).sqrt() as f32;
            speaker_rms[2..16].fill(0.0);
            let rms = ((l_sq + r_sq) * (0.5 * inv_f)).sqrt() as f32;
            *last_rms = *last_rms * 0.6 + rms * 0.4;
            return;
        }
    }

    for i in 0..frames {
        let g = if do_ramp && i < ramp_len {
            f64::from(start_g + delta_g * ((i + 1) as f32 * inv_ramp))
        } else {
            f64::from(gain_linear)
        };
        let mut lv = left[i] * g;
        let mut rv = right[i] * g;
        if !lv.is_finite() {
            *non_finite = non_finite.saturating_add(1);
            lv = 0.0;
        }
        if !rv.is_finite() {
            *non_finite = non_finite.saturating_add(1);
            rv = 0.0;
        }
        let frame_peak = lv.abs().max(rv.abs());
        let target_lim = if frame_peak > KNEE {
            let soft_peak = KNEE + SPAN * ((frame_peak - KNEE) / SPAN).tanh();
            soft_peak / frame_peak
        } else {
            1.0
        };
        if target_lim < *lim_gain {
            *lim_gain += (target_lim - *lim_gain) * ATTACK;
        } else {
            *lim_gain += (target_lim - *lim_gain) * RELEASE;
        }
        let lim_g = *lim_gain;
        if lim_g < 0.999999 {
            lv *= lim_g;
            rv *= lim_g;
            let al = lv.abs();
            if al > CEIL {
                lv = lv.signum() * (KNEE + SPAN * ((al - KNEE) / SPAN).tanh());
            }
            let ar = rv.abs();
            if ar > CEIL {
                rv = rv.signum() * (KNEE + SPAN * ((ar - KNEE) / SPAN).tanh());
            }
        }
        let al = lv.abs();
        let ar = rv.abs();
        if al > *peak {
            *peak = al;
        }
        if ar > *peak {
            *peak = ar;
        }
        if al > 1.0 {
            *over_unity = over_unity.saturating_add(1);
        }
        if ar > 1.0 {
            *over_unity = over_unity.saturating_add(1);
        }
        l_sq += lv * lv;
        r_sq += rv * rv;
        pcm_buf.push(lv as f32);
        pcm_buf.push(rv as f32);
    }
    *cur_gain_linear = gain_linear;
    *speaker_count = 2;
    let inv_f = 1.0 / (frames as f64);
    speaker_rms[0] = (l_sq * inv_f).sqrt() as f32;
    speaker_rms[1] = (r_sq * inv_f).sqrt() as f32;
    speaker_rms[2..16].fill(0.0);
    let rms = ((l_sq + r_sq) * (0.5 * inv_f)).sqrt() as f32;
    *last_rms = *last_rms * 0.6 + rms * 0.4;
}

enum OpenJocInner {
    Full(Box<OpenJocSession>),
    FastBinaural(Box<FastBinauralCore>),
}

pub struct OpenJocEngine {
    inner: OpenJocInner,
    worker: Option<OrientationWorker>,
    head_track: HeadTrackState,
    is_dynamic_binaural: bool,
    output_channels: usize,
    chmap_cstr: CString,
    gain_db: f64,
    gain_linear: f32,
    cur_gain_linear: f32,
    lim_gain: f64,
    walk: [f64; 3],
    focus: f64,
    height: f64,
    sample_rate: u32,
    last_block_samples: u32,
    hrtf_name: String,
    hrtf_fallback: bool,
    hrtf_sample_rate: u32,
    hrtf_taps: u32,
    delay_samples: u32,
    pcm_buf: Vec<f32>,
    pcm_offset: usize,
    frames_in: u64,
    frames_out: u64,
    samples_in: u64,
    samples_out: u64,
    missing_joc_frames: u32,
    oamd_payloads: u32,
    peak: f64,
    over_unity: u64,
    non_finite: u64,
    ended: bool,
    scene_positions: [[f32; 3]; 15],
    scene_active: [bool; 15],
    scene_levels: [f32; 16],
    scene_dirty: bool,
    scene_frame_id: u64,
    last_rms: f32,
    speaker_rms: [f32; 16],
    speaker_count: u32,
    profiler: StageProfiler,
}

impl OpenJocEngine {
    pub fn new(
        mode: u32,
        gain_db: f64,
        hrtf_query: &str,
        layout: &str,
        layout_file: Option<&str>,
        head_track_mode: u32,
        recenter_sec: f64,
    ) -> Result<Self, String> {
        if mode == MODE_OBJECTS16 {
            return Err("OpenJOC engine does not support objects16 output mode".into());
        }
        let layout_trimmed = layout.trim();
        let json_path = layout_file
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .or_else(|| {
                if layout_trimmed.to_ascii_lowercase().ends_with(".json") {
                    Some(layout_trimmed)
                } else {
                    None
                }
            });

        let is_binaural = mode == MODE_BINAURAL;
        let mut is_dynamic_binaural = is_binaural && head_track_mode != HEAD_TRACK_OFF;
        let mut hrtf_name = String::new();
        let mut hrtf_fallback = false;
        let mut hrtf_sample_rate = 0u32;
        let mut hrtf_taps = 0u32;
        let mut delay_samples = 0u32;
        let profiler = StageProfiler::from_env();

        let (inner, worker, output_channels, chmap_cstr) = if is_binaural && json_path.is_none() {
            if let Some(fast_vlayout) = resolve_fast_binaural_vlayout(layout_trimmed) {
                let hq = hrtf_query.trim();
                let lower_hq = hq.to_ascii_lowercase();
                let wants_sofa = !hq.is_empty() && lower_hq.ends_with(".sofa");
                hrtf_sample_rate = 48_000;
                let (fb, taps, delay, w) = if wants_sofa {
                    let sofa_try = if Path::new(hq).is_file() {
                        std::fs::read(hq)
                            .map_err(|e| format!("failed to read SOFA file '{hq}': {e}"))
                            .and_then(|sofa_bytes| {
                                let bcfg = BinauralConfig::from_sofa_bytes(
                                    sofa_bytes,
                                    fast_vlayout.to_string(),
                                    BinauralLfePolicy::EqualPowerDualMono,
                                );
                                FastBinauralCore::build(&bcfg, fast_vlayout)
                            })
                    } else {
                        Err(format!("SOFA file '{hq}' not found"))
                    };
                    match sofa_try {
                        Ok(res) => {
                            hrtf_name = Path::new(hq)
                                .file_name()
                                .and_then(|n| n.to_str())
                                .unwrap_or(hq)
                                .to_string();
                            res
                        }
                        Err(err) => {
                            eprintln!("[openjoc] custom SOFA '{hq}' failed ({err}), falling back to builtin D2");
                            let mut fb_cfg = BinauralConfig::builtin(
                                BuiltinHrtf::SadieD2Kemar,
                                fast_vlayout.to_string(),
                            );
                            fb_cfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
                            hrtf_fallback = true;
                            hrtf_name = "D2 (fallback)".to_string();
                            FastBinauralCore::build(&fb_cfg, fast_vlayout)?
                        }
                    }
                } else {
                    let (builtin, name) = match lower_hq.as_str() {
                        "d2" | "kemar" | "d2.jochrtf" => (BuiltinHrtf::SadieD2Kemar, "D2"),
                        _ => (BuiltinHrtf::SadieD1Ku100, "D1"),
                    };
                    let mut bcfg = BinauralConfig::builtin(builtin, fast_vlayout.to_string());
                    bcfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
                    hrtf_name = name.to_string();
                    FastBinauralCore::build(&bcfg, fast_vlayout)?
                };
                is_dynamic_binaural = true;
                hrtf_taps = taps;
                delay_samples = delay;
                (
                    OpenJocInner::FastBinaural(Box::new(fb)),
                    Some(w),
                    2usize,
                    CString::new("fl-fr").unwrap_or_default(),
                )
            } else {
                let vlayout = if layout_trimmed.eq_ignore_ascii_case("stereo") {
                    "2.0".to_string()
                } else {
                    layout_trimmed.to_string()
                };
                let hq = hrtf_query.trim();
                let lower_hq = hq.to_ascii_lowercase();
                let wants_sofa = !hq.is_empty() && lower_hq.ends_with(".sofa");
                hrtf_sample_rate = 48_000;
                let mut session = if wants_sofa {
                    let sofa_try = if Path::new(hq).is_file() {
                        std::fs::read(hq)
                            .map_err(|e| format!("failed to read SOFA file '{hq}': {e}"))
                            .and_then(|sofa_bytes| {
                                let bcfg = BinauralConfig::from_sofa_bytes(
                                    sofa_bytes,
                                    vlayout.clone(),
                                    BinauralLfePolicy::EqualPowerDualMono,
                                );
                                open_binaural_session(&vlayout, bcfg, is_dynamic_binaural)
                            })
                    } else {
                        Err(format!("SOFA file '{hq}' not found"))
                    };
                    match sofa_try {
                        Ok(s) => {
                            hrtf_name = Path::new(hq)
                                .file_name()
                                .and_then(|n| n.to_str())
                                .unwrap_or(hq)
                                .to_string();
                            s
                        }
                        Err(err) => {
                            eprintln!("[openjoc] custom SOFA '{hq}' failed ({err}), falling back to builtin D2");
                            let mut fb_cfg = BinauralConfig::builtin(
                                BuiltinHrtf::SadieD2Kemar,
                                vlayout.clone(),
                            );
                            fb_cfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
                            hrtf_fallback = true;
                            hrtf_name = "D2 (fallback)".to_string();
                            open_binaural_session(&vlayout, fb_cfg, is_dynamic_binaural)?
                        }
                    }
                } else {
                    let (builtin, name) = match lower_hq.as_str() {
                        "d2" | "kemar" | "d2.jochrtf" => (BuiltinHrtf::SadieD2Kemar, "D2"),
                        _ => (BuiltinHrtf::SadieD1Ku100, "D1"),
                    };
                    let mut bcfg = BinauralConfig::builtin(builtin, vlayout.clone());
                    bcfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
                    hrtf_name = name.to_string();
                    open_binaural_session(&vlayout, bcfg, is_dynamic_binaural)?
                };
                session.enable_object_positions();
                if profiler.enabled {
                    session.enable_decode_stage_timing();
                    session.enable_render_stage_timing();
                }
                let worker = if is_dynamic_binaural {
                    let preparer = session
                        .listener_orientation_preparer()
                        .ok_or_else(|| "OpenJOC orientation preparer unavailable".to_string())?;
                    hrtf_taps = preparer.max_filter_taps() as u32;
                    delay_samples = preparer.lfe_alignment_delay_samples() as u32;
                    let epoch = session.listener_orientation_stream_epoch().unwrap_or(0);
                    Some(OrientationWorker::new(preparer, epoch))
                } else {
                    None
                };
                let out_info = session.output_info();
                let ch = out_info.channel_count.max(2);
                let chmap = build_mpv_chmap(out_info.render_mode, &out_info.channel_labels);
                (OpenJocInner::Full(Box::new(session)), worker, ch, chmap)
            }
        } else {
            let mut config = make_base_openjoc_config();
            config.render_mode = RenderMode::Speaker;
            config.binaural = None;
            if let Some(path) = json_path {
                let custom = load_custom_layout_json(path)?;
                config = config.with_speaker_layout(custom);
            } else {
                config.speaker_layout = if layout_trimmed.is_empty() {
                    "2.0".to_string()
                } else if layout_trimmed.eq_ignore_ascii_case("stereo") {
                    "2.0".to_string()
                } else {
                    layout_trimmed.to_string()
                };
            }
            let mut session = OpenJocSession::new(config).map_err(|e| e.to_string())?;
            session.enable_object_positions();
            if profiler.enabled {
                session.enable_decode_stage_timing();
                session.enable_render_stage_timing();
            }
            let out_info = session.output_info();
            let ch = out_info.channel_count.max(2);
            let chmap = build_mpv_chmap(out_info.render_mode, &out_info.channel_labels);
            (OpenJocInner::Full(Box::new(session)), None, ch, chmap)
        };

        let clamped_gain_db = if gain_db.is_finite() {
            gain_db.clamp(-60.0, 12.0)
        } else {
            0.0
        };
        let gain_linear = 10.0_f64.powf(clamped_gain_db / 20.0) as f32;

        Ok(Self {
            inner,
            worker,
            head_track: HeadTrackState::new(head_track_mode, recenter_sec),
            is_dynamic_binaural,
            output_channels,
            chmap_cstr,
            gain_db: clamped_gain_db,
            gain_linear,
            cur_gain_linear: gain_linear,
            lim_gain: 1.0,
            walk: [0.0; 3],
            focus: 0.0,
            height: 1.0,
            sample_rate: 48_000,
            last_block_samples: 1536,
            hrtf_name,
            hrtf_fallback,
            hrtf_sample_rate,
            hrtf_taps,
            delay_samples,
            pcm_buf: Vec::with_capacity(4096 * output_channels),
            pcm_offset: 0,
            frames_in: 0,
            frames_out: 0,
            samples_in: 0,
            samples_out: 0,
            missing_joc_frames: 0,
            oamd_payloads: 0,
            peak: 0.0,
            over_unity: 0,
            non_finite: 0,
            ended: false,
            scene_positions: [[0.0, 0.0, 0.0]; 15],
            scene_active: [false; 15],
            scene_levels: [0.0; 16],
            scene_dirty: false,
            scene_frame_id: 0,
            last_rms: 0.0,
            speaker_rms: [0.0; 16],
            speaker_count: output_channels.min(16) as u32,
            profiler,
        })
    }

    pub fn output_channels(&self) -> u32 {
        self.output_channels as u32
    }

    pub fn chmap_cstr(&self) -> *const std::os::raw::c_char {
        self.chmap_cstr.as_ptr()
    }

    pub fn needs_bed_pcm(&self) -> bool {
        matches!(self.inner, OpenJocInner::FastBinaural(_))
    }

    pub fn set_object_gains(&mut self, gains: &[f64; 16]) {
        if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
            fb.core.set_object_gains(gains);
        }
    }

    pub fn set_gain_db(&mut self, gain_db: f64) {
        if gain_db.is_finite() {
            self.gain_db = gain_db.clamp(-60.0, 12.0);
            self.gain_linear = 10.0_f64.powf(self.gain_db / 20.0) as f32;
        }
    }

    pub fn set_head_tracking(&mut self, mode: u32, recenter_sec: f64, recenter_now: bool) {
        self.head_track.set_mode(mode, recenter_sec, recenter_now);
        self.sync_head_tracking(0.0);
        self.scene_dirty = true;
    }

    pub fn set_controls(&mut self, yaw: f64, pitch: f64, roll: f64) {
        self.head_track.set_pose(yaw, pitch, roll);
        self.sync_head_tracking(0.0);
    }

    pub fn set_full_controls(
        &mut self,
        yaw: f64,
        pitch: f64,
        roll: f64,
        x: f64,
        y: f64,
        z: f64,
        focus: f64,
        height: f64,
    ) {
        self.walk = [x, y, z];
        self.focus = if focus.is_finite() {
            focus.clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.height = if height.is_finite() {
            height.clamp(0.0, 3.0)
        } else {
            1.0
        };
        self.set_controls(yaw, pitch, roll);
    }

    fn sync_head_tracking(&mut self, dt_sec: f64) {
        if !self.is_dynamic_binaural {
            return;
        }
        let Some(worker) = self.worker.as_ref() else {
            return;
        };
        match &mut self.inner {
            OpenJocInner::Full(session) => {
                let epoch = session.listener_orientation_stream_epoch().unwrap_or(0);
                if let Some(orientation) = self.head_track.step_and_orientation(dt_sec) {
                    worker.request(orientation, epoch);
                    self.profiler.hrir_requests += 1;
                }
                if let Some(prepared) = worker.take_ready(epoch) {
                    if let Ok(accepted) = session.apply_prepared_listener_orientation(prepared) {
                        drop(accepted.retired_kernels);
                        self.profiler.hrir_applied += 1;
                    }
                }
            }
            OpenJocInner::FastBinaural(fb) => {
                let epoch = fb.engine.stream_epoch();
                if let Some(orientation) = self.head_track.step_and_orientation(dt_sec) {
                    worker.request(orientation, epoch);
                    self.profiler.hrir_requests += 1;
                }
                if let Some(prepared) = worker.take_ready(epoch) {
                    if let Ok(accepted) = fb.engine.apply_prepared(prepared) {
                        drop(accepted.retired_kernels);
                        self.profiler.hrir_applied += 1;
                    }
                }
            }
        }
    }

    fn ingest_pcm_frame(&mut self, frame: OpenJocPcmFrame) {
        if self.pcm_offset > 0 && self.pcm_offset >= self.pcm_buf.len() {
            self.pcm_buf.clear();
            self.pcm_offset = 0;
        }
        let mut sum_sq = 0.0_f64;
        let mut ch_sq = [0.0_f64; 16];
        let count = frame.interleaved_f32.len();
        let ch = self.output_channels.max(1);
        let spk_n = ch.min(16);
        let frames = count / ch;
        let ramp_len = frames.min(256);
        let start_g = self.cur_gain_linear;
        let delta_g = self.gain_linear - start_g;
        let do_ramp = ramp_len > 0 && delta_g.abs() > 1.0e-6;
        let inv_ramp = if ramp_len > 0 {
            1.0 / (ramp_len as f32)
        } else {
            1.0
        };
        const KNEE: f64 = 0.88;
        const CEIL: f64 = 0.985;
        const SPAN: f64 = CEIL - KNEE;
        const ATTACK: f64 = 0.15;
        const RELEASE: f64 = 0.0004;

        self.pcm_buf.reserve(count);
        for (idx, chunk) in frame.interleaved_f32.chunks(ch).enumerate() {
            let g = if do_ramp && idx < ramp_len {
                f64::from(start_g + delta_g * ((idx + 1) as f32 * inv_ramp))
            } else {
                f64::from(self.gain_linear)
            };
            let row_start = self.pcm_buf.len();
            let mut frame_peak = 0.0_f64;
            for &raw in chunk {
                let v = f64::from(raw) * g;
                if !v.is_finite() {
                    self.non_finite = self.non_finite.saturating_add(1);
                    self.pcm_buf.push(0.0);
                    continue;
                }
                let av = v.abs();
                if av > frame_peak {
                    frame_peak = av;
                }
                self.pcm_buf.push(v as f32);
            }
            let target_lim = if frame_peak > KNEE {
                let soft_peak = KNEE + SPAN * ((frame_peak - KNEE) / SPAN).tanh();
                soft_peak / frame_peak
            } else {
                1.0
            };
            if target_lim < self.lim_gain {
                self.lim_gain += (target_lim - self.lim_gain) * ATTACK;
            } else {
                self.lim_gain += (target_lim - self.lim_gain) * RELEASE;
            }
            let lim_g = self.lim_gain;
            for (c_idx, s) in self.pcm_buf[row_start..].iter_mut().enumerate() {
                let mut v = f64::from(*s);
                if lim_g < 0.999999 {
                    v *= lim_g;
                    let a = v.abs();
                    if a > CEIL {
                        v = v.signum() * (KNEE + SPAN * ((a - KNEE) / SPAN).tanh());
                    }
                    *s = v as f32;
                }
                let av = v.abs();
                if av > self.peak {
                    self.peak = av;
                }
                if av > 1.0 {
                    self.over_unity = self.over_unity.saturating_add(1);
                }
                sum_sq += av * av;
                if c_idx < 16 {
                    ch_sq[c_idx] += av * av;
                }
            }
        }
        self.cur_gain_linear = self.gain_linear;
        if frames > 0 {
            self.last_block_samples = frames as u32;
            self.speaker_count = spk_n as u32;
            let inv_f = 1.0 / (frames as f64);
            for c_idx in 0..spk_n {
                self.speaker_rms[c_idx] = (ch_sq[c_idx] * inv_f).sqrt() as f32;
            }
            for c_idx in spk_n..16 {
                self.speaker_rms[c_idx] = 0.0;
            }
            self.sync_head_tracking(frames as f64 / f64::from(self.sample_rate.max(1)));
        }
        if count > 0 {
            let rms = (sum_sq / count as f64).sqrt() as f32;
            self.last_rms = self.last_rms * 0.6 + rms * 0.4;
            if self.oamd_payloads > 0 {
                self.scene_dirty = true;
            }
        }
    }

    fn drain_output_frames(&mut self) {
        let mut drained = Vec::new();
        if let OpenJocInner::Full(session) = &mut self.inner {
            while let Some(frame) = session.receive_frame() {
                drained.push(frame);
            }
        }
        for frame in drained {
            self.frames_out = self.frames_out.saturating_add(1);
            self.ingest_pcm_frame(frame);
        }
    }

    fn drain_fast_binaural(&mut self) -> Result<(), String> {
        let OpenJocInner::FastBinaural(fb) = &mut self.inner else {
            return Ok(());
        };
        let vch = fb.vch;
        let max_chunk = fb.left_buf.len();
        let sr = f64::from(self.sample_rate.max(1));
        let interactive =
            self.walk[0] != 0.0 || self.walk[1] != 0.0 || self.walk[2] != 0.0 || self.focus > 0.0;
        while fb.core.buffered_frames() > 0 {
            let pulled = fb
                .core
                .pull(&mut fb.vspk_buf[..max_chunk * vch], max_chunk)
                .map_err(|e| e.to_string())?;
            if pulled == 0 {
                break;
            }
            let dt_sec = pulled as f64 / sr;
            if self.is_dynamic_binaural {
                if let Some(worker) = self.worker.as_ref() {
                    let epoch = fb.engine.stream_epoch();
                    if let Some(orientation) = self.head_track.step_and_orientation(dt_sec) {
                        worker.request(orientation, epoch);
                        self.profiler.hrir_requests += 1;
                    }
                    if let Some(prepared) = worker.take_ready(epoch) {
                        if let Ok(accepted) = fb.engine.apply_prepared(prepared) {
                            drop(accepted.retired_kernels);
                            self.profiler.hrir_applied += 1;
                        }
                    }
                }
            }
            let all_unity =
                !interactive && fb.prev_ch_weights.iter().all(|&w| (w - 1.0).abs() <= 1.0e-6);
            if all_unity {
                for (i, frame) in fb.vspk_buf[..pulled * vch].chunks_exact(vch).enumerate() {
                    for c in 0..vch {
                        let v = f64::from(frame[c]);
                        fb.planar[c][i] = if v.is_finite() { v } else { 0.0 };
                    }
                }
            } else {
                let head = if self.focus > 0.0 {
                    head_rotation(
                        self.head_track.eff_yaw,
                        self.head_track.eff_pitch,
                        self.head_track.eff_roll,
                    )
                } else {
                    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
                };
                let inv_chunk = 1.0 / (pulled as f64);
                for c in 0..vch {
                    let target_w = if interactive {
                        fb.channel_interaction_weight(c, &head, self.walk, self.focus, self.height)
                    } else {
                        1.0
                    };
                    let prev_w = fb.prev_ch_weights[c];
                    let delta_w = target_w - prev_w;
                    let plane = &mut fb.planar[c][..pulled];
                    if delta_w.abs() > 1.0e-6 {
                        let step = delta_w * inv_chunk;
                        let mut w = prev_w;
                        for i in 0..pulled {
                            w += step;
                            let v = f64::from(fb.vspk_buf[i * vch + c]);
                            plane[i] = if v.is_finite() { v * w } else { 0.0 };
                        }
                    } else if (target_w - 1.0).abs() > 1.0e-6 {
                        for i in 0..pulled {
                            let v = f64::from(fb.vspk_buf[i * vch + c]);
                            plane[i] = if v.is_finite() { v * target_w } else { 0.0 };
                        }
                    } else {
                        for i in 0..pulled {
                            let v = f64::from(fb.vspk_buf[i * vch + c]);
                            plane[i] = if v.is_finite() { v } else { 0.0 };
                        }
                    }
                    fb.prev_ch_weights[c] = target_w;
                }
            }
            let left = &mut fb.left_buf[..pulled];
            let right = &mut fb.right_buf[..pulled];
            let rendered_ok = if fb.mappings.len() <= 32 {
                let mut blocks = [BinauralSourceBlock::new(SourceId::new(0), &[]); 32];
                for (dst, &(ch_idx, src_id)) in blocks.iter_mut().zip(&fb.mappings) {
                    *dst = BinauralSourceBlock::new(src_id, &fb.planar[ch_idx][..pulled]);
                }
                fb.engine
                    .render_block(&blocks[..fb.mappings.len()], left, right)
                    .is_ok()
            } else {
                let mut blocks = Vec::with_capacity(fb.mappings.len());
                for &(ch_idx, src_id) in &fb.mappings {
                    blocks.push(BinauralSourceBlock::new(
                        src_id,
                        &fb.planar[ch_idx][..pulled],
                    ));
                }
                fb.engine.render_block(&blocks, left, right).is_ok()
            };
            if rendered_ok {
                if let Some(lfe_ch) = fb.lfe_index {
                    let lfe_plane = &fb.planar[lfe_ch][..pulled];
                    for i in 0..pulled {
                        let lfe_v = fb.lfe_delay.process_sample(lfe_plane[i]) * FRAC_1_SQRT_2;
                        left[i] += lfe_v;
                        right[i] += lfe_v;
                    }
                }
                ingest_stereo_f64(
                    left,
                    right,
                    self.gain_linear,
                    &mut self.cur_gain_linear,
                    &mut self.lim_gain,
                    &mut self.pcm_buf,
                    &mut self.pcm_offset,
                    &mut self.peak,
                    &mut self.over_unity,
                    &mut self.non_finite,
                    &mut self.speaker_rms,
                    &mut self.speaker_count,
                    &mut self.last_rms,
                );
            }
        }
        let info = fb.core.info();
        self.frames_in = info.frames_in;
        self.frames_out = info.frames_out;
        self.samples_in = info.samples_in;
        self.missing_joc_frames = info.missing_joc_frames as u32;
        self.oamd_payloads = info.oamd_payloads as u32;
        if let Some((positions, levels)) = fb.core.take_speaker_scene() {
            let g = self.gain_linear.abs();
            for i in 0..15 {
                self.scene_positions[i] = [
                    positions[i][0] as f32,
                    positions[i][1] as f32,
                    positions[i][2] as f32,
                ];
                let lv = (levels[1 + i] as f32) * g;
                self.scene_levels[1 + i] = lv;
                self.scene_active[i] = lv > 1.0e-6;
            }
            self.scene_levels[0] = (levels[0] as f32) * g;
            fb.has_real_levels = true;
            self.scene_dirty = true;
        }
        Ok(())
    }

    pub fn push_eac3(&mut self, bytes: &[u8]) -> Result<(), String> {
        if bytes.is_empty() {
            return Ok(());
        }
        if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
            fb.core.push_eac3(bytes).map_err(|e| e.to_string())?;
            return self.drain_fast_binaural();
        }
        self.frames_in = self.frames_in.saturating_add(1);
        self.samples_in = self.samples_in.saturating_add(u64::from(self.last_block_samples.max(1)));

        if self.oamd_payloads == 0 {
            match inspect_complete_access_unit(bytes, AdmissionPolicy::StrictOrObservedVendor) {
                Ok(info) if info.classification == JocClassification::ConfirmedJoc => {}
                Ok(_) => {
                    self.missing_joc_frames = self.missing_joc_frames.saturating_add(1);
                    return Ok(());
                }
                Err(_) => {
                    self.missing_joc_frames = self.missing_joc_frames.saturating_add(1);
                    return Ok(());
                }
            }
        }

        self.drain_output_frames();
        self.sync_head_tracking(0.0);
        let packet = OpenJocPacket {
            data: bytes,
            pts_samples: None,
            discontinuity: false,
            preroll: false,
        };
        if let OpenJocInner::Full(session) = &mut self.inner {
            let _ = session.push_packet(packet).map_err(|e| e.to_string())?;
            self.profiler.record_push(session);
        }
        if self.profiler.sample_rate > 0 {
            self.sample_rate = self.profiler.sample_rate;
        }
        self.oamd_payloads = self.oamd_payloads.saturating_add(1);
        self.drain_output_frames();
        self.update_scene_positions();
        Ok(())
    }

    pub fn flush_pending(&mut self) -> Result<(), String> {
        if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
            fb.core.flush_pending().map_err(|e| e.to_string())?;
            return self.drain_fast_binaural();
        }
        Ok(())
    }

    pub fn push_pcm(&mut self, samples: &[f32], channels: usize) -> Result<(), String> {
        if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
            fb.core
                .push_pcm(samples, channels)
                .map_err(|e| e.to_string())?;
            return self.drain_fast_binaural();
        }
        Ok(())
    }

    fn update_scene_positions(&mut self) {
        let OpenJocInner::Full(session) = &mut self.inner else {
            return;
        };
        let updates = session.take_object_positions();
        if updates.is_empty() {
            return;
        }
        for pos in updates {
            let slot = if pos.object_index > 0 && pos.object_index <= 15 {
                (pos.object_index - 1) as usize
            } else {
                (pos.object_index as usize) % 15
            };
            let fx = (pos.x * 2.0 - 1.0).clamp(-1.0, 1.0) as f32;
            let fy = (1.0 - pos.y * 2.0).clamp(-1.0, 1.0) as f32;
            let fz = pos.z.clamp(-1.0, 1.0) as f32;
            self.scene_positions[slot] = [fx, fy, fz];
            self.scene_active[slot] = pos.active;
        }
        self.scene_dirty = true;
    }

    pub fn take_scene(&mut self, out: &mut [f32]) -> i32 {
        if !self.scene_dirty || self.oamd_payloads == 0 {
            return 0;
        }
        self.scene_dirty = false;
        let has_real_levels = matches!(
            &self.inner,
            OpenJocInner::FastBinaural(fb) if fb.has_real_levels
        );
        if !has_real_levels {
            let active_count = self.scene_active.iter().filter(|&&a| a).count().max(1) as f32;
            let per_obj = (self.last_rms / active_count.sqrt()).clamp(0.0, 1.0);
            self.scene_levels[0] = (self.last_rms * 0.5).clamp(0.0, 1.0);
            for i in 0..15 {
                self.scene_levels[1 + i] = if self.scene_active[i] { per_obj } else { 0.0 };
            }
        }
        let rot = if self.head_track.mode == HEAD_TRACK_AIRPODS {
            self.head_track.ref_yaw
        } else {
            0.0
        };
        let (sin_r, cos_r) = rot.sin_cos();
        for (i, pos) in self.scene_positions.iter().enumerate() {
            let fx = f64::from(pos[0]);
            let fy = f64::from(pos[1]);
            let (rx, ry) = if rot.abs() > 1e-6 {
                (
                    (fx * cos_r - fy * sin_r).clamp(-1.0, 1.0) as f32,
                    (fx * sin_r + fy * cos_r).clamp(-1.0, 1.0) as f32,
                )
            } else {
                (pos[0], pos[1])
            };
            out[i * 3] = rx;
            out[i * 3 + 1] = ry;
            out[i * 3 + 2] = pos[2];
        }
        for (i, lvl) in self.scene_levels.iter().enumerate() {
            out[45 + i] = *lvl;
        }
        out[61] = self.walk[0] as f32;
        out[62] = self.walk[1] as f32;
        out[63] = self.walk[2] as f32;
        1
    }

    pub fn take_scene_snapshot(&mut self) -> Option<OpenJocSceneSnapshot> {
        let mut flat = [0.0f32; 64];
        if self.take_scene(&mut flat) != 1 {
            return None;
        }
        self.scene_frame_id = self.scene_frame_id.saturating_add(1);
        let mut positions = [[0.0f32; 3]; 15];
        for i in 0..15 {
            positions[i] = [flat[i * 3], flat[i * 3 + 1], flat[i * 3 + 2]];
        }
        let mut levels = [0.0f32; 16];
        levels.copy_from_slice(&flat[45..61]);
        let active_count = self.scene_active.iter().filter(|&&a| a).count() as u32;
        let (head_mode, recenter_seq, effective_pose, requested_pose, ref_pose) =
            self.head_track.state_snapshot();
        Some(OpenJocSceneSnapshot {
            frame_id: self.scene_frame_id,
            positions,
            levels,
            walk: [self.walk[0] as f32, self.walk[1] as f32, self.walk[2] as f32],
            object_count: 15,
            source_object_count: active_count.max(15),
            confirmed: self.frames_out > 0
                && self.oamd_payloads > 0
                && self.frames_in > u64::from(self.missing_joc_frames),
            delay_samples: self.delay_samples,
            buffered_samples: self.buffered_frames() as u32,
            sample_rate: self.sample_rate,
            block_samples: self.last_block_samples,
            non_finite_samples: self.non_finite.min(u64::from(u32::MAX)) as u32,
            head_mode,
            recenter_seq,
            effective_pose,
            requested_pose,
            ref_pose,
            focus: self.focus as f32,
            height: self.height as f32,
            gain_db: self.gain_db as f32,
            hrtf_sample_rate: self.hrtf_sample_rate,
            hrtf_taps: self.hrtf_taps,
            hrtf_fallback: self.hrtf_fallback,
            hrtf_name: self.hrtf_name.clone(),
            speaker_count: self.speaker_count,
            speaker_rms: self.speaker_rms,
        })
    }

    pub fn current_state_snapshot(&self) -> OpenJocSceneSnapshot {
        let (head_mode, recenter_seq, effective_pose, requested_pose, ref_pose) =
            self.head_track.state_snapshot();
        OpenJocSceneSnapshot {
            frame_id: self.scene_frame_id,
            positions: [[0.0; 3]; 15],
            levels: [0.0; 16],
            walk: [self.walk[0] as f32, self.walk[1] as f32, self.walk[2] as f32],
            object_count: 0,
            source_object_count: 0,
            confirmed: false,
            delay_samples: self.delay_samples,
            buffered_samples: self.buffered_frames() as u32,
            sample_rate: self.sample_rate,
            block_samples: self.last_block_samples,
            non_finite_samples: self.non_finite.min(u64::from(u32::MAX)) as u32,
            head_mode,
            recenter_seq,
            effective_pose,
            requested_pose,
            ref_pose,
            focus: self.focus as f32,
            height: self.height as f32,
            gain_db: self.gain_db as f32,
            hrtf_sample_rate: self.hrtf_sample_rate,
            hrtf_taps: self.hrtf_taps,
            hrtf_fallback: self.hrtf_fallback,
            hrtf_name: self.hrtf_name.clone(),
            speaker_count: self.speaker_count,
            speaker_rms: [0.0; 16],
        }
    }

    pub fn buffered_frames(&self) -> usize {
        self.pcm_buf.len().saturating_sub(self.pcm_offset) / self.output_channels
    }

    pub fn pull(&mut self, out: &mut [f32], max_frames: usize) -> Result<usize, String> {
        if max_frames == 0 {
            return Ok(0);
        }
        self.drain_output_frames();
        let avail = self.pcm_buf.len().saturating_sub(self.pcm_offset) / self.output_channels;
        let frames = avail.min(max_frames);
        let samples = frames * self.output_channels;
        out[..samples].copy_from_slice(&self.pcm_buf[self.pcm_offset..self.pcm_offset + samples]);
        self.pcm_offset += samples;
        if self.pcm_offset >= self.pcm_buf.len() {
            self.pcm_buf.clear();
            self.pcm_offset = 0;
        } else if self.pcm_offset >= 16384 {
            self.pcm_buf.drain(..self.pcm_offset);
            self.pcm_offset = 0;
        }
        self.samples_out = self.samples_out.saturating_add(frames as u64);
        Ok(frames)
    }

    pub fn flush(&mut self) -> Result<(), String> {
        if self.ended {
            return Ok(());
        }
        match &mut self.inner {
            OpenJocInner::Full(session) => {
                let mut drained = Vec::new();
                while let Some(frame) = session.receive_frame() {
                    drained.push(frame);
                }
                let _ = session.drain().map_err(|e| e.to_string())?;
                while let Some(frame) = session.receive_frame() {
                    drained.push(frame);
                }
                for frame in drained {
                    self.frames_out = self.frames_out.saturating_add(1);
                    self.ingest_pcm_frame(frame);
                }
            }
            OpenJocInner::FastBinaural(_) => {
                if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
                    fb.core.flush().map_err(|e| e.to_string())?;
                }
                self.drain_fast_binaural()?;
                if let OpenJocInner::FastBinaural(fb) = &mut self.inner {
                    let _ = fb.engine.begin_drain();
                    let max_chunk = fb.left_buf.len();
                    loop {
                        let rem = fb.engine.remaining_tail_samples();
                        if rem == 0 {
                            break;
                        }
                        let chunk = rem.min(max_chunk);
                        let left = &mut fb.left_buf[..chunk];
                        let right = &mut fb.right_buf[..chunk];
                        if fb.engine.drain_tail_block(left, right).is_err() {
                            break;
                        }
                        ingest_stereo_f64(
                            left,
                            right,
                            self.gain_linear,
                            &mut self.cur_gain_linear,
                            &mut self.lim_gain,
                            &mut self.pcm_buf,
                            &mut self.pcm_offset,
                            &mut self.peak,
                            &mut self.over_unity,
                            &mut self.non_finite,
                            &mut self.speaker_rms,
                            &mut self.speaker_count,
                            &mut self.last_rms,
                        );
                    }
                }
            }
        }
        self.ended = true;
        Ok(())
    }

    pub fn reset(&mut self) -> Result<(), String> {
        match &mut self.inner {
            OpenJocInner::Full(session) => {
                session.try_reset().map_err(|e| e.to_string())?;
                if let Some(worker) = self.worker.as_ref() {
                    let epoch = session.listener_orientation_stream_epoch().unwrap_or(0);
                    worker.reset_epoch(epoch);
                }
            }
            OpenJocInner::FastBinaural(fb) => {
                fb.reset(self.worker.as_ref())?;
            }
        }
        self.head_track.reset();
        self.cur_gain_linear = self.gain_linear;
        self.lim_gain = 1.0;
        self.pcm_buf.clear();
        self.pcm_offset = 0;
        self.frames_in = 0;
        self.frames_out = 0;
        self.samples_in = 0;
        self.samples_out = 0;
        self.missing_joc_frames = 0;
        self.oamd_payloads = 0;
        self.peak = 0.0;
        self.over_unity = 0;
        self.non_finite = 0;
        self.ended = false;
        self.scene_positions = [[0.0, 0.0, 0.0]; 15];
        self.scene_active = [false; 15];
        self.scene_levels = [0.0; 16];
        self.scene_dirty = false;
        self.scene_frame_id = 0;
        self.last_rms = 0.0;
        self.speaker_rms = [0.0; 16];
        self.last_block_samples = 1536;
        self.profiler.reset();
        Ok(())
    }

    pub fn status(&self) -> JocStatus {
        if let OpenJocInner::FastBinaural(fb) = &self.inner {
            let info = fb.core.info();
            return JocStatus {
                frames_in: info.frames_in,
                frames_out: info.frames_out,
                samples_in: info.samples_in,
                samples_out: self.samples_out,
                output_channels: self.output_channels as u32,
                missing_joc_frames: info.missing_joc_frames as u32,
                objects_clamped_frames: info.objects_clamped_frames as u32,
                chanmap_pair_mismatch_frames: info.chanmap_pair_mismatch_frames as u32,
                bed_mask_mismatch_frames: info.bed_mask_mismatch_frames as u32,
                oamd_payloads: info.oamd_payloads as u32,
                peak: self.peak,
                over_unity: self.over_unity,
                non_finite: self.non_finite.saturating_add(info.non_finite),
                ended: u32::from(self.ended),
                buffered_frames: self.buffered_frames() as u32,
                tail_capacity: 0,
            };
        }
        JocStatus {
            frames_in: self.frames_in,
            frames_out: self.frames_out,
            samples_in: self.samples_in,
            samples_out: self.samples_out,
            output_channels: self.output_channels as u32,
            missing_joc_frames: self.missing_joc_frames,
            objects_clamped_frames: 0,
            chanmap_pair_mismatch_frames: 0,
            bed_mask_mismatch_frames: 0,
            oamd_payloads: self.oamd_payloads,
            peak: self.peak,
            over_unity: self.over_unity,
            non_finite: self.non_finite,
            ended: u32::from(self.ended),
            buffered_frames: self.buffered_frames() as u32,
            tail_capacity: 0,
        }
    }
}