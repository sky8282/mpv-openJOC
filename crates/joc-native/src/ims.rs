#![allow(dead_code)]

use std::ffi::{c_char, CStr, CString};
use std::fs;
use std::path::{Path, PathBuf};
use std::ptr;

include!(concat!(env!("OUT_DIR"), "/embedded_ims_room.rs"));

pub const IMS_FRAME_SIZE: usize = 2048;

#[repr(C)]
struct Ac4ImsHandle {
    _private: [u8; 0],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ac4ImsTuning {
    pub room_mix: f32,
    pub direct_mix: f32,
    pub room_tilt: f32,
    pub room_size: f32,
    pub decay: f32,
    pub hf_damp: f32,
    pub diffusion: f32,
    pub predelay: i32,
}

impl Default for Ac4ImsTuning {
    fn default() -> Self {
        Self {
            room_mix: 1.0,
            direct_mix: 1.0,
            room_tilt: 0.0,
            room_size: 1.0,
            decay: 1.0,
            hf_damp: 0.0,
            diffusion: -1.0,
            predelay: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Ac4ImsTelemetry {
    pub direct_rms: f32,
    pub room_rms: f32,
    pub band_ratios: [f32; 19],
    pub active_room: i32,
}

impl Default for Ac4ImsTelemetry {
    fn default() -> Self {
        Self {
            direct_rms: 0.0,
            room_rms: 0.0,
            band_ratios: [0.0; 19],
            active_room: 0,
        }
    }
}

extern "C" {
    fn ac4ims_probe_packet(data: *const u8, len: usize) -> i32;
    fn ac4ims_create_from_memory(
        room_data: *const u8,
        room_len: usize,
        use_binaural: i32,
        bands: i32,
    ) -> *mut Ac4ImsHandle;
    fn ac4ims_create_from_file(
        room_path: *const c_char,
        use_binaural: i32,
        bands: i32,
    ) -> *mut Ac4ImsHandle;
    fn ac4ims_destroy(handle: *mut Ac4ImsHandle);
    fn ac4ims_reset(handle: *mut Ac4ImsHandle) -> i32;
    fn ac4ims_delay_samples(handle: *const Ac4ImsHandle) -> i32;
    fn ac4ims_set_room_memory(
        handle: *mut Ac4ImsHandle,
        room_data: *const u8,
        room_len: usize,
    ) -> i32;
    fn ac4ims_set_room_file(handle: *mut Ac4ImsHandle, room_path: *const c_char) -> i32;
    fn ac4ims_set_binaural(handle: *mut Ac4ImsHandle, use_binaural: i32);
    fn ac4ims_set_tuning(handle: *mut Ac4ImsHandle, tuning: *const Ac4ImsTuning);
    fn ac4ims_clear_hrtf_override(handle: *mut Ac4ImsHandle);
    fn ac4ims_last_error_cstr() -> *const c_char;
    fn ac4ims_get_telemetry(handle: *const Ac4ImsHandle, out: *mut Ac4ImsTelemetry) -> i32;
    fn ac4ims_decode_frame(
        handle: *mut Ac4ImsHandle,
        pkt: *const u8,
        pkt_len: usize,
        out_pcm: *mut f32,
        max_frames: usize,
    ) -> i32;
    fn ac4ims_drain(
        handle: *mut Ac4ImsHandle,
        out_pcm: *mut f32,
        max_frames: usize,
    ) -> i32;
}

pub fn probe_ims_packet(packet: &[u8]) -> bool {
    if packet.len() < 8 {
        return false;
    }
    unsafe { ac4ims_probe_packet(packet.as_ptr(), packet.len()) != 0 }
}

fn is_builtin_query(q: &str) -> bool {
    q.is_empty()
        || q.eq_ignore_ascii_case("default")
        || q.eq_ignore_ascii_case("builtin")
        || q.eq_ignore_ascii_case("builtin.personalized_headphone")
}

fn search_dirs() -> Vec<PathBuf> {
    let mut dirs = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        if let Some(parent) = exe.parent() {
            dirs.push(parent.join("rosella"));
            dirs.push(parent.join("hrtf"));
            if let Some(grand) = parent.parent() {
                dirs.push(grand.join("rosella"));
                dirs.push(grand.join("hrtf"));
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        dirs.push(cwd.join("rosella"));
        dirs.push(cwd.join("hrtf"));
    }
    dirs
}

fn strip_room_ext(name: &str) -> &str {
    let lower = name.to_ascii_lowercase();
    if lower.ends_with(".personalized_headphone") {
        &name[..name.len() - ".personalized_headphone".len()]
    } else if lower.ends_with(".npz") {
        &name[..name.len() - ".npz".len()]
    } else {
        name
    }
}

pub fn resolve_room_path(query: &str) -> Option<PathBuf> {
    let q = query.trim();
    if q.is_empty() {
        return None;
    }
    let direct = Path::new(q);
    if direct.is_file() {
        return Some(direct.to_path_buf());
    }
    let normalized = q.rsplit(|c| c == '/' || c == '\\').next().unwrap_or(q);
    let q_stem = strip_room_ext(normalized);
    for dir in search_dirs() {
        if !dir.is_dir() {
            continue;
        }
        let exact = dir.join(normalized);
        if exact.is_file() {
            return Some(exact);
        }
        for ext in [".personalized_headphone", ".npz"] {
            let candidate = dir.join(format!("{q_stem}{ext}"));
            if candidate.is_file() {
                return Some(candidate);
            }
        }
        if let Ok(entries) = fs::read_dir(&dir) {
            for entry in entries.flatten() {
                let path = entry.path();
                if !path.is_file() {
                    continue;
                }
                if let Some(fname) = path.file_name().and_then(|s| s.to_str()) {
                    let lower = fname.to_ascii_lowercase();
                    if !lower.ends_with(".personalized_headphone") && !lower.ends_with(".npz") {
                        continue;
                    }
                    let stem = strip_room_ext(fname);
                    if fname.eq_ignore_ascii_case(normalized) || stem.eq_ignore_ascii_case(q_stem) {
                        return Some(path);
                    }
                }
            }
        }
    }
    None
}

fn path_to_cstring(path: &Path) -> Option<CString> {
    path.to_str().and_then(|s| CString::new(s).ok())
}

fn last_c_error() -> String {
    unsafe {
        let ptr = ac4ims_last_error_cstr();
        if ptr.is_null() {
            return String::new();
        }
        CStr::from_ptr(ptr).to_string_lossy().into_owned()
    }
}

pub struct ImsDecoder {
    handle: *mut Ac4ImsHandle,
    tuning: Ac4ImsTuning,
    use_binaural: bool,
    profile_name: String,
    profile_fallback: bool,
    hrtf_name: String,
    hrtf_fallback: bool,
    hrtf_taps: u32,
}

unsafe impl Send for ImsDecoder {}

impl Drop for ImsDecoder {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe { ac4ims_destroy(self.handle) };
            self.handle = ptr::null_mut();
        }
    }
}

impl ImsDecoder {
    pub fn new(profile: Option<&str>, use_binaural: bool) -> Result<Self, String> {
        let query = profile.map(|s| s.trim()).unwrap_or("");
        let binaural_flag = if use_binaural { 1 } else { 0 };

        let mut handle = ptr::null_mut();
        let mut loaded_name = String::new();
        let mut profile_fallback = false;

        if !is_builtin_query(query) {
            if let Some(path) = resolve_room_path(query) {
                if let Some(cpath) = path_to_cstring(&path) {
                    handle = unsafe { ac4ims_create_from_file(cpath.as_ptr(), binaural_flag, 64) };
                    if !handle.is_null() {
                        loaded_name = path
                            .file_name()
                            .and_then(|s| s.to_str())
                            .unwrap_or(query)
                            .to_string();
                    } else {
                        profile_fallback = true;
                        eprintln!(
                            "[ac4-ims] failed to load room profile '{}': {}",
                            path.display(),
                            last_c_error()
                        );
                    }
                } else {
                    profile_fallback = true;
                }
            } else {
                profile_fallback = true;
                eprintln!("[ac4-ims] room profile '{query}' not found, falling back to builtin");
            }
        }

        if handle.is_null() {
            if let Some(bytes) = EMBEDDED_IMS_BUILTIN {
                handle = unsafe {
                    ac4ims_create_from_memory(bytes.as_ptr(), bytes.len(), binaural_flag, 64)
                };
                if !handle.is_null() {
                    loaded_name = "builtin.personalized_headphone".to_string();
                }
            }
        }

        if handle.is_null() {
            if let Some(path) = resolve_room_path("builtin.personalized_headphone") {
                if let Some(cpath) = path_to_cstring(&path) {
                    handle = unsafe { ac4ims_create_from_file(cpath.as_ptr(), binaural_flag, 64) };
                    if !handle.is_null() {
                        loaded_name = "builtin.personalized_headphone".to_string();
                    }
                }
            }
        }

        if handle.is_null() {
            handle = unsafe { ac4ims_create_from_memory(ptr::null(), 0, 0, 64) };
            if !handle.is_null() {
                loaded_name = "core".to_string();
            }
        }

        if handle.is_null() {
            let err = last_c_error();
            return Err(if err.is_empty() {
                "failed to initialize ac4ims decoder".to_string()
            } else {
                format!("failed to initialize ac4ims decoder: {err}")
            });
        }

        Ok(Self {
            handle,
            tuning: Ac4ImsTuning::default(),
            use_binaural,
            profile_name: loaded_name,
            profile_fallback,
            hrtf_name: String::new(),
            hrtf_fallback: false,
            hrtf_taps: 0,
        })
    }

    pub fn set_hrtf(&mut self, _hrtf_query: &str) -> Result<String, String> {
        unsafe { ac4ims_clear_hrtf_override(self.handle) };
        self.hrtf_name.clear();
        self.hrtf_fallback = false;
        self.hrtf_taps = 0;
        Ok(self.profile_name.clone())
    }

    pub fn set_profile(&mut self, profile: Option<&str>) -> Result<String, String> {
        let query = profile.map(|s| s.trim()).unwrap_or("");
        if is_builtin_query(query) {
            if let Some(bytes) = EMBEDDED_IMS_BUILTIN {
                let rc = unsafe {
                    ac4ims_set_room_memory(self.handle, bytes.as_ptr(), bytes.len())
                };
                if rc == 0 {
                    unsafe { ac4ims_clear_hrtf_override(self.handle) };
                    self.hrtf_name.clear();
                    self.hrtf_fallback = false;
                    self.hrtf_taps = 0;
                    self.profile_name = "builtin.personalized_headphone".to_string();
                    self.profile_fallback = false;
                    return Ok(self.profile_name.clone());
                }
            }
            if let Some(path) = resolve_room_path("builtin.personalized_headphone") {
                if let Some(cpath) = path_to_cstring(&path) {
                    let rc = unsafe { ac4ims_set_room_file(self.handle, cpath.as_ptr()) };
                    if rc == 0 {
                        unsafe { ac4ims_clear_hrtf_override(self.handle) };
                        self.hrtf_name.clear();
                        self.hrtf_fallback = false;
                        self.hrtf_taps = 0;
                        self.profile_name = "builtin.personalized_headphone".to_string();
                        self.profile_fallback = false;
                        return Ok(self.profile_name.clone());
                    }
                }
            }
            return Err("builtin IMS room profile unavailable".to_string());
        }

        let path = resolve_room_path(query)
            .ok_or_else(|| format!("IMS room profile not found: {query}"))?;
        let cpath = path_to_cstring(&path)
            .ok_or_else(|| format!("invalid IMS room profile path: {}", path.display()))?;
        let rc = unsafe { ac4ims_set_room_file(self.handle, cpath.as_ptr()) };
        if rc != 0 {
            let err = last_c_error();
            return Err(format!(
                "failed to load IMS room profile '{}': {}",
                path.display(),
                err
            ));
        }
        unsafe { ac4ims_clear_hrtf_override(self.handle) };
        self.hrtf_name.clear();
        self.hrtf_fallback = false;
        self.hrtf_taps = 0;
        self.profile_name = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or(query)
            .to_string();
        self.profile_fallback = false;
        Ok(self.profile_name.clone())
    }

    pub fn set_binaural(&mut self, enabled: bool) {
        self.use_binaural = enabled;
        unsafe { ac4ims_set_binaural(self.handle, if enabled { 1 } else { 0 }) };
    }

    pub fn is_binaural(&self) -> bool {
        self.use_binaural
    }

    pub fn set_tuning(&mut self, tuning: Ac4ImsTuning) {
        self.tuning = tuning;
        unsafe { ac4ims_set_tuning(self.handle, &self.tuning) };
    }

    pub fn tuning(&self) -> Ac4ImsTuning {
        self.tuning
    }

    pub fn profile_name(&self) -> &str {
        &self.profile_name
    }

    pub fn hrtf_display_name(&self) -> String {
        if !self.hrtf_name.is_empty() {
            return self.hrtf_name.clone();
        }
        if self.hrtf_fallback || self.profile_fallback {
            return format!("{} (fallback)", self.profile_name);
        }
        self.profile_name.clone()
    }

    pub fn hrtf_fallback(&self) -> bool {
        self.hrtf_fallback || self.profile_fallback
    }

    pub fn hrtf_taps(&self) -> u32 {
        self.hrtf_taps
    }

    pub fn delay_samples(&self) -> usize {
        let d = unsafe { ac4ims_delay_samples(self.handle) };
        if d > 0 { d as usize } else { 0 }
    }

    pub fn reset(&mut self) -> Result<(), String> {
        let rc = unsafe { ac4ims_reset(self.handle) };
        if rc == 0 {
            Ok(())
        } else {
            let err = last_c_error();
            Err(if err.is_empty() {
                "ac4ims_reset failed".to_string()
            } else {
                format!("ac4ims_reset failed: {err}")
            })
        }
    }

    pub fn telemetry(&self) -> Ac4ImsTelemetry {
        let mut out = Ac4ImsTelemetry::default();
        unsafe { ac4ims_get_telemetry(self.handle, &mut out) };
        out
    }

    pub fn decode_frame(&mut self, pkt: &[u8], out: &mut Vec<f32>) -> Result<usize, String> {
        out.resize(IMS_FRAME_SIZE * 2, 0.0);
        let n = unsafe {
            ac4ims_decode_frame(
                self.handle,
                pkt.as_ptr(),
                pkt.len(),
                out.as_mut_ptr(),
                IMS_FRAME_SIZE,
            )
        };
        if n < 0 {
            out.clear();
            let err = last_c_error();
            return Err(if err.is_empty() {
                "ac4ims_decode_frame failed".to_string()
            } else {
                format!("ac4ims_decode_frame failed: {err}")
            });
        }
        let frames = n as usize;
        out.truncate(frames * 2);
        Ok(frames)
    }

    pub fn drain(&mut self, out: &mut Vec<f32>) -> Result<usize, String> {
        out.resize(IMS_FRAME_SIZE * 2, 0.0);
        let n = unsafe { ac4ims_drain(self.handle, out.as_mut_ptr(), IMS_FRAME_SIZE) };
        if n < 0 {
            out.clear();
            let err = last_c_error();
            return Err(if err.is_empty() {
                "ac4ims_drain failed".to_string()
            } else {
                format!("ac4ims_drain failed: {err}")
            });
        }
        let frames = n as usize;
        out.truncate(frames * 2);
        Ok(frames)
    }
}