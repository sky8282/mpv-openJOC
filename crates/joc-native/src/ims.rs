#![allow(dead_code)]

use std::f64::consts::PI;
use std::ffi::{c_char, CStr, CString};
use std::fs;
use std::path::{Path, PathBuf};
use std::ptr;

use joc_core::jochrtf::{load_jochrtf, Field, HYBRID_BANDS, SH_TERMS};
use openjoc_api::{
    BinauralConfig, BinauralLfePolicy, BuiltinHrtf, ListenerOrientation,
    ListenerOrientationPreparer,
};
use openjoc_render::SourceId;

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
    fn ac4ims_set_hrtf_override(
        handle: *mut Ac4ImsHandle,
        room_output_re: *const f64,
        room_output_im: *const f64,
        has_room_output: i32,
        direct_eq: *const f64,
    ) -> i32;
    fn ac4ims_set_reference_room_memory(room_data: *const u8, room_len: usize);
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

fn ensure_reference_room() {
    if let Some(bytes) = EMBEDDED_IMS_BUILTIN {
        unsafe { ac4ims_set_reference_room_memory(bytes.as_ptr(), bytes.len()) };
        return;
    }
    if let Some(path) = resolve_room_path("builtin.personalized_headphone") {
        if let Ok(bytes) = fs::read(&path) {
            unsafe { ac4ims_set_reference_room_memory(bytes.as_ptr(), bytes.len()) };
        }
    }
}

fn resolve_hrtf_file(query: &str) -> Option<PathBuf> {
    let q = query.trim();
    if q.is_empty() {
        return None;
    }
    let direct = PathBuf::from(q);
    if direct.is_file() {
        return Some(direct);
    }
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Ok(exe) = std::env::current_exe() {
        if let Some(exe_dir) = exe.parent() {
            dirs.push(exe_dir.join("hrtf"));
            dirs.push(exe_dir.join("HRTF"));
            dirs.push(exe_dir.join("joc-hrtf"));
            dirs.push(exe_dir.to_path_buf());
            if let Some(parent) = exe_dir.parent() {
                dirs.push(parent.join("hrtf"));
                dirs.push(parent.join("Resources").join("hrtf"));
            }
        }
    }
    if let Ok(cwd) = std::env::current_dir() {
        dirs.push(cwd.join("hrtf"));
    }
    let lower = q.to_ascii_lowercase();
    let candidates: Vec<String> = if lower.ends_with(".sofa") || lower.ends_with(".jochrtf") {
        vec![q.to_string()]
    } else {
        vec![format!("{q}.jochrtf"), format!("{q}.sofa"), q.to_string()]
    };
    for dir in &dirs {
        for cand in &candidates {
            let p = dir.join(cand);
            if p.is_file() {
                return Some(p);
            }
        }
    }
    let lower_cands: Vec<String> = candidates.iter().map(|s| s.to_ascii_lowercase()).collect();
    for dir in &dirs {
        if let Ok(rd) = fs::read_dir(dir) {
            for entry in rd.flatten() {
                let p = entry.path();
                if p.is_file() {
                    if let Some(name) = p.file_name().and_then(|n| n.to_str()) {
                        let ln = name.to_ascii_lowercase();
                        if lower_cands.iter().any(|c| c == &ln) {
                            return Some(p);
                        }
                    }
                }
            }
        }
    }
    None
}

struct ImsHrtfData {
    room_output_re: [f64; 2 * 4 * 64],
    room_output_im: [f64; 2 * 4 * 64],
    has_room_output: bool,
    direct_eq: [f64; 2 * 77],
    taps: u32,
}

fn ims_band_centers_hz() -> [f64; 77] {
    let mut freqs = [0.0f64; 77];
    for h in 0..8 {
        freqs[h] = (h as f64 + 0.5) * (375.0 / 8.0);
    }
    for h in 8..12 {
        freqs[h] = 375.0 + ((h - 8) as f64 + 0.5) * (375.0 / 4.0);
    }
    for h in 12..16 {
        freqs[h] = 750.0 + ((h - 12) as f64 + 0.5) * (375.0 / 4.0);
    }
    for b in 16..77 {
        let k = b - 13;
        freqs[b] = (k as f64 + 0.5) * 375.0;
    }
    freqs
}

fn eval_taps_at_freq(taps: &[f64], freq_hz: f64, sample_rate: f64) -> (f64, f64) {
    let w = -2.0 * PI * freq_hz / sample_rate.max(1.0);
    let mut re = 0.0f64;
    let mut im = 0.0f64;
    for (n, &s) in taps.iter().enumerate() {
        if !s.is_finite() || s == 0.0 {
            continue;
        }
        let (sin_a, cos_a) = (w * (n as f64)).sin_cos();
        re += s * cos_a;
        im += s * sin_a;
    }
    (re, im)
}

fn build_direct_eq(target_mag: &[[f64; 77]; 2], ref_mag: &[[f64; 77]; 2]) -> [f64; 154] {
    let freqs = ims_band_centers_hz();
    let mut log_f = [0.0f64; 77];
    for b in 0..77 {
        log_f[b] = freqs[b].max(1.0).ln();
    }

    let mut log_ratio = [[0.0f64; 77]; 2];
    let mut sum_w = 0.0f64;
    let mut sum_wx = 0.0f64;
    let mut sum_wy = 0.0f64;
    for e in 0..2 {
        for b in 0..77 {
            let t = target_mag[e][b];
            let r = ref_mag[e][b];
            let lr = if t.is_finite() && r.is_finite() && t > 1e-6 && r > 1e-6 {
                (t / r).clamp(0.1, 10.0).ln()
            } else {
                0.0
            };
            log_ratio[e][b] = lr;
            if (4..60).contains(&b) {
                let w = 0.5 * (freqs[b + 1] / freqs[b - 1]).ln();
                sum_w += w;
                sum_wx += w * log_f[b];
                sum_wy += w * lr;
            }
        }
    }

    let x_mean = if sum_w > 1e-12 { sum_wx / sum_w } else { 0.0 };
    let y_mean = if sum_w > 1e-12 { sum_wy / sum_w } else { 0.0 };
    let mut sum_wxx = 0.0f64;
    let mut sum_wxy = 0.0f64;
    for e in 0..2 {
        for b in 4..60 {
            let w = 0.5 * (freqs[b + 1] / freqs[b - 1]).ln();
            let dx = log_f[b] - x_mean;
            let dy = log_ratio[e][b] - y_mean;
            sum_wxx += w * dx * dx;
            sum_wxy += w * dx * dy;
        }
    }
    let slope = if sum_wxx > 1e-12 {
        sum_wxy / sum_wxx
    } else {
        0.0
    };

    let mut detrended = [[0.0f64; 77]; 2];
    for e in 0..2 {
        for b in 0..77 {
            detrended[e][b] = log_ratio[e][b] - (y_mean + slope * (log_f[b] - x_mean));
        }
    }

    let mut out = [1.0f64; 154];
    for e in 0..2 {
        for b in 0usize..77 {
            let prev = detrended[e][b.saturating_sub(1)];
            let cur = detrended[e][b];
            let next = detrended[e][(b + 1).min(76)];
            let mut d = 0.25 * prev + 0.5 * cur + 0.25 * next;
            if b < 8 {
                d *= (b as f64) / 8.0;
            }
            let eq = d.exp();
            out[e * 77 + b] = if eq.is_finite() {
                eq.clamp(0.5, 2.0)
            } else {
                1.0
            };
        }
    }
    out
}

fn extract_sofa_spectra(
    bcfg: &BinauralConfig,
    freqs: &[f64; 77],
) -> Result<([[f64; 77]; 2], [f64; 512], [f64; 512], bool, u32), String> {
    let preparer = ListenerOrientationPreparer::new(bcfg).map_err(|e| e.to_string())?;
    let initial = preparer
        .prepare(ListenerOrientation::IDENTITY, 0, 0)
        .map_err(|e| e.to_string())?;
    let taps = preparer.max_filter_taps() as u32;
    let mappings: Vec<(usize, SourceId)> = preparer
        .source_mappings()
        .map(|(ch_idx, src_id)| (ch_idx, SourceId::new(src_id)))
        .collect();
    let kernels = initial.kernels();
    if kernels.is_empty() {
        return Err("empty binaural kernel set".to_string());
    }

    let front_ids: Vec<SourceId> = mappings
        .iter()
        .filter(|&&(c, _)| c == 0 || c == 1 || c == 2)
        .map(|&(_, sid)| sid)
        .collect();
    let mut diff_sq = [[0.0f64; 77]; 2];
    let mut front_sq = [[0.0f64; 77]; 2];
    let mut n_front = 0usize;
    let n_k = kernels.len() as f64;
    for kernel in kernels {
        let is_front = front_ids.contains(&kernel.source_id());
        if is_front {
            n_front += 1;
        }
        let pair = kernel.pair();
        let lt = pair.left_taps();
        let rt = pair.right_taps();
        for b in 0..77 {
            let (lre, lim) = eval_taps_at_freq(lt, freqs[b], 48_000.0);
            let (rre, rim) = eval_taps_at_freq(rt, freqs[b], 48_000.0);
            let le = lre * lre + lim * lim;
            let re = rre * rre + rim * rim;
            diff_sq[0][b] += le;
            diff_sq[1][b] += re;
            if is_front {
                front_sq[0][b] += le;
                front_sq[1][b] += re;
            }
        }
    }
    let mut mag = [[1.0f64; 77]; 2];
    for e in 0..2 {
        for b in 0..77 {
            let diff_m = (diff_sq[e][b] / n_k).sqrt();
            if n_front > 0 {
                let front_m = (front_sq[e][b] / (n_front as f64)).sqrt();
                mag[e][b] = if diff_m > 1e-6 {
                    front_m / diff_m
                } else {
                    1.0
                };
            } else {
                mag[e][b] = diff_m;
            }
        }
    }

    let preferred = [0usize, 1, 4, 5];
    let mut chosen = Vec::with_capacity(4);
    for ch in preferred {
        if let Some(&(_, sid)) = mappings.iter().find(|&&(c, _)| c == ch) {
            if let Some(k) = kernels.iter().find(|k| k.source_id() == sid) {
                chosen.push(k);
            }
        }
    }
    if chosen.len() < 4 {
        chosen.clear();
        for k in kernels.iter().take(4) {
            chosen.push(k);
        }
    }

    let mut room_re = [0.0f64; 512];
    let mut room_im = [0.0f64; 512];
    let has_room = chosen.len() == 4;
    if has_room {
        for (j, kernel) in chosen.iter().enumerate() {
            let pair = kernel.pair();
            let lt = pair.left_taps();
            let rt = pair.right_taps();
            for h in 0..64 {
                let (lre, lim) = eval_taps_at_freq(lt, freqs[h], 48_000.0);
                let (rre, rim) = eval_taps_at_freq(rt, freqs[h], 48_000.0);
                room_re[j * 64 + h] = lre;
                room_im[j * 64 + h] = lim;
                room_re[(4 + j) * 64 + h] = rre;
                room_im[(4 + j) * 64 + h] = rim;
            }
        }
    }

    Ok((mag, room_re, room_im, has_room, taps))
}

fn build_hrtf_from_sofa(sofa_bytes: Vec<u8>) -> Result<ImsHrtfData, String> {
    let freqs = ims_band_centers_hz();
    let target_cfg = BinauralConfig::from_sofa_bytes(
        sofa_bytes,
        "7.1.4".to_string(),
        BinauralLfePolicy::EqualPowerDualMono,
    );
    let (target_mag, room_re, room_im, has_room, taps) = extract_sofa_spectra(&target_cfg, &freqs)?;

    let mut ref_cfg = BinauralConfig::builtin(BuiltinHrtf::SadieD2Kemar, "7.1.4".to_string());
    ref_cfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
    let direct_eq = match extract_sofa_spectra(&ref_cfg, &freqs) {
        Ok((ref_mag, _, _, _, _)) => build_direct_eq(&target_mag, &ref_mag),
        Err(_) => [1.0f64; 154],
    };

    Ok(ImsHrtfData {
        room_output_re: room_re,
        room_output_im: room_im,
        has_room_output: has_room,
        direct_eq,
        taps,
    })
}

fn nearest_jochrtf_bands(field: &Field, freqs: &[f64; 77]) -> [usize; 77] {
    let mut map = [0usize; 77];
    let n = field.band_centers_hz.len().min(HYBRID_BANDS);
    if n == 0 {
        return map;
    }
    for b in 0..77 {
        let mut best_idx = 0usize;
        let mut best_diff = f64::INFINITY;
        for i in 0..n {
            let diff = (field.band_centers_hz[i] - freqs[b]).abs();
            if diff < best_diff {
                best_diff = diff;
                best_idx = i;
            }
        }
        map[b] = best_idx;
    }
    map
}

fn eval_real_sh_horiz(order: usize, az_rad: f64, out: &mut [f64; SH_TERMS]) -> usize {
    out.fill(0.0);
    let max_l = order.saturating_sub(1);
    let mut idx = 0usize;
    for l in 0..=max_l {
        for m in -(l as isize)..=(l as isize) {
            if idx >= SH_TERMS {
                return idx;
            }
            let am = m.unsigned_abs();
            let val = if (l + am) % 2 != 0 {
                0.0
            } else {
                let mut fact_num = 1.0f64;
                for k in 1..=(l - am) {
                    fact_num *= k as f64;
                }
                let mut fact_den = 1.0f64;
                for k in 1..=(l + am) {
                    fact_den *= k as f64;
                }
                let norm = ((2 * l + 1) as f64 / (4.0 * PI) * (fact_num / fact_den)).sqrt();
                let half = (l - am) / 2;
                let mut p_lm = 1.0f64;
                for k in 1..=(l + am) {
                    if k % 2 == 1 {
                        p_lm *= k as f64;
                    }
                }
                for k in 1..=half {
                    p_lm /= (2 * k) as f64;
                }
                if (half + am) % 2 == 1 {
                    p_lm = -p_lm;
                }
                let ang = (am as f64) * az_rad;
                if m == 0 {
                    norm * p_lm
                } else if m > 0 {
                    std::f64::consts::SQRT_2 * norm * p_lm * ang.cos()
                } else {
                    std::f64::consts::SQRT_2 * norm * p_lm * ang.sin()
                }
            };
            out[idx] = val;
            idx += 1;
        }
    }
    idx
}

fn jochrtf_frontal_mag(field: &Field, band_map: &[usize; 77]) -> [[f64; 77]; 2] {
    let order = field.order.max(1) as usize;
    let mut sh_l = [0.0f64; SH_TERMS];
    let mut sh_r = [0.0f64; SH_TERMS];
    let n_sh = eval_real_sh_horiz(order, 30.0_f64.to_radians(), &mut sh_l)
        .min(eval_real_sh_horiz(order, -30.0_f64.to_radians(), &mut sh_r));
    let mut mag = [[1.0f64; 77]; 2];
    for e in 0..2 {
        for b in 0..77 {
            let fb = band_map[b];
            let (mut re_l, mut im_l, mut re_r, mut im_r) = (0.0, 0.0, 0.0, 0.0);
            let mut diff_sq = 0.0f64;
            for sh in 0..n_sh {
                let idx = ((sh * 2 + e) * HYBRID_BANDS + fb) * 2;
                if idx + 1 < field.coefficients.len() {
                    let cr = field.coefficients[idx];
                    let ci = field.coefficients[idx + 1];
                    re_l += sh_l[sh] * cr;
                    im_l += sh_l[sh] * ci;
                    re_r += sh_r[sh] * cr;
                    im_r += sh_r[sh] * ci;
                    diff_sq += cr * cr + ci * ci;
                }
            }
            let front_m = (0.5 * (re_l * re_l + im_l * im_l + re_r * re_r + im_r * im_r)).sqrt();
            let diff_m = diff_sq.sqrt();
            mag[e][b] = if diff_m > 1e-6 {
                front_m / diff_m
            } else {
                1.0
            };
        }
    }
    mag
}

fn build_hrtf_from_jochrtf(bytes: &[u8]) -> Result<ImsHrtfData, String> {
    let freqs = ims_band_centers_hz();
    let target = load_jochrtf(bytes).map_err(|e| e.to_string())?;
    let target_map = nearest_jochrtf_bands(&target, &freqs);
    let target_mag = jochrtf_frontal_mag(&target, &target_map);

    let direct_eq = crate::embedded_hrtf::lookup_embedded_hrtf(None)
        .and_then(|(_, ref_bytes)| load_jochrtf(ref_bytes).ok())
        .map(|ref_field| {
            let ref_map = nearest_jochrtf_bands(&ref_field, &freqs);
            let ref_mag = jochrtf_frontal_mag(&ref_field, &ref_map);
            build_direct_eq(&target_mag, &ref_mag)
        })
        .unwrap_or_else(|| {
            let mut ref_cfg =
                BinauralConfig::builtin(BuiltinHrtf::SadieD2Kemar, "7.1.4".to_string());
            ref_cfg.lfe_policy = BinauralLfePolicy::EqualPowerDualMono;
            match extract_sofa_spectra(&ref_cfg, &freqs) {
                Ok((ref_mag, _, _, _, _)) => build_direct_eq(&target_mag, &ref_mag),
                Err(_) => [1.0f64; 154],
            }
        });

    let n_sh = ((target.order.max(1) as usize) * (target.order.max(1) as usize))
        .min(SH_TERMS)
        .min(4);
    const TETRA: [[f64; 4]; 4] = [
        [1.0, 1.0, 1.0, 1.0],
        [1.0, -1.0, -1.0, 1.0],
        [1.0, -1.0, 1.0, -1.0],
        [1.0, 1.0, -1.0, -1.0],
    ];
    let mut room_re = [0.0f64; 512];
    let mut room_im = [0.0f64; 512];
    for e in 0..2 {
        for j in 0..4 {
            for h in 0..64 {
                let fb = target_map[h];
                let mut re = 0.0f64;
                let mut im = 0.0f64;
                for sh in 0..n_sh {
                    let idx = ((sh * 2 + e) * HYBRID_BANDS + fb) * 2;
                    if idx + 1 < target.coefficients.len() {
                        let w = TETRA[j][sh];
                        re += w * target.coefficients[idx];
                        im += w * target.coefficients[idx + 1];
                    }
                }
                room_re[(e * 4 + j) * 64 + h] = re;
                room_im[(e * 4 + j) * 64 + h] = im;
            }
        }
    }

    Ok(ImsHrtfData {
        room_output_re: room_re,
        room_output_im: room_im,
        has_room_output: n_sh > 0,
        direct_eq,
        taps: HYBRID_BANDS as u32,
    })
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
        ensure_reference_room();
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
        ensure_reference_room();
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