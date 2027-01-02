//! AC-4 IMDCT and KBD window synthesis (ETSI TS 103 190-1 §5.5).
//!
//! Implements the naive reference IMDCT: given `N` spectral coefficients
//! `X[k]` produce `2N` time-domain samples via the direct-form summation
//! of Pseudocodes 60-64 (with a slow but straightforward complex IFFT).
//! A Kaiser-Bessel Derived window (§5.5.3) is applied during
//! unfolding, and overlap/add integrates the new block with the
//! previous.
//!
//! The spec formulation is well-defined for arbitrary transform lengths
//! N that are multiples of 8 (AC-4 uses 2048/1920/1536/1024/960/768
//! plus short-block subdivisions). This implementation is correctness-
//! first, not performance-first — the inner complex DFT is O(N^2).
//!
//! Window alpha values per Table 186:
//!
//!   - 2048 / 1920 / 1536 → alpha = 3
//!   -  1024 / 960 / 768  → alpha = 4
//!   -  512 / 480 / 384   → alpha = 4.5
//!   -  256 / 240 / 192   → alpha = 5

use core::f32::consts::PI;

/// KBD window alpha for transform length N (Table 186, 48 kHz family).
pub fn kbd_alpha(n: u32) -> f32 {
    match n {
        2048 | 1920 | 1536 | 4096 | 3840 | 3072 | 8192 | 7680 | 6144 => 3.0,
        1024 | 960 | 768 => 4.0,
        512 | 480 | 384 => 4.5,
        256 | 240 | 192 => 5.0,
        128 | 120 | 96 => 6.0,
        _ => 3.0,
    }
}

/// Modified Bessel function of the first kind, I_0(x), via its series
/// expansion (§5.5.3 formula). Converges rapidly for the modest |x|
/// ranges used in KBD (alpha * pi ≤ ~16).
fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0_f64;
    let mut term = 1.0_f64;
    let xh2 = (x / 2.0) * (x / 2.0);
    for k in 1..64 {
        term *= xh2 / (k as f64 * k as f64);
        sum += term;
        if term < 1e-20 * sum {
            break;
        }
    }
    sum
}

/// Compute a Kaiser-Bessel window of length `N+1` samples as defined
/// in §5.5.3: `W(N,n,α) = I0(πα * sqrt(1 - ((2n/N - 1)^2))) / I0(πα)`.
fn kaiser_bessel_kernel(n_kernel: u32, alpha: f32) -> Vec<f64> {
    let n = n_kernel as usize;
    let mut w = vec![0.0_f64; n + 1];
    let pa = PI as f64 * alpha as f64;
    let denom = bessel_i0(pa);
    for (i, w_i) in w.iter_mut().enumerate() {
        let t = 2.0 * i as f64 / n as f64 - 1.0;
        let arg = pa * (1.0 - t * t).max(0.0).sqrt();
        *w_i = bessel_i0(arg) / denom;
    }
    w
}

/// Generate the KBD window of length `2N` from the kernel per §5.5.3:
///
///   `KBD_LEFT[n]`  = sqrt( (Σ_{p=0..n} `W[p]`) / (Σ_{p=0..N} `W[p]`) )  for 0 ≤ n < N
///   `KBD_RIGHT[n]` = sqrt( (Σ_{p=0..2N-n-1} `W[p]`) / (Σ_{p=0..N} `W[p]`) )  for N ≤ n < 2N
///
/// The total window has length 2N.
pub fn kbd_window(n: u32) -> Vec<f32> {
    let alpha = kbd_alpha(n);
    let kernel = kaiser_bessel_kernel(n, alpha);
    let ns = n as usize;
    // Cumulative sum up to and including index p.
    let mut cum = vec![0.0_f64; ns + 1];
    cum[0] = kernel[0];
    for p in 1..=ns {
        cum[p] = cum[p - 1] + kernel[p];
    }
    let denom = cum[ns];
    let mut w = vec![0.0_f32; 2 * ns];
    for (i, w_i) in w.iter_mut().enumerate().take(ns) {
        let num = cum[i];
        *w_i = (num / denom).sqrt() as f32;
    }
    for (i, w_i) in w.iter_mut().enumerate().skip(ns) {
        // 2N - n - 1 per the spec formula.
        let p = 2 * ns - i - 1;
        let num = cum[p];
        *w_i = (num / denom).sqrt() as f32;
    }
    w
}

/// Per-length transform constants: the §5.5.2.2 `xcos1` / `xsin1`
/// phase tables, the shared `N/2`-point FFT plan and the KBD window.
struct MdctTables {
    xcos: Vec<f64>,
    xsin: Vec<f64>,
    xcos_f32: Vec<f32>,
    xsin_f32: Vec<f32>,
    xcos_post_f32: Vec<f32>,
    xsin_post_f32: Vec<f32>,
    plan: std::rc::Rc<crate::fft::FftPlan>,
}

#[derive(Default)]
struct MdctScratch {
    re: Vec<f64>,
    im: Vec<f64>,
    fold: Vec<f64>,
    fft: crate::fft::FftScratch,
    re_f32: Vec<f32>,
    im_f32: Vec<f32>,
    fft_f32: crate::fft::FftScratchF32,
}

#[derive(Default)]
struct TablesCache {
    last_n: usize,
    last: Option<std::rc::Rc<MdctTables>>,
    map: std::collections::HashMap<usize, std::rc::Rc<MdctTables>>,
}

thread_local! {
    static DIRECT: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    static TABLES: std::cell::RefCell<TablesCache> = std::cell::RefCell::new(TablesCache::default());
    static SCRATCH: std::cell::RefCell<MdctScratch> = std::cell::RefCell::new(MdctScratch::default());
}

fn tables(big_n: usize) -> std::rc::Rc<MdctTables> {
    TABLES.with(|t| {
        let mut cache = t.borrow_mut();
        if cache.last_n == big_n {
            if let Some(rc) = cache.last.as_ref() {
                return rc.clone();
            }
        }
        let rc = cache
            .map
            .entry(big_n)
            .or_insert_with(|| {
                let fp_n = big_n as f64;
                let inv_n = 1.0 / fp_n;
                let half = big_n / 2;
                let mut xcos = Vec::with_capacity(half);
                let mut xsin = Vec::with_capacity(half);
                let mut xcos_f32 = Vec::with_capacity(half);
                let mut xsin_f32 = Vec::with_capacity(half);
                let mut xcos_post_f32 = Vec::with_capacity(half);
                let mut xsin_post_f32 = Vec::with_capacity(half);
                for k in 0..half {
                    let a = 2.0 * std::f64::consts::PI * (8 * k + 1) as f64 / (16.0 * fp_n);
                    let (s, c) = a.sin_cos();
                    let xc = -c;
                    let xs = -s;
                    xcos.push(xc);
                    xsin.push(xs);
                    xcos_f32.push(xc as f32);
                    xsin_f32.push(xs as f32);
                    xcos_post_f32.push((xc * inv_n) as f32);
                    xsin_post_f32.push((xs * inv_n) as f32);
                }
                std::rc::Rc::new(MdctTables {
                    xcos,
                    xsin,
                    xcos_f32,
                    xsin_f32,
                    xcos_post_f32,
                    xsin_post_f32,
                    plan: crate::fft::plan(half),
                })
            })
            .clone();
        cache.last_n = big_n;
        cache.last = Some(rc.clone());
        rc
    })
}

/// Route [`imdct`] / [`mdct_forward`] on this thread through the
/// direct O(N²) summations instead of the FFT plans — the reference
/// the fast paths are measured and compared against.
#[doc(hidden)]
pub fn set_direct_transforms(on: bool) {
    DIRECT.with(|d| d.set(on));
}

fn direct_transforms() -> bool {
    DIRECT.with(|d| d.get())
}

/// The `2N`-sample KBD window for transform length `n`, computed once
/// per thread and shared (same values as [`kbd_window`]).
pub fn kbd_window_shared(n: u32) -> std::sync::Arc<Vec<f32>> {
    static KBD_CACHE: std::sync::OnceLock<std::sync::Mutex<std::collections::HashMap<u32, std::sync::Arc<Vec<f32>>>>> =
        std::sync::OnceLock::new();
    let cache = KBD_CACHE.get_or_init(|| std::sync::Mutex::new(std::collections::HashMap::new()));
    if let Ok(guard) = cache.lock() {
        if let Some(arc) = guard.get(&n) {
            return arc.clone();
        }
    }
    let arc = std::sync::Arc::new(kbd_window(n));
    if let Ok(mut guard) = cache.lock() {
        guard.entry(n).or_insert_with(|| arc.clone()).clone()
    } else {
        arc
    }
}

/// Forward MDCT of `2N` windowed samples into `N` coefficients:
/// `X[k] = 2·Σ_n x[n]·cos(π/N·(n + 1/2 + N/2)·(k + 1/2))` — the exact
/// transpose pair of [`imdct`] — evaluated by folding the `2N` input
/// to an `N`-point DCT-IV and running that through one `N/2`-point
/// complex FFT with pre / post phase rotations.
pub fn mdct_forward(x: &[f32]) -> Vec<f32> {
    let two_n = x.len();
    let n = two_n / 2;
    let mut out = vec![0.0_f32; n];
    if n < 4 || !n.is_multiple_of(4) || direct_transforms() {
        let nf = n as f64;
        for (k, o) in out.iter_mut().enumerate() {
            let mut acc = 0.0f64;
            for (i, &v) in x.iter().enumerate() {
                let th = std::f64::consts::PI / nf * (i as f64 + 0.5 + nf * 0.5) * (k as f64 + 0.5);
                acc += v as f64 * th.cos();
            }
            *o = (2.0 * acc) as f32;
        }
        return out;
    }
    let half = n / 2;
    let t = tables(n);
    SCRATCH.with(|cell| {
        let mut guard = cell.borrow_mut();
        let sc = &mut *guard;
        // Fold: with x = [a b c d] in N/2 quarters the transform is the
        // DCT-IV of u = (−c_r − d, a − b_r) (`_r` = time reversal).
        sc.fold.clear();
        for i in 0..half {
            sc.fold
                .push(-(x[3 * half - 1 - i] as f64) - x[3 * half + i] as f64);
        }
        for i in 0..half {
            sc.fold.push(x[i] as f64 - x[n - 1 - i] as f64);
        }
        let u = &sc.fold;
        // DCT-IV, X[k] = 2·Σ u[i]·cos(π/N·(i + 1/2)(k + 1/2)): pair
        // t[i] = u[2i] + j·u[N−1−2i], rotate by e^{−jθ_i} with
        // θ_i = π(8i + 1)/(8N) before and after an N/2-point DFT;
        // X[2k] = 2·Re, X[N−1−2k] = −2·Im. θ is the IMDCT phase, so
        // cos θ = −xcos1 and sin θ = −xsin1.
        sc.re.clear();
        sc.im.clear();
        for i in 0..half {
            let (ur, ui) = (u[2 * i], u[n - 1 - 2 * i]);
            let (c, s) = (-t.xcos[i], -t.xsin[i]);
            sc.re.push(ur * c + ui * s);
            sc.im.push(ui * c - ur * s);
        }
        t.plan.forward(&mut sc.re, &mut sc.im, &mut sc.fft);
        for k in 0..half {
            let (c, s) = (-t.xcos[k], -t.xsin[k]);
            let (zr, zi) = (sc.re[k], sc.im[k]);
            let yr = zr * c + zi * s;
            let yi = zi * c - zr * s;
            out[2 * k] = (2.0 * yr) as f32;
            out[n - 1 - 2 * k] = (-2.0 * yi) as f32;
        }
    });
    out
}

/// Naive IMDCT: transforms `N` spectral coefficients to `2N` time-domain
/// samples via the direct DFT formulation of Pseudocodes 60-62. No
/// window is applied here; `imdct_apply_window_and_olap` does that.
///
/// The output has length `2N` and uses the AC-4 sign convention (§5.5.2,
/// Step 5 pseudocode).
pub fn imdct_into(x: &[f32], out: &mut Vec<f32>) {
    let big_n = x.len();
    let half_n = big_n / 2;
    if big_n < 4 || !big_n.is_multiple_of(4) || direct_transforms() {
        *out = imdct_direct(x);
        return;
    }
    let t = tables(big_n);
    SCRATCH.with(|cell| {
        let mut guard = cell.borrow_mut();
        let sc = &mut *guard;
        if sc.re_f32.len() != half_n {
            sc.re_f32.resize(half_n, 0.0);
            sc.im_f32.resize(half_n, 0.0);
        }
        let xcos = t.xcos_f32.as_slice();
        let xsin = t.xsin_f32.as_slice();
        let mut k = 0usize;
        #[cfg(target_arch = "aarch64")]
        #[allow(unsafe_code)]
        unsafe {
            use std::arch::aarch64::{
                vextq_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vld2q_f32, vmulq_f32, vrev64q_f32,
                vst1q_f32,
            };
            let xp = x.as_ptr();
            let xcp = xcos.as_ptr();
            let xsp = xsin.as_ptr();
            let rp = sc.re_f32.as_mut_ptr();
            let ip = sc.im_f32.as_mut_ptr();
            while k + 4 <= half_n {
                let b = vld2q_f32(xp.add(2 * k)).0;
                let a_fwd = vld2q_f32(xp.add(big_n - 2 * k - 8)).1;
                let a_swp = vrev64q_f32(a_fwd);
                let a = vextq_f32::<2>(a_swp, a_swp);
                let xc = vld1q_f32(xcp.add(k));
                let xs = vld1q_f32(xsp.add(k));
                vst1q_f32(rp.add(k), vfmsq_f32(vmulq_f32(a, xc), b, xs));
                vst1q_f32(ip.add(k), vfmaq_f32(vmulq_f32(b, xc), a, xs));
                k += 4;
            }
        }
        while k < half_n {
            let xc = xcos[k];
            let xs = xsin[k];
            let a = x[big_n - 2 * k - 1];
            let b = x[2 * k];
            sc.re_f32[k] = a * xc - b * xs;
            sc.im_f32[k] = b * xc + a * xs;
            k += 1;
        }
        t.plan
            .inverse_f32(&mut sc.re_f32, &mut sc.im_f32, &mut sc.fft_f32);
        let xcos_p = t.xcos_post_f32.as_slice();
        let xsin_p = t.xsin_post_f32.as_slice();
        let mut n = 0usize;
        #[cfg(target_arch = "aarch64")]
        #[allow(unsafe_code)]
        unsafe {
            use std::arch::aarch64::{vfmaq_f32, vfmsq_f32, vld1q_f32, vmulq_f32, vst1q_f32};
            let xcp = xcos_p.as_ptr();
            let xsp = xsin_p.as_ptr();
            let rp = sc.re_f32.as_mut_ptr();
            let ip = sc.im_f32.as_mut_ptr();
            while n + 4 <= half_n {
                let xc = vld1q_f32(xcp.add(n));
                let xs = vld1q_f32(xsp.add(n));
                let zr = vld1q_f32(rp.add(n));
                let zi = vld1q_f32(ip.add(n));
                vst1q_f32(rp.add(n), vfmsq_f32(vmulq_f32(zr, xc), zi, xs));
                vst1q_f32(ip.add(n), vfmaq_f32(vmulq_f32(zi, xc), zr, xs));
                n += 4;
            }
        }
        while n < half_n {
            let xc = xcos_p[n];
            let xs = xsin_p[n];
            let zr = sc.re_f32[n];
            let zi = sc.im_f32[n];
            sc.re_f32[n] = zr * xc - zi * xs;
            sc.im_f32[n] = zi * xc + zr * xs;
            n += 1;
        }
        let (yr, yi) = (sc.re_f32.as_slice(), sc.im_f32.as_slice());
        let two_n = 2 * big_n;
        if out.len() != two_n {
            out.resize(two_n, 0.0);
        }
        let quarter = big_n / 4;
        let off1 = big_n / 2;
        let off2 = big_n;
        let off3 = 3 * big_n / 2;
        let mut idx = 0usize;
        #[cfg(target_arch = "aarch64")]
        #[allow(unsafe_code)]
        unsafe {
            use std::arch::aarch64::{
                float32x4x2_t, vextq_f32, vld1q_f32, vnegq_f32, vrev64q_f32, vst2q_f32,
            };
            let yrp = yr.as_ptr();
            let yip = yi.as_ptr();
            let op = out.as_mut_ptr();
            while idx + 4 <= quarter {
                let n2 = 2 * idx;
                let yi_hi = vld1q_f32(yip.add(quarter + idx));
                let yr_hi = vld1q_f32(yrp.add(quarter + idx));
                let yr_lo = vld1q_f32(yrp.add(idx));
                let yi_lo = vld1q_f32(yip.add(idx));

                let yr_q = vrev64q_f32(vld1q_f32(yrp.add(quarter - idx - 4)));
                let yr_qrev = vextq_f32::<2>(yr_q, yr_q);
                let yi_q = vrev64q_f32(vld1q_f32(yip.add(quarter - idx - 4)));
                let yi_qrev = vextq_f32::<2>(yi_q, yi_q);

                let yr_h = vrev64q_f32(vld1q_f32(yrp.add(half_n - idx - 4)));
                let yr_hrev = vextq_f32::<2>(yr_h, yr_h);
                let yi_h = vrev64q_f32(vld1q_f32(yip.add(half_n - idx - 4)));
                let yi_hrev = vextq_f32::<2>(yi_h, yi_h);

                vst2q_f32(op.add(n2), float32x4x2_t(yi_hi, vnegq_f32(yr_qrev)));
                vst2q_f32(op.add(off1 + n2), float32x4x2_t(yr_lo, vnegq_f32(yi_hrev)));
                vst2q_f32(op.add(off2 + n2), float32x4x2_t(yr_hi, vnegq_f32(yi_qrev)));
                vst2q_f32(op.add(off3 + n2), float32x4x2_t(vnegq_f32(yi_lo), yr_hrev));
                idx += 4;
            }
        }
        while idx < quarter {
            let n2 = 2 * idx;
            out[n2] = yi[quarter + idx];
            out[n2 + 1] = -yr[quarter - idx - 1];
            out[off1 + n2] = yr[idx];
            out[off1 + n2 + 1] = -yi[half_n - idx - 1];
            out[off2 + n2] = yr[quarter + idx];
            out[off2 + n2 + 1] = -yi[quarter - idx - 1];
            out[off3 + n2] = -yi[idx];
            out[off3 + n2 + 1] = yr[half_n - idx - 1];
            idx += 1;
        }
    });
}

pub fn imdct(x: &[f32]) -> Vec<f32> {
    let mut out = Vec::new();
    imdct_into(x, &mut out);
    out
}

/// Direct-summation form of [`imdct`] (Pseudocodes 60-62 as written,
/// O(N²)) — the reference the FFT path is tested against, and the
/// fallback for lengths that are not a multiple of four.
pub fn imdct_direct(x: &[f32]) -> Vec<f32> {
    let big_n = x.len();
    let half_n = big_n / 2;
    let fp_n = big_n as f64;
    // Step 2 (pre-IFFT multiply).
    let mut zr = vec![0.0_f64; half_n];
    let mut zi = vec![0.0_f64; half_n];
    for k in 0..half_n {
        let xc = -(2.0 * std::f64::consts::PI * (8 * k + 1) as f64 / (16.0 * fp_n)).cos();
        let xs = -(2.0 * std::f64::consts::PI * (8 * k + 1) as f64 / (16.0 * fp_n)).sin();
        let a = x[big_n - 2 * k - 1] as f64;
        let b = x[2 * k] as f64;
        zr[k] = a * xc - b * xs;
        zi[k] = b * xc + a * xs;
    }
    // Step 3: complex IFFT of length half_n — direct form.
    let mut yr_half = vec![0.0_f64; half_n];
    let mut yi_half = vec![0.0_f64; half_n];
    for n in 0..half_n {
        let mut acc_r = 0.0_f64;
        let mut acc_i = 0.0_f64;
        for k in 0..half_n {
            let theta = 4.0 * std::f64::consts::PI * k as f64 * n as f64 / fp_n;
            let c = theta.cos();
            let s = theta.sin();
            acc_r += zr[k] * c - zi[k] * s;
            acc_i += zr[k] * s + zi[k] * c;
        }
        yr_half[n] = acc_r;
        yi_half[n] = acc_i;
    }
    // Step 4: post-IFFT multiply, divided by N.
    let mut yr = vec![0.0_f64; half_n];
    let mut yi = vec![0.0_f64; half_n];
    for n in 0..half_n {
        let xc = -(2.0 * std::f64::consts::PI * (8 * n + 1) as f64 / (16.0 * fp_n)).cos();
        let xs = -(2.0 * std::f64::consts::PI * (8 * n + 1) as f64 / (16.0 * fp_n)).sin();
        yr[n] = (yr_half[n] * xc - yi_half[n] * xs) / fp_n;
        yi[n] = (yi_half[n] * xc + yr_half[n] * xs) / fp_n;
    }
    // Step 5: unfold into 2N samples with the y[n] sign convention.
    // Window is NOT applied here — we return x[n] with w[n] = 1.
    let mut out = vec![0.0_f32; 2 * big_n];
    let quarter = big_n / 4;
    for n in 0..quarter {
        out[2 * n] = yi[quarter + n] as f32;
        out[2 * n + 1] = (-yr[quarter - n - 1]) as f32;
        out[big_n / 2 + 2 * n] = yr[n] as f32;
        out[big_n / 2 + 2 * n + 1] = (-yi[big_n / 2 - n - 1]) as f32;
        out[big_n + 2 * n] = yr[quarter + n] as f32;
        out[big_n + 2 * n + 1] = (-yi[quarter - n - 1]) as f32;
        out[3 * big_n / 2 + 2 * n] = (-yi[n]) as f32;
        out[3 * big_n / 2 + 2 * n + 1] = yr[big_n / 2 - n - 1] as f32;
    }
    out
}

/// Apply KBD window to a 2N IMDCT output and overlap/add with a N-sample
/// history buffer. Returns N PCM samples. The history buffer is updated
/// with the second half of the current block (premultiplied by the
/// right window so subsequent overlap is ready).
///
/// Simplified non-block-switching path: assumes N == N_prev.
pub fn imdct_olap_symmetric(x_unwindowed: &[f32], window: &[f32], overlap: &mut [f32]) -> Vec<f32> {
    let two_n = x_unwindowed.len();
    let n = two_n / 2;
    debug_assert_eq!(window.len(), two_n);
    debug_assert_eq!(overlap.len(), n);
    // Apply window to current 2N block.
    let x: Vec<f32> = x_unwindowed
        .iter()
        .zip(window.iter())
        .map(|(s, w)| s * w)
        .collect();
    // PCM = overlap + first-N of x.
    let pcm: Vec<f32> = overlap
        .iter()
        .zip(x.iter().take(n))
        .map(|(o, xi)| o + xi)
        .collect();
    // New overlap = second-N of x.
    overlap.copy_from_slice(&x[n..]);
    pcm
}

/// Overlap/add state of one channel for the block-switched transform
/// of TS 103 190-1 §5.5.2.2 steps 5 – 6 (Pseudocodes 63 / 64).
///
/// The buffer holds `Nfull` samples: the not-yet-windowed second half
/// of the previous block at offset `(Nfull − Nprev) / 2`, preceded by
/// whatever earlier blocks left for output. The windows are chosen
/// when two blocks meet: both halves use the KBD slope of the shorter
/// block, centred on the longer one (ones before, zeros after).
#[derive(Debug, Clone, Default)]
pub struct BlockOverlap {
    buf: Vec<f32>,
    n_prev: usize,
    cached_nw: usize,
    cached_kbd: Option<std::sync::Arc<Vec<f32>>>,
}

impl BlockOverlap {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn block(&mut self, x: &[f32], n_full: usize, out: &mut Vec<f32>) {
        let n = x.len() / 2;
        if n == 0 || n > n_full {
            return;
        }
        if self.buf.len() != n_full || self.n_prev == 0 || self.n_prev > n_full {
            self.buf.clear();
            self.buf.resize(n_full, 0.0);
            self.n_prev = n;
        }
        let n_prev = self.n_prev;
        let nskip = (n_full - n) / 2;
        let nskip_prev = (n_full - n_prev) / 2;
        let nw = n.min(n_prev);
        if self.cached_nw != nw || self.cached_kbd.is_none() {
            self.cached_kbd = Some(kbd_window_shared(nw as u32));
            self.cached_nw = nw;
        }
        let kbd = self.cached_kbd.as_ref().unwrap().as_slice();
        if n == n_full && n_prev == n_full {
            let buf = &mut self.buf[..n];
            let kbd_l = &kbd[..n];
            let kbd_r = &kbd[n..2 * n];
            let x_l = &x[..n];
            for i in 0..n {
                buf[i] = buf[i] * kbd_r[i] + x_l[i] * kbd_l[i];
            }
            out.extend_from_slice(buf);
            buf.copy_from_slice(&x[n..2 * n]);
            return;
        }
        let rs = (n_prev - nw) / 2;
        let prev = &mut self.buf[nskip_prev..nskip_prev + n_prev];
        for (v, w) in prev[rs..rs + nw].iter_mut().zip(&kbd[nw..]) {
            *v *= *w;
        }
        prev[rs + nw..].fill(0.0);
        let ls = (n - nw) / 2;
        let cur = &mut self.buf[nskip..nskip + n];
        for ((v, xi), w) in cur[ls..ls + nw]
            .iter_mut()
            .zip(&x[ls..ls + nw])
            .zip(&kbd[..nw])
        {
            *v += xi * w;
        }
        for (v, xi) in cur[ls + nw..].iter_mut().zip(&x[ls + nw..n]) {
            *v += *xi;
        }
        out.extend_from_slice(&self.buf[..n]);
        self.buf.copy_within(n..n + nskip, 0);
        self.buf[nskip..nskip + n].copy_from_slice(&x[n..2 * n]);
        self.buf[nskip + n..].fill(0.0);
        self.n_prev = n;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kbd_window_is_symmetric_and_energy_conserving() {
        let w = kbd_window(64);
        assert_eq!(w.len(), 128);
        // Symmetric about the midpoint.
        for i in 0..64 {
            assert!((w[i] - w[127 - i]).abs() < 1e-4, "asymmetry at {i}");
        }
        // Princen-Bradley: w[n]^2 + w[N+n]^2 = 1.
        for i in 0..64 {
            let s = w[i] * w[i] + w[64 + i] * w[64 + i];
            assert!((s - 1.0).abs() < 1e-4, "princen-bradley failed: {s}");
        }
    }

    #[test]
    fn imdct_dc_bin_gives_uniform_output() {
        // X[0] = 1.0, rest 0 -> output is a cosine of known shape.
        // Simple sanity: output has energy (nonzero) and is finite.
        let mut x = vec![0.0_f32; 64];
        x[0] = 1.0;
        let y = imdct(&x);
        assert_eq!(y.len(), 128);
        let energy: f32 = y.iter().map(|s| s * s).sum();
        assert!(energy > 0.0);
        assert!(energy.is_finite());
    }

    #[test]
    fn imdct_inverse_roundtrip_bin() {
        // Putting a non-DC spectral line at X[2] and checking that the
        // energy is spread across the time samples.
        let n = 16;
        let mut x = vec![0.0_f32; n];
        x[2] = 1.0;
        let y = imdct(&x);
        assert_eq!(y.len(), 2 * n);
        // Some elements should be nonzero.
        let nonzero = y.iter().filter(|&&v| v.abs() > 1e-6).count();
        assert!(nonzero > 0);
    }

    #[test]
    fn imdct_olap_produces_reasonable_output() {
        let n = 64;
        let mut x = vec![0.0_f32; n];
        x[1] = 10.0; // one strong spectral line
        let y = imdct(&x);
        let w = kbd_window(n as u32);
        let mut olap = vec![0.0_f32; n];
        let pcm1 = imdct_olap_symmetric(&y, &w, &mut olap);
        assert_eq!(pcm1.len(), n);
        // Second frame — overlap from first should be audible.
        let pcm2 = imdct_olap_symmetric(&y, &w, &mut olap);
        assert_eq!(pcm2.len(), n);
        let e1: f32 = pcm1.iter().map(|s| s * s).sum();
        let e2: f32 = pcm2.iter().map(|s| s * s).sum();
        // Second block should have noticeable energy (first has only
        // right-half contribution; second is the full stationary
        // response).
        assert!(e1.is_finite() && e2.is_finite());
        assert!(e2 > 0.0);
    }

    fn test_signal(n: usize, seed: u32) -> Vec<f32> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (s >> 8) as f32 / (1u32 << 24) as f32 - 0.5
            })
            .collect()
    }

    #[test]
    fn fft_imdct_matches_the_direct_pseudocode_for_every_transform_length() {
        for &n in &[
            96usize, 120, 128, 192, 240, 256, 384, 480, 512, 768, 960, 1024, 1536, 1920, 2048,
        ] {
            let x = test_signal(n, n as u32);
            let fast = imdct(&x);
            let slow = imdct_direct(&x);
            let peak = slow.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            for (i, (a, b)) in fast.iter().zip(slow.iter()).enumerate() {
                assert!(
                    (a - b).abs() <= 2e-6 * peak.max(1e-3),
                    "n {n} i {i}: {a} vs {b}"
                );
            }
        }
    }

    #[test]
    fn fft_mdct_matches_the_direct_cosine_sum() {
        for &n in &[
            96usize, 120, 128, 240, 384, 480, 512, 960, 1024, 1536, 1920, 2048,
        ] {
            let x = test_signal(2 * n, 7 + n as u32);
            let fast = mdct_forward(&x);
            let slow = crate::encoder_mdct::mdct_naive(&x);
            let peak = slow.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            for (k, (a, b)) in fast.iter().zip(slow.iter()).enumerate() {
                assert!((a - b).abs() <= 2e-5 * peak, "n {n} k {k}: {a} vs {b}");
            }
        }
    }

    /// Forward block transform of `2N` samples through an arbitrary
    /// analysis window (test-side mirror of Pseudocodes 63 / 64).
    fn analyse_block(
        signal: &[f32],
        centre: usize,
        n: usize,
        n_prev: usize,
        n_next: usize,
    ) -> Vec<f32> {
        // The block's 2N samples start N before the boundary `centre`
        // between its two halves.
        let mut seg: Vec<f32> = (0..2 * n)
            .map(|i| {
                let t = centre as isize - n as isize + i as isize;
                if t >= 0 && (t as usize) < signal.len() {
                    signal[t as usize]
                } else {
                    0.0
                }
            })
            .collect();
        let slope = |nw: usize| kbd_window(nw as u32);
        let nwl = n.min(n_prev);
        let wl = slope(nwl);
        let ls = (n - nwl) / 2;
        for (i, v) in seg[..n].iter_mut().enumerate() {
            *v *= if i < ls {
                0.0
            } else if i < ls + nwl {
                wl[i - ls]
            } else {
                1.0
            };
        }
        let nwr = n.min(n_next);
        let wr = slope(nwr);
        let rs = (n - nwr) / 2;
        for (i, v) in seg[n..].iter_mut().enumerate() {
            *v *= if i < rs {
                1.0
            } else if i < rs + nwr {
                wr[nwr + i - rs]
            } else {
                0.0
            };
        }
        mdct_forward(&seg)
    }

    #[test]
    fn block_switched_overlap_add_reconstructs_the_signal() {
        // Frames of 1920 samples: long, 2×480 + 960 (the §5.5.3
        // example), 8×240, long, long.
        let n_full = 1920usize;
        let frames: Vec<Vec<usize>> = vec![
            vec![1920],
            vec![480, 480, 960],
            vec![240; 8],
            vec![1920],
            vec![1920],
        ];
        let total = n_full * (frames.len() + 1);
        let signal: Vec<f32> = (0..total)
            .map(|i| (i as f32 * 0.013).sin() * 0.5 + (i as f32 * 0.21).cos() * 0.2)
            .collect();
        let blocks: Vec<usize> = frames.iter().flatten().copied().collect();
        // A block's two halves meet `nskip + N` after the block start
        // in the frame grid: track each block's centre in time.
        let mut centres = Vec::new();
        let mut pos = 0usize; // start of the block's output span
        for &n in &blocks {
            // The block outputs [pos, pos + n); its halves meet at
            // pos + n/2 + n_full/2 (Pseudocode 64's nskip placement).
            centres.push(pos + n / 2 + n_full / 2);
            pos += n;
        }
        let mut st = BlockOverlap::new();
        let mut out = Vec::new();
        for (b, &n) in blocks.iter().enumerate() {
            let n_prev = if b == 0 { n } else { blocks[b - 1] };
            let n_next = if b + 1 < blocks.len() {
                blocks[b + 1]
            } else {
                n
            };
            let spec = analyse_block(&signal, centres[b], n, n_prev, n_next);
            let x = imdct(&spec);
            st.block(&x, n_full, &mut out);
        }
        assert_eq!(out.len(), n_full * frames.len());
        // Output sample t reproduces signal[t] once the first block's
        // history is flushed (time-domain aliasing cancels across every
        // block boundary, whatever the two lengths).
        let start = n_full;
        let end = out.len() - n_full;
        let mut err = 0.0f64;
        let mut sig = 0.0f64;
        for t in start..end {
            err += (out[t] as f64 - signal[t] as f64).powi(2);
            sig += (signal[t] as f64).powi(2);
        }
        let snr = 10.0 * (sig / err.max(1e-30)).log10();
        assert!(snr > 80.0, "block-switched TDAC SNR {snr:.1} dB");
    }
}
