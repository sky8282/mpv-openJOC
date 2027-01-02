//! Binaural rendering of the 16 reconstructed channels.
//!
//! A port of the reference SOFA/compiled-field renderer: a 64-band QMF analysis,
//! a 77-band hybrid analysis, a fifth-order ACN/N3D real spherical-harmonic
//! evaluation of the HRTF field per path, six first-order image sources, a shared
//! unitary FDN late room, a 120-180 Hz LFE low-pass and the 961-sample latency
//! compensation.  All arithmetic is float64 and keeps the reference's term order.

use crate::jochrtf::{Field, Kernels};
use crate::{Error, ErrorKind, Result};

use std::f64::consts::PI;
const CHANNELS: usize = 16;
const HOP: usize = 64;
const QMF: usize = 64;
const HYBRID: usize = 77;
const HYBRID_PAD: usize = 80;
const RANK: usize = 4;
const LATENCY: usize = 961;
const ORDER: usize = 5;
const TERMS: usize = (ORDER + 1) * (ORDER + 1);
const EARLY_HISTORY: usize = 256;
const TRANSITION_SLOTS: usize = 8;
const SAMPLE_RATE: f64 = 48000.0;
const FFT_SIZE: usize = 128;
const MAX_BLOCK_SAMPLES: usize = 512;
const MAX_SLOTS: usize = MAX_BLOCK_SAMPLES / HOP;

const DISTANCE_M: [f64; 3] = [1.00000465, 2.19327927, 6.40177584];
const MINIMUM_DISTANCE: f64 = 0.10;
const COUPLING: f64 = 0.01318359375;
const ROOM_CALIBRATION: f64 = 1.4;
const LATE_SEND: [f64; 3] = [0.06, 0.16, 0.28];
const AIR: f64 = 0.002;

#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

#[cfg(not(target_arch = "aarch64"))]
const PERM16: [usize; 16] = [0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15];

struct Fft64Tables {
    #[cfg_attr(target_arch = "aarch64", allow(dead_code))]
    tw_re: [f32; 64],
    #[cfg_attr(target_arch = "aarch64", allow(dead_code))]
    tw_im: [f32; 64],
    s2_w1_re: [f32; 4],
    s2_w1_im: [f32; 4],
    s2_w2_re: [f32; 4],
    s2_w2_im: [f32; 4],
    s2_w3_re: [f32; 4],
    s2_w3_im: [f32; 4],
    s3_w1_re: [f32; 16],
    s3_w1_im: [f32; 16],
    s3_w2_re: [f32; 16],
    s3_w2_im: [f32; 16],
    s3_w3_re: [f32; 16],
    s3_w3_im: [f32; 16],
}

impl Fft64Tables {
    fn new() -> Self {
        let mut tw_re = [0.0f32; 64];
        let mut tw_im = [0.0f32; 64];
        for k in 0..64 {
            let a = -2.0 * PI * k as f64 / 64.0;
            let (s, c) = a.sin_cos();
            tw_re[k] = c as f32;
            tw_im[k] = s as f32;
        }
        let mut s2_w1_re = [0.0f32; 4];
        let mut s2_w1_im = [0.0f32; 4];
        let mut s2_w2_re = [0.0f32; 4];
        let mut s2_w2_im = [0.0f32; 4];
        let mut s2_w3_re = [0.0f32; 4];
        let mut s2_w3_im = [0.0f32; 4];
        for k in 0..4 {
            s2_w1_re[k] = tw_re[k * 4];
            s2_w1_im[k] = tw_im[k * 4];
            s2_w2_re[k] = tw_re[k * 8];
            s2_w2_im[k] = tw_im[k * 8];
            s2_w3_re[k] = tw_re[k * 12];
            s2_w3_im[k] = tw_im[k * 12];
        }
        let mut s3_w1_re = [0.0f32; 16];
        let mut s3_w1_im = [0.0f32; 16];
        let mut s3_w2_re = [0.0f32; 16];
        let mut s3_w2_im = [0.0f32; 16];
        let mut s3_w3_re = [0.0f32; 16];
        let mut s3_w3_im = [0.0f32; 16];
        for k in 0..16 {
            s3_w1_re[k] = tw_re[k];
            s3_w1_im[k] = tw_im[k];
            s3_w2_re[k] = tw_re[k * 2];
            s3_w2_im[k] = tw_im[k * 2];
            s3_w3_re[k] = tw_re[k * 3];
            s3_w3_im[k] = tw_im[k * 3];
        }
        Self {
            tw_re,
            tw_im,
            s2_w1_re,
            s2_w1_im,
            s2_w2_re,
            s2_w2_im,
            s2_w3_re,
            s2_w3_im,
            s3_w1_re,
            s3_w1_im,
            s3_w2_re,
            s3_w2_im,
            s3_w3_re,
            s3_w3_im,
        }
    }
}

#[cfg(target_arch = "aarch64")]
#[allow(unsafe_code)]
#[inline]
unsafe fn fft64_fwd_radix4_neon(
    src_re: &[f32; 64],
    src_im: &[f32; 64],
    re: &mut [f32; 64],
    im: &mut [f32; 64],
    tables: &Fft64Tables,
) {
    use std::arch::aarch64::{
        vaddq_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vmulq_f32, vreinterpretq_f32_f64,
        vreinterpretq_f64_f32, vst1q_f32, vsubq_f32, vtrn1q_f32, vtrn2q_f32, vzip1q_f64,
        vzip2q_f64,
    };
    let sr = src_re.as_ptr();
    let si = src_im.as_ptr();
    let dr = re.as_mut_ptr();
    let di = im.as_mut_ptr();

    for g in 0..4usize {
        let rb = g * 4;
        let ar = vld1q_f32(sr.add(rb));
        let ai = vld1q_f32(si.add(rb));
        let br = vld1q_f32(sr.add(rb + 16));
        let bi = vld1q_f32(si.add(rb + 16));
        let cr = vld1q_f32(sr.add(rb + 32));
        let ci = vld1q_f32(si.add(rb + 32));
        let dr0 = vld1q_f32(sr.add(rb + 48));
        let di0 = vld1q_f32(si.add(rb + 48));

        let s0r = vaddq_f32(ar, cr);
        let s0i = vaddq_f32(ai, ci);
        let s1r = vsubq_f32(ar, cr);
        let s1i = vsubq_f32(ai, ci);
        let s2r = vaddq_f32(br, dr0);
        let s2i = vaddq_f32(bi, di0);
        let s3r = vsubq_f32(br, dr0);
        let s3i = vsubq_f32(bi, di0);

        let y0r = vaddq_f32(s0r, s2r);
        let y1r = vaddq_f32(s1r, s3i);
        let y2r = vsubq_f32(s0r, s2r);
        let y3r = vsubq_f32(s1r, s3i);

        let t0 = vtrn1q_f32(y0r, y1r);
        let t1 = vtrn2q_f32(y0r, y1r);
        let t2 = vtrn1q_f32(y2r, y3r);
        let t3 = vtrn2q_f32(y2r, y3r);
        vst1q_f32(
            dr.add(rb),
            vreinterpretq_f32_f64(vzip1q_f64(
                vreinterpretq_f64_f32(t0),
                vreinterpretq_f64_f32(t2),
            )),
        );
        vst1q_f32(
            dr.add(16 + rb),
            vreinterpretq_f32_f64(vzip1q_f64(
                vreinterpretq_f64_f32(t1),
                vreinterpretq_f64_f32(t3),
            )),
        );
        vst1q_f32(
            dr.add(32 + rb),
            vreinterpretq_f32_f64(vzip2q_f64(
                vreinterpretq_f64_f32(t0),
                vreinterpretq_f64_f32(t2),
            )),
        );
        vst1q_f32(
            dr.add(48 + rb),
            vreinterpretq_f32_f64(vzip2q_f64(
                vreinterpretq_f64_f32(t1),
                vreinterpretq_f64_f32(t3),
            )),
        );

        let y0i = vaddq_f32(s0i, s2i);
        let y1i = vsubq_f32(s1i, s3r);
        let y2i = vsubq_f32(s0i, s2i);
        let y3i = vaddq_f32(s1i, s3r);

        let u0 = vtrn1q_f32(y0i, y1i);
        let u1 = vtrn2q_f32(y0i, y1i);
        let u2 = vtrn1q_f32(y2i, y3i);
        let u3 = vtrn2q_f32(y2i, y3i);
        vst1q_f32(
            di.add(rb),
            vreinterpretq_f32_f64(vzip1q_f64(
                vreinterpretq_f64_f32(u0),
                vreinterpretq_f64_f32(u2),
            )),
        );
        vst1q_f32(
            di.add(16 + rb),
            vreinterpretq_f32_f64(vzip1q_f64(
                vreinterpretq_f64_f32(u1),
                vreinterpretq_f64_f32(u3),
            )),
        );
        vst1q_f32(
            di.add(32 + rb),
            vreinterpretq_f32_f64(vzip2q_f64(
                vreinterpretq_f64_f32(u0),
                vreinterpretq_f64_f32(u2),
            )),
        );
        vst1q_f32(
            di.add(48 + rb),
            vreinterpretq_f32_f64(vzip2q_f64(
                vreinterpretq_f64_f32(u1),
                vreinterpretq_f64_f32(u3),
            )),
        );
    }

    let w1r = vld1q_f32(tables.s2_w1_re.as_ptr());
    let w1i = vld1q_f32(tables.s2_w1_im.as_ptr());
    let w2r = vld1q_f32(tables.s2_w2_re.as_ptr());
    let w2i = vld1q_f32(tables.s2_w2_im.as_ptr());
    let w3r = vld1q_f32(tables.s2_w3_re.as_ptr());
    let w3i = vld1q_f32(tables.s2_w3_im.as_ptr());
    let mut base = 0usize;
    while base < 64 {
        let ar = vld1q_f32(dr.add(base));
        let ai = vld1q_f32(di.add(base));
        let r1 = vld1q_f32(dr.add(base + 4));
        let im1 = vld1q_f32(di.add(base + 4));
        let r2 = vld1q_f32(dr.add(base + 8));
        let im2 = vld1q_f32(di.add(base + 8));
        let r3 = vld1q_f32(dr.add(base + 12));
        let im3 = vld1q_f32(di.add(base + 12));

        let br = vfmsq_f32(vmulq_f32(r1, w1r), im1, w1i);
        let bi = vfmaq_f32(vmulq_f32(r1, w1i), im1, w1r);
        let cr = vfmsq_f32(vmulq_f32(r2, w2r), im2, w2i);
        let ci = vfmaq_f32(vmulq_f32(r2, w2i), im2, w2r);
        let dr0 = vfmsq_f32(vmulq_f32(r3, w3r), im3, w3i);
        let di0 = vfmaq_f32(vmulq_f32(r3, w3i), im3, w3r);

        let s0r = vaddq_f32(ar, cr);
        let s0i = vaddq_f32(ai, ci);
        let s1r = vsubq_f32(ar, cr);
        let s1i = vsubq_f32(ai, ci);
        let s2r = vaddq_f32(br, dr0);
        let s2i = vaddq_f32(bi, di0);
        let s3r = vsubq_f32(br, dr0);
        let s3i = vsubq_f32(bi, di0);

        vst1q_f32(dr.add(base), vaddq_f32(s0r, s2r));
        vst1q_f32(di.add(base), vaddq_f32(s0i, s2i));
        vst1q_f32(dr.add(base + 4), vaddq_f32(s1r, s3i));
        vst1q_f32(di.add(base + 4), vsubq_f32(s1i, s3r));
        vst1q_f32(dr.add(base + 8), vsubq_f32(s0r, s2r));
        vst1q_f32(di.add(base + 8), vsubq_f32(s0i, s2i));
        vst1q_f32(dr.add(base + 12), vsubq_f32(s1r, s3i));
        vst1q_f32(di.add(base + 12), vaddq_f32(s1i, s3r));
        base += 16;
    }

    let mut k = 0usize;
    while k < 16 {
        let w1r = vld1q_f32(tables.s3_w1_re.as_ptr().add(k));
        let w1i = vld1q_f32(tables.s3_w1_im.as_ptr().add(k));
        let w2r = vld1q_f32(tables.s3_w2_re.as_ptr().add(k));
        let w2i = vld1q_f32(tables.s3_w2_im.as_ptr().add(k));
        let w3r = vld1q_f32(tables.s3_w3_re.as_ptr().add(k));
        let w3i = vld1q_f32(tables.s3_w3_im.as_ptr().add(k));

        let ar = vld1q_f32(dr.add(k));
        let ai = vld1q_f32(di.add(k));
        let r1 = vld1q_f32(dr.add(k + 16));
        let im1 = vld1q_f32(di.add(k + 16));
        let r2 = vld1q_f32(dr.add(k + 32));
        let im2 = vld1q_f32(di.add(k + 32));
        let r3 = vld1q_f32(dr.add(k + 48));
        let im3 = vld1q_f32(di.add(k + 48));

        let br = vfmsq_f32(vmulq_f32(r1, w1r), im1, w1i);
        let bi = vfmaq_f32(vmulq_f32(r1, w1i), im1, w1r);
        let cr = vfmsq_f32(vmulq_f32(r2, w2r), im2, w2i);
        let ci = vfmaq_f32(vmulq_f32(r2, w2i), im2, w2r);
        let dr0 = vfmsq_f32(vmulq_f32(r3, w3r), im3, w3i);
        let di0 = vfmaq_f32(vmulq_f32(r3, w3i), im3, w3r);

        let s0r = vaddq_f32(ar, cr);
        let s0i = vaddq_f32(ai, ci);
        let s1r = vsubq_f32(ar, cr);
        let s1i = vsubq_f32(ai, ci);
        let s2r = vaddq_f32(br, dr0);
        let s2i = vaddq_f32(bi, di0);
        let s3r = vsubq_f32(br, dr0);
        let s3i = vsubq_f32(bi, di0);

        vst1q_f32(dr.add(k), vaddq_f32(s0r, s2r));
        vst1q_f32(di.add(k), vaddq_f32(s0i, s2i));
        vst1q_f32(dr.add(k + 16), vaddq_f32(s1r, s3i));
        vst1q_f32(di.add(k + 16), vsubq_f32(s1i, s3r));
        vst1q_f32(dr.add(k + 32), vsubq_f32(s0r, s2r));
        vst1q_f32(di.add(k + 32), vsubq_f32(s0i, s2i));
        vst1q_f32(dr.add(k + 48), vsubq_f32(s1r, s3i));
        vst1q_f32(di.add(k + 48), vaddq_f32(s1i, s3r));
        k += 4;
    }
}

#[inline]
fn fft64_fwd_radix4(
    src_re: &[f32; 64],
    src_im: &[f32; 64],
    re: &mut [f32; 64],
    im: &mut [f32; 64],
    tables: &Fft64Tables,
) {
    #[cfg(target_arch = "aarch64")]
    {
        #[allow(unsafe_code)]
        unsafe {
            fft64_fwd_radix4_neon(src_re, src_im, re, im, tables);
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        for m in 0..16 {
            let r = PERM16[m];
            let (ar, ai) = (src_re[r], src_im[r]);
            let (br, bi) = (src_re[r + 16], src_im[r + 16]);
            let (cr, ci) = (src_re[r + 32], src_im[r + 32]);
            let (dr, di) = (src_re[r + 48], src_im[r + 48]);
            let (s0r, s0i) = (ar + cr, ai + ci);
            let (s1r, s1i) = (ar - cr, ai - ci);
            let (s2r, s2i) = (br + dr, bi + di);
            let (s3r, s3i) = (br - dr, bi - di);
            let base = m * 4;
            re[base] = s0r + s2r;
            im[base] = s0i + s2i;
            re[base + 1] = s1r + s3i;
            im[base + 1] = s1i - s3r;
            re[base + 2] = s0r - s2r;
            im[base + 2] = s0i - s2i;
            re[base + 3] = s1r - s3i;
            im[base + 3] = s1i + s3r;
        }
        let mut base = 0usize;
        while base < 64 {
            for k in 0..4 {
                let (w1r, w1i) = (tables.tw_re[k * 4], tables.tw_im[k * 4]);
                let (w2r, w2i) = (tables.tw_re[k * 8], tables.tw_im[k * 8]);
                let (w3r, w3i) = (tables.tw_re[k * 12], tables.tw_im[k * 12]);
                let i0 = base + k;
                let (ar, ai) = (re[i0], im[i0]);
                let (r1, im1) = (re[i0 + 4], im[i0 + 4]);
                let (br, bi) = (r1 * w1r - im1 * w1i, r1 * w1i + im1 * w1r);
                let (r2, im2) = (re[i0 + 8], im[i0 + 8]);
                let (cr, ci) = (r2 * w2r - im2 * w2i, r2 * w2i + im2 * w2r);
                let (r3, im3) = (re[i0 + 12], im[i0 + 12]);
                let (dr, di) = (r3 * w3r - im3 * w3i, r3 * w3i + im3 * w3r);
                let (s0r, s0i) = (ar + cr, ai + ci);
                let (s1r, s1i) = (ar - cr, ai - ci);
                let (s2r, s2i) = (br + dr, bi + di);
                let (s3r, s3i) = (br - dr, bi - di);
                re[i0] = s0r + s2r;
                im[i0] = s0i + s2i;
                re[i0 + 4] = s1r + s3i;
                im[i0 + 4] = s1i - s3r;
                re[i0 + 8] = s0r - s2r;
                im[i0 + 8] = s0i - s2i;
                re[i0 + 12] = s1r - s3i;
                im[i0 + 12] = s1i + s3r;
            }
            base += 16;
        }
        for k in 0..16 {
            let (w1r, w1i) = (tables.tw_re[k], tables.tw_im[k]);
            let (w2r, w2i) = (tables.tw_re[k * 2], tables.tw_im[k * 2]);
            let (w3r, w3i) = (tables.tw_re[k * 3], tables.tw_im[k * 3]);
            let (ar, ai) = (re[k], im[k]);
            let (r1, im1) = (re[k + 16], im[k + 16]);
            let (br, bi) = (r1 * w1r - im1 * w1i, r1 * w1i + im1 * w1r);
            let (r2, im2) = (re[k + 32], im[k + 32]);
            let (cr, ci) = (r2 * w2r - im2 * w2i, r2 * w2i + im2 * w2r);
            let (r3, im3) = (re[k + 48], im[k + 48]);
            let (dr, di) = (r3 * w3r - im3 * w3i, r3 * w3i + im3 * w3r);
            let (s0r, s0i) = (ar + cr, ai + ci);
            let (s1r, s1i) = (ar - cr, ai - ci);
            let (s2r, s2i) = (br + dr, bi + di);
            let (s3r, s3i) = (br - dr, bi - di);
            re[k] = s0r + s2r;
            im[k] = s0i + s2i;
            re[k + 16] = s1r + s3i;
            im[k + 16] = s1i - s3r;
            re[k + 32] = s0r - s2r;
            im[k + 32] = s0i - s2i;
            re[k + 48] = s1r - s3i;
            im[k + 48] = s1i + s3r;
        }
    }
}

struct QmfAnalysis {
    coeff: [[f32; QMF]; 10],
    pre_cos: [f32; QMF],
    pre_sin: [f32; QMF],
    post_even_cos: [f32; 32],
    post_even_sin: [f32; 32],
    post_odd_cos: [f32; 32],
    post_odd_sin: [f32; 32],
    ring: [[[f32; 64]; CHANNELS]; 16],
    nonzero_countdown: [u8; CHANNELS],
    head: usize,
    fft: Fft64Tables,
}

impl QmfAnalysis {
    fn new() -> Self {
        Self {
            coeff: [[0.0; QMF]; 10],
            pre_cos: [0.0; QMF],
            pre_sin: [0.0; QMF],
            post_even_cos: [0.0; 32],
            post_even_sin: [0.0; 32],
            post_odd_cos: [0.0; 32],
            post_odd_sin: [0.0; 32],
            ring: [[[0.0; 64]; CHANNELS]; 16],
            nonzero_countdown: [0; CHANNELS],
            head: 0,
            fft: Fft64Tables::new(),
        }
    }

    fn configure(&mut self, coefficients: &[f64; 640]) {
        for p in 0..QMF {
            for tap in 0..10 {
                self.coeff[tap][p] = coefficients[p * 10 + tap] as f32;
            }
            let pre_angle = -3.0 * PI * p as f64 / FFT_SIZE as f64;
            let (ps, pc) = pre_angle.sin_cos();
            self.pre_cos[p] = pc as f32;
            self.pre_sin[p] = ps as f32;
        }
        for k in 0..32 {
            let a0 = -3.0 * ((2 * k) as f64 + 0.5) * PI / FFT_SIZE as f64;
            let (s0, c0) = a0.sin_cos();
            self.post_even_cos[k] = c0 as f32;
            self.post_even_sin[k] = s0 as f32;
            let a1 = -3.0 * ((2 * k + 1) as f64 + 0.5) * PI / FFT_SIZE as f64;
            let (s1, c1) = a1.sin_cos();
            self.post_odd_cos[k] = c1 as f32;
            self.post_odd_sin[k] = s1 as f32;
        }
    }

    fn reset(&mut self) {
        self.ring = [[[0.0; 64]; CHANNELS]; 16];
        self.nonzero_countdown = [0; CHANNELS];
        self.head = 0;
    }

    fn process(
        &mut self,
        input: Option<&[f64]>,
        slots: usize,
        out_re: &mut [[[f32; QMF]; CHANNELS]; MAX_SLOTS],
        out_im: &mut [[[f32; QMF]; CHANNELS]; MAX_SLOTS],
        slot_nonzero: &mut [[bool; CHANNELS]; MAX_SLOTS],
    ) {
        for slot in 0..slots {
            let head = self.head;
            let mut ch_in_nz = [false; CHANNELS];
            if let Some(input) = input {
                for p in 0..64 {
                    let row = &input[(slot * 64 + p) * CHANNELS..(slot * 64 + p + 1) * CHANNELS];
                    for channel in 0..CHANNELS {
                        let v = row[channel] as f32;
                        self.ring[head][channel][p] = v;
                        if v != 0.0 {
                            ch_in_nz[channel] = true;
                        }
                    }
                }
            } else {
                for channel in 0..CHANNELS {
                    if self.nonzero_countdown[channel] > 0 {
                        self.ring[head][channel].fill(0.0);
                    }
                }
            }
            let i1 = (head + 15) & 15;
            let i2 = (head + 14) & 15;
            let i3 = (head + 13) & 15;
            let i4 = (head + 12) & 15;
            let i5 = (head + 11) & 15;
            let i6 = (head + 10) & 15;
            let i7 = (head + 9) & 15;
            let i8 = (head + 8) & 15;
            let i9 = (head + 7) & 15;
            for channel in 0..CHANNELS {
                if ch_in_nz[channel] {
                    self.nonzero_countdown[channel] = 10;
                } else if self.nonzero_countdown[channel] == 0 {
                    slot_nonzero[slot][channel] = false;
                    continue;
                } else {
                    self.nonzero_countdown[channel] -= 1;
                }
                slot_nonzero[slot][channel] = true;

                let r0 = &self.ring[head][channel];
                let r1 = &self.ring[i1][channel];
                let r2 = &self.ring[i2][channel];
                let r3 = &self.ring[i3][channel];
                let r4 = &self.ring[i4][channel];
                let r5 = &self.ring[i5][channel];
                let r6 = &self.ring[i6][channel];
                let r7 = &self.ring[i7][channel];
                let r8 = &self.ring[i8][channel];
                let r9 = &self.ring[i9][channel];
                let mut in_re = [0.0f32; QMF];
                let mut in_im = [0.0f32; QMF];
                #[cfg(target_arch = "aarch64")]
                #[allow(unsafe_code)]
                unsafe {
                    use std::arch::aarch64::{
                        vaddq_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vmulq_f32, vst1q_f32,
                    };
                    let (p0, p2, p4, p6, p8) =
                        (r0.as_ptr(), r2.as_ptr(), r4.as_ptr(), r6.as_ptr(), r8.as_ptr());
                    let (p1, p3, p5, p7, p9) =
                        (r1.as_ptr(), r3.as_ptr(), r5.as_ptr(), r7.as_ptr(), r9.as_ptr());
                    let (c0, c2, c4, c6, c8) = (
                        self.coeff[0].as_ptr(),
                        self.coeff[2].as_ptr(),
                        self.coeff[4].as_ptr(),
                        self.coeff[6].as_ptr(),
                        self.coeff[8].as_ptr(),
                    );
                    let (c1, c3, c5, c7, c9) = (
                        self.coeff[1].as_ptr(),
                        self.coeff[3].as_ptr(),
                        self.coeff[5].as_ptr(),
                        self.coeff[7].as_ptr(),
                        self.coeff[9].as_ptr(),
                    );
                    let pcp = self.pre_cos.as_ptr();
                    let psp = self.pre_sin.as_ptr();
                    let irp = in_re.as_mut_ptr();
                    let iip = in_im.as_mut_ptr();
                    let mut p = 0usize;
                    while p < QMF {
                        let mut e0 = vmulq_f32(vld1q_f32(p0.add(p)), vld1q_f32(c0.add(p)));
                        let mut e1 = vmulq_f32(vld1q_f32(p2.add(p)), vld1q_f32(c2.add(p)));
                        e0 = vfmaq_f32(e0, vld1q_f32(p4.add(p)), vld1q_f32(c4.add(p)));
                        e1 = vfmaq_f32(e1, vld1q_f32(p6.add(p)), vld1q_f32(c6.add(p)));
                        e0 = vfmaq_f32(e0, vld1q_f32(p8.add(p)), vld1q_f32(c8.add(p)));
                        let ev = vaddq_f32(e0, e1);

                        let mut o0 = vmulq_f32(vld1q_f32(p1.add(p)), vld1q_f32(c1.add(p)));
                        let mut o1 = vmulq_f32(vld1q_f32(p3.add(p)), vld1q_f32(c3.add(p)));
                        o0 = vfmaq_f32(o0, vld1q_f32(p5.add(p)), vld1q_f32(c5.add(p)));
                        o1 = vfmaq_f32(o1, vld1q_f32(p7.add(p)), vld1q_f32(c7.add(p)));
                        o0 = vfmaq_f32(o0, vld1q_f32(p9.add(p)), vld1q_f32(c9.add(p)));
                        let od = vaddq_f32(o0, o1);

                        let pc = vld1q_f32(pcp.add(p));
                        let ps = vld1q_f32(psp.add(p));
                        vst1q_f32(irp.add(p), vfmsq_f32(vmulq_f32(ev, pc), od, ps));
                        vst1q_f32(iip.add(p), vfmaq_f32(vmulq_f32(ev, ps), od, pc));
                        p += 4;
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for p in 0..QMF {
                    let ev = r0[p] * self.coeff[0][p]
                        + r2[p] * self.coeff[2][p]
                        + r4[p] * self.coeff[4][p]
                        + r6[p] * self.coeff[6][p]
                        + r8[p] * self.coeff[8][p];
                    let od = r1[p] * self.coeff[1][p]
                        + r3[p] * self.coeff[3][p]
                        + r5[p] * self.coeff[5][p]
                        + r7[p] * self.coeff[7][p]
                        + r9[p] * self.coeff[9][p];
                    let pc = self.pre_cos[p];
                    let ps = self.pre_sin[p];
                    in_re[p] = ev * pc - od * ps;
                    in_im[p] = ev * ps + od * pc;
                }

                let mut c_re = [0.0f32; QMF];
                let mut c_im = [0.0f32; QMF];
                fft64_fwd_radix4(&in_re, &in_im, &mut c_re, &mut c_im, &self.fft);

                let dst_re = &mut out_re[slot][channel];
                let dst_im = &mut out_im[slot][channel];
                #[cfg(target_arch = "aarch64")]
                #[allow(unsafe_code)]
                unsafe {
                    use std::arch::aarch64::{
                        float32x4x2_t, vextq_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vmulq_f32,
                        vrev64q_f32, vst2q_f32,
                    };
                    let rp = c_re.as_ptr();
                    let ip = c_im.as_ptr();
                    let orp = dst_re.as_mut_ptr();
                    let oip = dst_im.as_mut_ptr();
                    let pec = self.post_even_cos.as_ptr();
                    let pes = self.post_even_sin.as_ptr();
                    let poc = self.post_odd_cos.as_ptr();
                    let pos = self.post_odd_sin.as_ptr();
                    let mut k = 0usize;
                    while k < 32 {
                        let z1r_sw = vrev64q_f32(vld1q_f32(rp.add(60 - k)));
                        let z1r = vextq_f32::<2>(z1r_sw, z1r_sw);
                        let z1i_sw = vrev64q_f32(vld1q_f32(ip.add(60 - k)));
                        let z1i = vextq_f32::<2>(z1i_sw, z1i_sw);
                        let pc0 = vld1q_f32(pec.add(k));
                        let ps0 = vld1q_f32(pes.add(k));
                        let ev_re = vfmsq_f32(vmulq_f32(pc0, z1i), ps0, z1r);
                        let ev_im = vfmaq_f32(vmulq_f32(ps0, z1i), pc0, z1r);

                        let z0r = vld1q_f32(rp.add(k));
                        let z0i = vld1q_f32(ip.add(k));
                        let pc1 = vld1q_f32(poc.add(k));
                        let ps1 = vld1q_f32(pos.add(k));
                        let od_re = vfmaq_f32(vmulq_f32(pc1, z0i), ps1, z0r);
                        let od_im = vfmsq_f32(vmulq_f32(ps1, z0i), pc1, z0r);

                        vst2q_f32(orp.add(2 * k), float32x4x2_t(ev_re, od_re));
                        vst2q_f32(oip.add(2 * k), float32x4x2_t(ev_im, od_im));
                        k += 4;
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for k in 0..32 {
                    let z1r = c_re[63 - k];
                    let z1i = c_im[63 - k];
                    let pc0 = self.post_even_cos[k];
                    let ps0 = self.post_even_sin[k];
                    dst_re[2 * k] = pc0 * z1i - ps0 * z1r;
                    dst_im[2 * k] = ps0 * z1i + pc0 * z1r;

                    let z0r = c_re[k];
                    let z0i = c_im[k];
                    let pc1 = self.post_odd_cos[k];
                    let ps1 = self.post_odd_sin[k];
                    dst_re[2 * k + 1] = pc1 * z0i + ps1 * z0r;
                    dst_im[2 * k + 1] = ps1 * z0i - pc1 * z0r;
                }
            }
            self.head = (head + 1) & 15;
        }
    }
}

#[derive(Clone, Copy)]
struct HybridTerm {
    parent: u8,
    comp: u8,
    lag: u8,
    start_vec: u8,
    end_vec: u8,
    row: u8,
}

struct HybridAnalysis {
    low_re: [[f32; 16]; 78],
    low_im: [[f32; 16]; 78],
    active_terms: Vec<HybridTerm>,
    low_ring: [[[[f32; 2]; 3]; CHANNELS]; 16],
    low_head: usize,
    high_ring_re: [[[f32; 61]; CHANNELS]; 8],
    high_ring_im: [[[f32; 61]; CHANNELS]; 8],
    high_head: usize,
    nonzero_countdown: [u8; CHANNELS],
}

impl HybridAnalysis {
    fn new() -> Self {
        Self {
            low_re: [[0.0; 16]; 78],
            low_im: [[0.0; 16]; 78],
            active_terms: Vec::new(),
            low_ring: [[[[0.0; 2]; 3]; CHANNELS]; 16],
            low_head: 0,
            high_ring_re: [[[0.0; 61]; CHANNELS]; 8],
            high_ring_im: [[[0.0; 61]; CHANNELS]; 8],
            high_head: 0,
            nonzero_countdown: [0; CHANNELS],
        }
    }

    fn configure(&mut self, low_kernel: &[f64; 2496]) {
        self.active_terms.clear();
        for term in 0..78usize {
            let w = &low_kernel[term * 32..term * 32 + 32];
            let mut start_pair = 16usize;
            let mut end_pair = 0usize;
            for hb in 0..16 {
                let re = w[hb * 2] as f32;
                let im = w[hb * 2 + 1] as f32;
                self.low_re[term][hb] = re;
                self.low_im[term][hb] = im;
                if re != 0.0 || im != 0.0 {
                    if start_pair == 16 {
                        start_pair = hb;
                    }
                    end_pair = hb + 1;
                }
            }
            if start_pair < end_pair {
                let parent = term / 26;
                let rem = term % 26;
                let comp = rem / 13;
                let lag = rem % 13;
                self.active_terms.push(HybridTerm {
                    parent: parent as u8,
                    comp: comp as u8,
                    lag: lag as u8,
                    start_vec: (start_pair / 4) as u8,
                    end_vec: end_pair.div_ceil(4) as u8,
                    row: term as u8,
                });
            }
        }
    }

    fn reset(&mut self) {
        self.low_ring = [[[[0.0; 2]; 3]; CHANNELS]; 16];
        self.low_head = 0;
        self.high_ring_re = [[[0.0; 61]; CHANNELS]; 8];
        self.high_ring_im = [[[0.0; 61]; CHANNELS]; 8];
        self.high_head = 0;
        self.nonzero_countdown = [0; CHANNELS];
    }

    fn process(
        &mut self,
        qmf_re: &[[[f32; QMF]; CHANNELS]; MAX_SLOTS],
        qmf_im: &[[[f32; QMF]; CHANNELS]; MAX_SLOTS],
        qmf_nonzero: &[[bool; CHANNELS]; MAX_SLOTS],
        slots: usize,
        out_re: &mut [[[f32; HYBRID_PAD]; CHANNELS]; MAX_SLOTS],
        out_im: &mut [[[f32; HYBRID_PAD]; CHANNELS]; MAX_SLOTS],
        out_nonzero: &mut [[bool; CHANNELS]; MAX_SLOTS],
    ) {
        for slot in 0..slots {
            let low_head = self.low_head;
            let high_head = self.high_head;
            let high_out = (high_head + 2) & 7;
            for channel in 0..CHANNELS {
                let in_nz = qmf_nonzero[slot][channel];
                if in_nz {
                    self.nonzero_countdown[channel] = 16;
                    let br = &qmf_re[slot][channel];
                    let bi = &qmf_im[slot][channel];
                    for parent in 0..3 {
                        self.low_ring[low_head][channel][parent][0] = br[parent];
                        self.low_ring[low_head][channel][parent][1] = bi[parent];
                    }
                    self.high_ring_re[high_head][channel].copy_from_slice(&br[3..64]);
                    self.high_ring_im[high_head][channel].copy_from_slice(&bi[3..64]);
                } else if self.nonzero_countdown[channel] == 0 {
                    out_nonzero[slot][channel] = false;
                    continue;
                } else {
                    self.nonzero_countdown[channel] -= 1;
                    self.low_ring[low_head][channel] = [[0.0; 2]; 3];
                    self.high_ring_re[high_head][channel].fill(0.0);
                    self.high_ring_im[high_head][channel].fill(0.0);
                }
                out_nonzero[slot][channel] = true;

                let mut joined_re = [0.0f32; 16];
                let mut joined_im = [0.0f32; 16];
                for term in &self.active_terms {
                    let ring_idx = (low_head + 16 - term.lag as usize) & 15;
                    let value =
                        self.low_ring[ring_idx][channel][term.parent as usize][term.comp as usize];
                    if value == 0.0 {
                        continue;
                    }
                    let row = term.row as usize;
                    hybrid_term_axpy_soa(
                        value,
                        &self.low_re[row],
                        &self.low_im[row],
                        term.start_vec as usize,
                        term.end_vec as usize,
                        &mut joined_re,
                        &mut joined_im,
                    );
                }
                let dst_re = &mut out_re[slot][channel];
                let dst_im = &mut out_im[slot][channel];
                dst_re[..16].copy_from_slice(&joined_re);
                dst_im[..16].copy_from_slice(&joined_im);
                dst_re[16..HYBRID].copy_from_slice(&self.high_ring_re[high_out][channel]);
                dst_im[16..HYBRID].copy_from_slice(&self.high_ring_im[high_out][channel]);
                dst_re[HYBRID..HYBRID_PAD].fill(0.0);
                dst_im[HYBRID..HYBRID_PAD].fill(0.0);
            }
            self.low_head = (low_head + 1) & 15;
            self.high_head = (high_head + 1) & 7;
        }
    }
}

struct SynthesisEntry {
    in_band: usize,
    in_comp: u8,
    out_idx: usize,
    gain: f32,
}

struct HybridSynthesis {
    entries: Vec<SynthesisEntry>,
}

impl HybridSynthesis {
    fn new() -> Self {
        Self { entries: Vec::new() }
    }

    fn configure(&mut self, indices: &[i16; 616], values: &[f64; 154], count: u32) {
        self.entries.clear();
        for index in 0..count as usize {
            let in_band = usize::try_from(indices[index * 4]).unwrap_or(0);
            let in_comp = u8::try_from(indices[index * 4 + 1]).unwrap_or(0);
            let out_band = usize::try_from(indices[index * 4 + 2]).unwrap_or(0);
            let out_comp = usize::try_from(indices[index * 4 + 3]).unwrap_or(0);
            self.entries.push(SynthesisEntry {
                in_band,
                in_comp,
                out_idx: out_band * 2 + out_comp,
                gain: values[index] as f32,
            });
        }
    }

    fn process_into_flat(
        &self,
        hybrid_re: &[[[f32; HYBRID_PAD]; 2]; MAX_SLOTS],
        hybrid_im: &[[[f32; HYBRID_PAD]; 2]; MAX_SLOTS],
        slots: usize,
        flat: &mut [[[f32; FFT_SIZE]; 2]; MAX_SLOTS],
    ) {
        for slot in 0..slots {
            for channel in 0..2 {
                let src_re = &hybrid_re[slot][channel];
                let src_im = &hybrid_im[slot][channel];
                let target = &mut flat[slot][channel];
                target.fill(0.0);
                for entry in &self.entries {
                    let component = if entry.in_comp == 0 {
                        src_re[entry.in_band]
                    } else {
                        src_im[entry.in_band]
                    };
                    target[entry.out_idx] += component * entry.gain;
                }
            }
        }
    }
}

struct QmfSynthesis {
    basis_by_tap: Vec<f32>,
    taps: [[[f32; RANK]; 10]; QMF],
    flat: [[[f32; FFT_SIZE]; 2]; MAX_SLOTS],
    ring: [[[[f32; RANK]; QMF]; 2]; 32],
    head: usize,
}

impl QmfSynthesis {
    fn new() -> Self {
        Self {
            basis_by_tap: vec![0.0; QMF * FFT_SIZE * RANK],
            taps: [[[0.0; RANK]; 10]; QMF],
            flat: [[[0.0; FFT_SIZE]; 2]; MAX_SLOTS],
            ring: [[[[0.0; RANK]; QMF]; 2]; 32],
            head: 0,
        }
    }

    fn configure(&mut self, basis: &[f64; 32768], taps: &[f64; 2560]) {
        for b in 0..QMF {
            for lag in 0..10 {
                for r in 0..RANK {
                    self.taps[b][lag][r] = taps[(b * 10 + lag) * RANK + r] as f32;
                }
            }
        }
        let mut cursor = 0usize;
        for b in 0..QMF {
            for j in 0..FFT_SIZE {
                for r in 0..RANK {
                    self.basis_by_tap[cursor] = basis[(b * RANK + r) * FFT_SIZE + j] as f32;
                    cursor += 1;
                }
            }
        }
    }

    fn reset(&mut self) {
        self.ring = [[[[0.0; RANK]; QMF]; 2]; 32];
        self.head = 0;
    }

    fn process_from_flat(&mut self, slots: usize, output: &mut [f32]) {
        let head = self.head;
        for b in 0..QMF {
            let table = &self.basis_by_tap[b * FFT_SIZE * RANK..(b + 1) * FFT_SIZE * RANK];
            let mut slot = 0usize;
            while slot + 2 <= slots {
                let rs0 = (head + slot) & 31;
                let rs1 = (head + slot + 1) & 31;
                let (mut o0l, mut o0r, mut o1l, mut o1r) = ([0.0f32; 4], [0.0f32; 4], [0.0f32; 4], [0.0f32; 4]);
                qmf_synth_dot_128x4_x4(
                    &self.flat[slot][0],
                    &self.flat[slot][1],
                    &self.flat[slot + 1][0],
                    &self.flat[slot + 1][1],
                    table,
                    &mut o0l,
                    &mut o0r,
                    &mut o1l,
                    &mut o1r,
                );
                self.ring[rs0][0][b] = o0l;
                self.ring[rs0][1][b] = o0r;
                self.ring[rs1][0][b] = o1l;
                self.ring[rs1][1][b] = o1r;
                slot += 2;
            }
            if slot < slots {
                let rs0 = (head + slot) & 31;
                let (mut o0l, mut o0r) = ([0.0f32; 4], [0.0f32; 4]);
                qmf_synth_dot_128x4_x2(
                    &self.flat[slot][0],
                    &self.flat[slot][1],
                    table,
                    &mut o0l,
                    &mut o0r,
                );
                self.ring[rs0][0][b] = o0l;
                self.ring[rs0][1][b] = o0r;
            }
        }
        for slot in 0..slots {
            let cur = (head + slot) & 31;
            for channel in 0..2 {
                let out_slice =
                    &mut output[(slot * 2 + channel) * QMF..(slot * 2 + channel + 1) * QMF];
                out_slice.fill(0.0);
                for lag in 0..10 {
                    let src_slot = &self.ring[(cur + 32 - lag) & 31][channel];
                    for b in 0..QMF {
                        let s = &src_slot[b];
                        let t = &self.taps[b][lag];
                        out_slice[b] +=
                            s[0] * t[0] + s[1] * t[1] + s[2] * t[2] + s[3] * t[3];
                    }
                }
            }
        }
        self.head = (head + slots) & 31;
    }
}

const SH_NORM: [[f64; ORDER + 1]; ORDER + 1] = [
    [0.28209479177387814, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.4886025119029199, 0.48860251190292, 0.0, 0.0, 0.0, 0.0],
    [0.6307831305050401, 0.3641828101973597, 0.18209140509867985, 0.0, 0.0, 0.0],
    [0.7463526651802309, 0.3046971996429772, 0.09635371475468515, 0.0393362393284429, 0.0, 0.0],
    [
        0.8462843753216344,
        0.2676186174229157,
        0.063078313050504,
        0.01685838828361839,
        0.0059603403376112,
        0.0,
    ],
    [
        0.9356025796273888,
        0.2415715473043717,
        0.04565273128546023,
        0.00931882475114763,
        0.00219646805807518,
        0.00069458418713246,
    ],
];

struct RealSh;

impl RealSh {
    fn evaluate(direction: &[f64; 3], basis: &mut [f64; TERMS]) {
        let x = direction[2].clamp(-1.0, 1.0);
        let s = (1.0 - x * x).max(0.0).sqrt();
        let r_xy = direction[0].hypot(direction[1]);
        let (c1, s1) = if r_xy > 1.0e-15 {
            (direction[0] / r_xy, direction[1] / r_xy)
        } else {
            (1.0, 0.0)
        };
        let mut cos_m = [1.0, c1, 0.0, 0.0, 0.0, 0.0];
        let mut sin_m = [0.0, s1, 0.0, 0.0, 0.0, 0.0];
        for m in 2..=ORDER {
            cos_m[m] = cos_m[m - 1] * c1 - sin_m[m - 1] * s1;
            sin_m[m] = sin_m[m - 1] * c1 + cos_m[m - 1] * s1;
        }
        let mut p = [[0.0f64; ORDER + 1]; ORDER + 1];
        p[0][0] = 1.0;
        for m in 1..=ORDER {
            p[m][m] = -((2 * m - 1) as f64) * s * p[m - 1][m - 1];
        }
        for m in 0..ORDER {
            p[m + 1][m] = ((2 * m + 1) as f64) * x * p[m][m];
            for l in m + 2..=ORDER {
                p[l][m] = (((2 * l - 1) as f64) * x * p[l - 1][m]
                    - ((l + m - 1) as f64) * p[l - 2][m])
                    / ((l - m) as f64);
            }
        }
        let mut index = 0usize;
        for degree in 0..=ORDER {
            for order in -(degree as i32)..=(degree as i32) {
                if order < 0 {
                    let a = (-order) as usize;
                    basis[index] = SH_NORM[degree][a] * p[degree][a] * sin_m[a];
                } else if order > 0 {
                    let a = order as usize;
                    basis[index] = SH_NORM[degree][a] * p[degree][a] * cos_m[a];
                } else {
                    basis[index] = SH_NORM[degree][0] * p[degree][0];
                }
                index += 1;
            }
        }
    }
}

#[derive(Clone)]
struct Path {
    delay_slots: [i32; 2],
    transfer_re: [[f32; HYBRID_PAD]; 2],
    transfer_im: [[f32; HYBRID_PAD]; 2],
}

#[derive(Clone)]
struct HistoryRow {
    re: Vec<[f32; HYBRID_PAD]>,
    im: Vec<[f32; HYBRID_PAD]>,
    nonzero_countdown: u32,
}

impl HistoryRow {
    fn new(slots: usize) -> Self {
        Self {
            re: vec![[0.0; HYBRID_PAD]; slots],
            im: vec![[0.0; HYBRID_PAD]; slots],
            nonzero_countdown: 0,
        }
    }
}

#[derive(Clone)]
struct SourceState {
    position: [f64; 3],
    profile: i32,
    gain: f64,
    enabled: bool,
    special_lfe: bool,
    current: Vec<Path>,
    target: Vec<Path>,
    fade_position: i32,
    fade_total: i32,
    late_current: f64,
    late_start: f64,
    late_target: f64,
    late_fade_position: i64,
    late_fade_total: i64,
    memo_position: [f64; 3],
    memo_effective: f64,
    memo_profile: i32,
    memo_special_lfe: i32,
    memo_valid: bool,
}

impl Default for SourceState {
    fn default() -> Self {
        Self {
            position: [0.0, 1.0, 0.0],
            profile: 1,
            gain: 1.0,
            enabled: true,
            special_lfe: false,
            current: Vec::with_capacity(7),
            target: Vec::with_capacity(7),
            fade_position: 0,
            fade_total: 0,
            late_current: 0.0,
            late_start: 0.0,
            late_target: 0.0,
            late_fade_position: 0,
            late_fade_total: 0,
            memo_position: [0.0; 3],
            memo_effective: 0.0,
            memo_profile: 0,
            memo_special_lfe: 0,
            memo_valid: false,
        }
    }
}

#[derive(Clone, Copy)]
pub struct RoomConstants {
    pub dims: [f64; 3],
    pub listener: [f64; 3],
    pub wall_gains: [f64; 6],
    pub speed_of_sound: f64,
    pub fdn_delays: [u32; 4],
    pub fdn_feedback: [f64; 4],
    pub damping: f64,
    pub fdn_output_gain: f64,
    pub allpass_delays: [u32; 2],
    pub allpass_gains: [f64; 2],
    pub enable_early_reflections: bool,
    pub enable_late_room: bool,
}

impl Default for RoomConstants {
    fn default() -> Self {
        Self {
            dims: [18.0, 18.0, 14.0],
            listener: [9.0, 9.0, 7.0],
            wall_gains: [0.62, 0.60, 0.58, 0.61, 0.52, 0.56],
            speed_of_sound: 343.3,
            fdn_delays: [1427, 1783, 1973, 2099],
            fdn_feedback: [
                0.7853685923259284,
                0.7394299865898056,
                0.7160221718631921,
                0.7009092068085467,
            ],
            damping: 0.32,
            fdn_output_gain: 0.22,
            allpass_delays: [113, 331],
            allpass_gains: [0.63, 0.51],
            enable_early_reflections: true,
            enable_late_room: true,
        }
    }
}

pub struct BinauralRenderer {
    analysis: QmfAnalysis,
    hybrid_analysis: HybridAnalysis,
    hybrid_synthesis: HybridSynthesis,
    synthesis: QmfSynthesis,
    kernels_ready: bool,
    field_ready: bool,
    room_ready: bool,
    field_coeff_t: Vec<f32>,
    delay_coeff: [[f64; 2]; TERMS],
    delay_bounds: [[f64; 2]; 2],
    centers: [f64; HYBRID],
    centers_f32: [f32; HYBRID_PAD],
    uniform_tail_step: Option<f64>,
    measurement_radius: f64,
    hrtf_slots: u32,
    dims: [f64; 3],
    listener: [f64; 3],
    wall_gain: [f64; 6],
    speed: f64,
    fdn_delays: [u32; 4],
    fdn_feedback: [f64; 4],
    damping: f64,
    fdn_gain: f64,
    allpass_delays: [u32; 2],
    allpass_gains: [f64; 2],
    enable_early_reflections: bool,
    enable_late_room: bool,
    head: [[f64; 3]; 3],
    head_turned: bool,
    walk: [f64; 3],
    walking: bool,
    latency_to_discard: u32,
    processed_input_samples: u64,
    processed_slots: i64,
    history_slots: u32,
    position: u32,
    maximum_early_delay: f64,
    history: Vec<HistoryRow>,
    sources: Vec<SourceState>,
    path_scratch: Vec<Path>,
    fdn_buffers: [Vec<f64>; 4],
    fdn_positions: [u32; 4],
    damping_state: [f64; 4],
    allpass_buffers: [Vec<f64>; 2],
    allpass_positions: [u32; 2],
    late_ring: [f64; 2 * LATENCY],
    late_pos: u32,
    qmf_re_work: Box<[[[f32; QMF]; CHANNELS]; MAX_SLOTS]>,
    qmf_im_work: Box<[[[f32; QMF]; CHANNELS]; MAX_SLOTS]>,
    qmf_nz_work: [[bool; CHANNELS]; MAX_SLOTS],
    hybrid_re_work: Box<[[[f32; HYBRID_PAD]; CHANNELS]; MAX_SLOTS]>,
    hybrid_im_work: Box<[[[f32; HYBRID_PAD]; CHANNELS]; MAX_SLOTS]>,
    hybrid_nz_work: [[bool; CHANNELS]; MAX_SLOTS],
    direct_re: Box<[[[f32; HYBRID_PAD]; 2]; MAX_SLOTS]>,
    direct_im: Box<[[[f32; HYBRID_PAD]; 2]; MAX_SLOTS]>,
    pcm_work: Vec<f32>,
    output: Vec<f64>,
    mono: Vec<f64>,
    late_pcm: Vec<f64>,
    diffused: Vec<f64>,
    allpass_work: Vec<f64>,
}

impl Default for BinauralRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl BinauralRenderer {
    pub fn new() -> Self {
        Self {
            analysis: QmfAnalysis::new(),
            hybrid_analysis: HybridAnalysis::new(),
            hybrid_synthesis: HybridSynthesis::new(),
            synthesis: QmfSynthesis::new(),
            kernels_ready: false,
            field_ready: false,
            room_ready: false,
            field_coeff_t: vec![0.0; 20 * TERMS * 16],
            delay_coeff: [[0.0; 2]; TERMS],
            delay_bounds: [[0.0; 2]; 2],
            centers: [0.0; HYBRID],
            centers_f32: [0.0; HYBRID_PAD],
            uniform_tail_step: None,
            measurement_radius: 1.0,
            hrtf_slots: 0,
            dims: [0.0; 3],
            listener: [0.0; 3],
            wall_gain: [0.0; 6],
            speed: 343.3,
            fdn_delays: [0; 4],
            fdn_feedback: [0.0; 4],
            damping: 0.32,
            fdn_gain: 0.22,
            allpass_delays: [0; 2],
            allpass_gains: [0.0; 2],
            enable_early_reflections: true,
            enable_late_room: true,
            head: IDENTITY,
            head_turned: false,
            walk: [0.0; 3],
            walking: false,
            latency_to_discard: LATENCY as u32,
            processed_input_samples: 0,
            processed_slots: 0,
            history_slots: EARLY_HISTORY as u32,
            position: 0,
            maximum_early_delay: 0.0,
            history: Vec::new(),
            sources: Vec::new(),
            path_scratch: Vec::with_capacity(7),
            fdn_buffers: [Vec::new(), Vec::new(), Vec::new(), Vec::new()],
            fdn_positions: [0; 4],
            damping_state: [0.0; 4],
            allpass_buffers: [Vec::new(), Vec::new()],
            allpass_positions: [0; 2],
            late_ring: [0.0; 2 * LATENCY],
            late_pos: 0,
            qmf_re_work: Box::new([[[0.0; QMF]; CHANNELS]; MAX_SLOTS]),
            qmf_im_work: Box::new([[[0.0; QMF]; CHANNELS]; MAX_SLOTS]),
            qmf_nz_work: [[false; CHANNELS]; MAX_SLOTS],
            hybrid_re_work: Box::new([[[0.0; HYBRID_PAD]; CHANNELS]; MAX_SLOTS]),
            hybrid_im_work: Box::new([[[0.0; HYBRID_PAD]; CHANNELS]; MAX_SLOTS]),
            hybrid_nz_work: [[false; CHANNELS]; MAX_SLOTS],
            direct_re: Box::new([[[0.0; HYBRID_PAD]; 2]; MAX_SLOTS]),
            direct_im: Box::new([[[0.0; HYBRID_PAD]; 2]; MAX_SLOTS]),
            pcm_work: vec![0.0; MAX_SLOTS * 2 * 64],
            output: vec![0.0; MAX_BLOCK_SAMPLES * 2],
            mono: Vec::new(),
            late_pcm: Vec::new(),
            diffused: Vec::new(),
            allpass_work: Vec::new(),
        }
    }

    pub fn configure_kernels(&mut self, kernels: &Kernels) -> Result<()> {
        self.analysis.configure(&kernels.qmf_analysis);
        self.hybrid_analysis.configure(&kernels.hybrid_low);
        self.hybrid_synthesis
            .configure(kernels.hybrid_indices, &kernels.hybrid_values, kernels.hybrid_count);
        self.synthesis.configure(kernels.qmf_basis, kernels.qmf_taps);
        self.kernels_ready = true;
        self.reset();
        Ok(())
    }

    pub fn configure_field(&mut self, field: &Field) -> Result<()> {
        if field.coefficients.len() != TERMS * 2 * HYBRID * 2
            || field.delay_coefficients.len() != TERMS * 2
            || field.delay_bounds.len() != 4
            || field.band_centers_hz.len() != HYBRID
        {
            return Err(Error::new(
                ErrorKind::HrtfFormat,
                "render",
                "compiled HRTF field has unexpected array sizes",
            ));
        }
        self.field_coeff_t.fill(0.0);
        for term in 0..TERMS {
            for ear in 0..2 {
                for band in 0..HYBRID {
                    let source = ((term * 2 + ear) * HYBRID + band) * 2;
                    let re_idx = ear * 2 * HYBRID_PAD + band;
                    let im_idx = ear * 2 * HYBRID_PAD + HYBRID_PAD + band;
                    let rc = re_idx / 16;
                    let rl = re_idx % 16;
                    let ic = im_idx / 16;
                    let il = im_idx % 16;
                    self.field_coeff_t[(rc * TERMS + term) * 16 + rl] =
                        field.coefficients[source] as f32;
                    self.field_coeff_t[(ic * TERMS + term) * 16 + il] =
                        field.coefficients[source + 1] as f32;
                }
                self.delay_coeff[term][ear] = field.delay_coefficients[term * 2 + ear];
            }
        }
        self.delay_bounds[0][0] = field.delay_bounds[0];
        self.delay_bounds[0][1] = field.delay_bounds[1];
        self.delay_bounds[1][0] = field.delay_bounds[2];
        self.delay_bounds[1][1] = field.delay_bounds[3];
        self.centers_f32.fill(0.0);
        for (index, value) in field.band_centers_hz.iter().enumerate() {
            self.centers[index] = *value;
            self.centers_f32[index] = *value as f32;
        }
        let tail_step = self.centers[17] - self.centers[16];
        let uniform = (18..HYBRID)
            .all(|b| ((self.centers[b] - self.centers[b - 1]) - tail_step).abs() <= 1.0e-6);
        self.uniform_tail_step = if uniform { Some(tail_step) } else { None };
        self.measurement_radius = field.measurement_radius_m;
        let maximum = self.delay_bounds[0][1].max(self.delay_bounds[1][1]);
        self.hrtf_slots = (maximum / HOP as f64).ceil() as u32;
        self.field_ready = true;
        self.reset();
        Ok(())
    }

    pub fn configure_room(&mut self, room: &RoomConstants) -> Result<()> {
        if room.fdn_delays.contains(&0) || room.allpass_delays.contains(&0) {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "render",
                "invalid sofa binaural room configuration",
            ));
        }
        self.dims = room.dims;
        self.listener = room.listener;
        self.wall_gain = room.wall_gains;
        self.speed = room.speed_of_sound;
        self.fdn_delays = room.fdn_delays;
        self.fdn_feedback = room.fdn_feedback;
        self.damping = room.damping;
        self.fdn_gain = room.fdn_output_gain;
        self.allpass_delays = room.allpass_delays;
        self.allpass_gains = room.allpass_gains;
        self.enable_early_reflections = room.enable_early_reflections;
        self.enable_late_room = room.enable_late_room;
        for line in 0..4 {
            self.fdn_buffers[line] = vec![0.0; self.fdn_delays[line] as usize];
        }
        for line in 0..2 {
            self.allpass_buffers[line] = vec![0.0; self.allpass_delays[line] as usize];
        }
        self.room_ready = true;
        self.reset();
        Ok(())
    }

    pub fn reset(&mut self) {
        self.analysis.reset();
        self.hybrid_analysis.reset();
        self.synthesis.reset();
        self.reset_state();
    }

    pub fn set_listener_pose(&mut self, rotation: &[[f64; 3]; 3], walk: &[f64; 3]) {
        let mut clamped = [0.0f64; 3];
        for axis in 0..3 {
            let margin = 0.5f64.min(self.dims[axis] / 2.0);
            let low = margin - self.listener[axis];
            let high = self.dims[axis] - margin - self.listener[axis];
            clamped[axis] = if walk[axis].is_finite() {
                walk[axis].clamp(low.min(0.0), high.max(0.0))
            } else {
                0.0
            };
        }
        if self.head == *rotation && self.walk == clamped {
            return;
        }
        self.head = *rotation;
        self.head_turned = *rotation != IDENTITY;
        self.walk = clamped;
        self.walking = clamped != [0.0; 3];
        for state in &mut self.sources {
            state.memo_valid = false;
        }
    }

    pub fn walk(&self) -> [f64; 3] {
        self.walk
    }

    fn reset_state(&mut self) {
        self.latency_to_discard = LATENCY as u32;
        self.processed_input_samples = 0;
        self.processed_slots = 0;
        self.position = 0;
        self.maximum_early_delay = 0.0;
        self.history_slots = EARLY_HISTORY as u32 + self.hrtf_slots;
        self.history = (0..CHANNELS)
            .map(|_| HistoryRow::new(self.history_slots as usize))
            .collect();
        self.sources = vec![SourceState::default(); CHANNELS];
        for line in 0..4 {
            self.fdn_positions[line] = 0;
            self.damping_state[line] = 0.0;
            self.fdn_buffers[line].fill(0.0);
        }
        for line in 0..2 {
            self.allpass_positions[line] = 0;
            self.allpass_buffers[line].fill(0.0);
        }
        self.late_pos = 0;
        self.late_ring = [0.0; 2 * LATENCY];
    }

    pub fn set_source(
        &mut self,
        source: usize,
        position: &[f64; 3],
        profile: u32,
        gain: f64,
        enabled: bool,
        special_lfe: bool,
        fade: bool,
    ) -> Result<()> {
        if !self.kernels_ready || !self.field_ready || !self.room_ready {
            return Err(Error::new(
                ErrorKind::State,
                "render",
                "sofa binaural renderer is not configured",
            ));
        }
        if source >= CHANNELS || profile > 2 {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "render",
                "invalid sofa binaural source update",
            ));
        }
        {
            let state = &mut self.sources[source];
            state.position = *position;
            state.profile = profile as i32;
            state.gain = gain;
            state.enabled = enabled;
            state.special_lfe = special_lfe;
        }

        let effective = if enabled { gain } else { 0.0 };
        let memo_special_lfe = i32::from(special_lfe);
        let (memo_hit, gain_only_ratio) = {
            let state = &self.sources[source];
            let geom_same = state.memo_valid
                && state.memo_profile == profile as i32
                && state.memo_special_lfe == memo_special_lfe
                && state.memo_position == *position;
            if geom_same && state.memo_effective == effective {
                (true, None)
            } else if geom_same && state.memo_effective > 0.0 && effective > 0.0 {
                let src_paths = if state.fade_total > 0 {
                    &state.target
                } else {
                    &state.current
                };
                if !src_paths.is_empty() {
                    (false, Some((effective / state.memo_effective) as f32))
                } else {
                    (false, None)
                }
            } else {
                (false, None)
            }
        };
        if memo_hit {
            return Ok(());
        }

        let mut late_send = 0.0;
        let (direction, radius) = normalize_adm(position);
        let distance = MINIMUM_DISTANCE.max(radius * DISTANCE_M[profile as usize]);

        let mut paths = core::mem::take(&mut self.path_scratch);
        paths.clear();
        if effective != 0.0 {
            if special_lfe {
                paths.push(self.lfe_path(effective));
            } else if let Some(ratio) = gain_only_ratio {
                let state = &self.sources[source];
                let src_paths = if state.fade_total > 0 {
                    &state.target
                } else {
                    &state.current
                };
                for p in src_paths {
                    let mut scaled = p.clone();
                    scale_path_f32(&mut scaled, ratio);
                    paths.push(scaled);
                }
            } else {
                self.ordinary_paths_into(
                    &direction,
                    distance,
                    profile as i32,
                    effective,
                    &mut paths,
                );
            }
        }
        {
            let state = &mut self.sources[source];
            state.memo_position = *position;
            state.memo_effective = effective;
            state.memo_profile = profile as i32;
            state.memo_special_lfe = memo_special_lfe;
            state.memo_valid = true;
        }
        if !special_lfe && enabled && self.enable_late_room {
            let base = LATE_SEND[profile as usize];
            let radial = radius.max(0.0).sqrt().clamp(0.25, 1.5);
            late_send = effective * ROOM_CALIBRATION * base * radial;
        }
        self.set_late_target(source, late_send, fade);

        let fade_slots = if fade && self.processed_slots > 0 {
            TRANSITION_SLOTS
        } else {
            0
        };
        let state = &mut self.sources[source];
        if state.fade_total > 0 {
            core::mem::swap(&mut state.current, &mut state.target);
        }
        if self.processed_slots == 0 || fade_slots == 0 {
            core::mem::swap(&mut state.current, &mut paths);
            state.target.clear();
            state.fade_position = 0;
            state.fade_total = 0;
        } else {
            core::mem::swap(&mut state.target, &mut paths);
            state.fade_position = 0;
            state.fade_total = fade_slots as i32;
        }
        paths.clear();
        self.path_scratch = paths;
        Ok(())
    }

    fn set_late_target(&mut self, source: usize, value: f64, fade: bool) {
        let fade_samples = if fade && self.processed_input_samples > 0 {
            (TRANSITION_SLOTS * HOP) as i64
        } else {
            0
        };
        let state = &mut self.sources[source];
        if fade_samples == 0 {
            state.late_current = value;
            state.late_start = value;
            state.late_target = value;
            state.late_fade_position = 0;
            state.late_fade_total = 0;
        } else {
            state.late_start = state.late_current;
            state.late_target = value;
            state.late_fade_position = 0;
            state.late_fade_total = fade_samples;
        }
    }

    fn direct_level_gain(profile: i32, distance: f64) -> f64 {
        if profile == 0 {
            return 1.0;
        }
        1.0 / (1.0 + COUPLING * distance * distance).sqrt()
    }

    fn inverse_distance_gain(&self, path_distance: f64) -> f64 {
        self.measurement_radius / path_distance
    }

    fn make_path(&self, direction: &[f64; 3], extra_delay: f64, amplitude: f64) -> Path {
        let mut basis = [0.0f64; TERMS];
        let direction = if self.head_turned {
            rotate(&self.head, direction)
        } else {
            *direction
        };
        let listener_direction = [direction[1], -direction[0], direction[2]];
        RealSh::evaluate(&listener_direction, &mut basis);
        let mut delay_value = [0.0f64; 2];
        let mut basis_f32 = [0.0f32; TERMS];
        for term in 0..TERMS {
            let scale = basis[term];
            basis_f32[term] = scale as f32;
            delay_value[0] += scale * self.delay_coeff[term][0];
            delay_value[1] += scale * self.delay_coeff[term][1];
        }
        let mut aligned_flat = [0.0f32; 4 * HYBRID_PAD];
        accumulate_sh_field_f32(&mut aligned_flat, &self.field_coeff_t, &basis_f32);
        let mut delay = [0.0f64; 2];
        for ear in 0..2 {
            delay[ear] =
                delay_value[ear].clamp(self.delay_bounds[ear][0], self.delay_bounds[ear][1]);
        }
        let mut path = Path {
            delay_slots: [0; 2],
            transfer_re: [[0.0; HYBRID_PAD]; 2],
            transfer_im: [[0.0; HYBRID_PAD]; 2],
        };
        let k_phase = -2.0 * PI / SAMPLE_RATE;
        let amp_f32 = amplitude as f32;
        for ear in 0..2 {
            let total = delay[ear] + extra_delay;
            let slots = (total / HOP as f64).floor();
            path.delay_slots[ear] = slots as i32;
            let residual = total - slots * HOP as f64;
            let factor = k_phase * residual;
            let a_re = &aligned_flat[ear * 2 * HYBRID_PAD..ear * 2 * HYBRID_PAD + HYBRID_PAD];
            let a_im = &aligned_flat
                [ear * 2 * HYBRID_PAD + HYBRID_PAD..ear * 2 * HYBRID_PAD + 2 * HYBRID_PAD];
            let d_re = &mut path.transfer_re[ear];
            let d_im = &mut path.transfer_im[ear];
            rotate_path_transfer(
                a_re,
                a_im,
                &self.centers,
                &self.centers_f32,
                self.uniform_tail_step,
                factor,
                amp_f32,
                d_re,
                d_im,
            );
            d_re[HYBRID..HYBRID_PAD].fill(0.0);
            d_im[HYBRID..HYBRID_PAD].fill(0.0);
        }
        path
    }

    fn lfe_path(&self, gain: f64) -> Path {
        let mut path = Path {
            delay_slots: [0; 2],
            transfer_re: [[0.0; HYBRID_PAD]; 2],
            transfer_im: [[0.0; HYBRID_PAD]; 2],
        };
        let inv_sq2 = 1.0 / 2.0f64.sqrt();
        for band in 0..HYBRID {
            let frequency = self.centers[band];
            let mut lowpass = 1.0;
            if frequency >= 180.0 {
                lowpass = 0.0;
            } else if frequency > 120.0 {
                let amount = (frequency - 120.0) / 60.0;
                let value = (0.5 * PI * amount).cos();
                lowpass = value * value;
            }
            let value = (gain * lowpass * inv_sq2) as f32;
            path.transfer_re[0][band] = value;
            path.transfer_re[1][band] = value;
        }
        path
    }

    fn ordinary_paths_into(
        &mut self,
        direction: &[f64; 3],
        distance: f64,
        profile: i32,
        gain: f64,
        paths: &mut Vec<Path>,
    ) {
        let source = [
            self.listener[0] + direction[0] * distance,
            self.listener[1] + direction[1] * distance,
            self.listener[2] + direction[2] * distance,
        ];
        let ear = [
            self.listener[0] + self.walk[0],
            self.listener[1] + self.walk[1],
            self.listener[2] + self.walk[2],
        ];
        let mut direction = *direction;
        let mut distance = distance;
        let mut direct_gain = gain * Self::direct_level_gain(profile, distance);
        if self.walking {
            let vector = [source[0] - ear[0], source[1] - ear[1], source[2] - ear[2]];
            let length =
                (vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]).sqrt();
            if length > 1.0e-9 {
                direction = [vector[0] / length, vector[1] / length, vector[2] / length];
            }
            let walked = MINIMUM_DISTANCE.max(length);
            let proximity = (distance / walked).clamp(0.25, 4.0);
            distance = walked;
            direct_gain = gain * Self::direct_level_gain(profile, distance) * proximity;
        }
        paths.push(self.make_path(&direction, 0.0, direct_gain));
        if self.enable_early_reflections {
            for axis in 0..3 {
                for side in 0..2 {
                    let mut image = source;
                    image[axis] = if side == 0 {
                        -image[axis]
                    } else {
                        2.0 * self.dims[axis] - image[axis]
                    };
                    let vector = [image[0] - ear[0], image[1] - ear[1], image[2] - ear[2]];
                    let path_distance = (vector[0] * vector[0]
                        + vector[1] * vector[1]
                        + vector[2] * vector[2])
                        .sqrt();
                    let inv_dist = 1.0 / path_distance;
                    let path_direction = [
                        vector[0] * inv_dist,
                        vector[1] * inv_dist,
                        vector[2] * inv_dist,
                    ];
                    let extra =
                        (0.0f64).max((path_distance - distance) * SAMPLE_RATE / self.speed);
                    let air = (-AIR * (path_distance - distance).max(0.0)).exp();
                    let amplitude = gain
                        * ROOM_CALIBRATION
                        * self.wall_gain[axis * 2 + side]
                        * air
                        * self.inverse_distance_gain(path_distance);
                    let path = self.make_path(&path_direction, extra, amplitude);
                    self.maximum_early_delay = self.maximum_early_delay.max(extra);
                    paths.push(path);
                }
            }
        }
    }

    pub fn process(
        &mut self,
        input: &[f64],
        sample_count: usize,
        output_gain: f64,
        output: &mut [f64],
    ) -> Result<usize> {
        if sample_count == 0
            || sample_count > MAX_BLOCK_SAMPLES
            || !sample_count.is_multiple_of(HOP)
        {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "render",
                "sofa binaural process requires 64-sample alignment",
            ));
        }
        let slots = sample_count / HOP;
        self.process_internal(Some(input), slots, output_gain);
        let skip = (self.latency_to_discard as usize).min(sample_count);
        self.latency_to_discard -= skip as u32;
        self.processed_input_samples += sample_count as u64;
        output[..(sample_count - skip) * 2]
            .copy_from_slice(&self.output[skip * 2..sample_count * 2]);
        Ok(sample_count - skip)
    }

    pub fn finish(&mut self, flush_samples: usize, output: &mut [f64]) -> Result<usize> {
        if flush_samples == 0
            || flush_samples > MAX_BLOCK_SAMPLES
            || !flush_samples.is_multiple_of(HOP)
        {
            return Err(Error::new(
                ErrorKind::InvalidArgument,
                "render",
                "invalid sofa binaural finish request",
            ));
        }
        let slots = flush_samples / HOP;
        self.process_internal(None, slots, 1.0);
        let skip = (self.latency_to_discard as usize).min(flush_samples);
        self.latency_to_discard -= skip as u32;
        self.processed_input_samples += flush_samples as u64;
        output[..(flush_samples - skip) * 2]
            .copy_from_slice(&self.output[skip * 2..flush_samples * 2]);
        Ok(flush_samples - skip)
    }

    fn process_internal(&mut self, input: Option<&[f64]>, slots: usize, output_gain: f64) {
        let sample_count = slots * HOP;
        self.mono.clear();
        self.mono.resize(sample_count, 0.0);
        if let Some(input) = input {
            let mut static_gains = [0.0f64; CHANNELS];
            let mut has_static = false;
            let mut fading_mask = 0u32;
            for source in 0..CHANNELS {
                let state = &self.sources[source];
                if state.late_fade_total == 0 {
                    if state.late_current != 0.0 {
                        static_gains[source] = state.late_current;
                        has_static = true;
                    }
                } else {
                    fading_mask |= 1u32 << source;
                }
            }
            if has_static {
                for s in 0..sample_count {
                    let row = &input[s * CHANNELS..(s + 1) * CHANNELS];
                    let mut sum = 0.0;
                    for ch in 0..CHANNELS {
                        sum += row[ch] * static_gains[ch];
                    }
                    self.mono[s] = sum;
                }
            }
            if fading_mask != 0 {
                for source in 0..CHANNELS {
                    if (fading_mask & (1u32 << source)) == 0 {
                        continue;
                    }
                    let state = &mut self.sources[source];
                    let total = state.late_fade_total;
                    let inv_total = 1.0 / total as f64;
                    let mut position = state.late_fade_position;
                    for s in 0..sample_count {
                        position += 1;
                        let amount = (position as f64 * inv_total).clamp(0.0, 1.0);
                        let value = state.late_start * (1.0 - amount) + state.late_target * amount;
                        self.mono[s] += input[s * CHANNELS + source] * value;
                    }
                    if position >= total {
                        state.late_current = state.late_target;
                        state.late_start = state.late_target;
                        state.late_fade_position = 0;
                        state.late_fade_total = 0;
                    } else {
                        let amount = (position as f64 * inv_total).clamp(0.0, 1.0);
                        state.late_current =
                            state.late_start * (1.0 - amount) + state.late_target * amount;
                        state.late_fade_position = position;
                    }
                }
            }
        } else {
            for source in 0..CHANNELS {
                let state = &mut self.sources[source];
                let total = state.late_fade_total;
                if total > 0 {
                    let position = state.late_fade_position + sample_count as i64;
                    if position >= total {
                        state.late_current = state.late_target;
                        state.late_start = state.late_target;
                        state.late_fade_position = 0;
                        state.late_fade_total = 0;
                    } else {
                        let amount = (position as f64 / total as f64).clamp(0.0, 1.0);
                        state.late_current =
                            state.late_start * (1.0 - amount) + state.late_target * amount;
                        state.late_fade_position = position;
                    }
                }
            }
        }

        self.late_pcm.clear();
        self.late_pcm.resize(sample_count * 2, 0.0);
        if self.enable_late_room {
            self.diffused.clear();
            self.diffused.extend_from_slice(&self.mono);
            for line in 0..2 {
                self.allpass(line);
                core::mem::swap(&mut self.diffused, &mut self.allpass_work);
            }
            for s in 0..sample_count {
                let value = self.diffused[s];
                let d0 = self.fdn_buffers[0][self.fdn_positions[0] as usize];
                let d1 = self.fdn_buffers[1][self.fdn_positions[1] as usize];
                let d2 = self.fdn_buffers[2][self.fdn_positions[2] as usize];
                let d3 = self.fdn_buffers[3][self.fdn_positions[3] as usize];
                let om = 1.0 - self.damping;
                let s0 = self.damping * self.damping_state[0] + om * d0;
                let s1 = self.damping * self.damping_state[1] + om * d1;
                let s2 = self.damping * self.damping_state[2] + om * d2;
                let s3 = self.damping * self.damping_state[3] + om * d3;
                self.damping_state = [s0, s1, s2, s3];
                let fdn_left = s0 + s1 - s2 - s3;
                let fdn_right = s0 - s1 + s2 - s3;
                let lp = self.late_pos as usize * 2;
                self.late_pcm[s * 2] = self.late_ring[lp];
                self.late_pcm[s * 2 + 1] = self.late_ring[lp + 1];
                self.late_ring[lp] = self.fdn_gain * 0.5 * fdn_left;
                self.late_ring[lp + 1] = self.fdn_gain * 0.5 * fdn_right;
                self.late_pos = if self.late_pos + 1 == LATENCY as u32 {
                    0
                } else {
                    self.late_pos + 1
                };
                let f0 = s0 * self.fdn_feedback[0];
                let f1 = s1 * self.fdn_feedback[1];
                let f2 = s2 * self.fdn_feedback[2];
                let f3 = s3 * self.fdn_feedback[3];
                let fb0 = 0.5 * (f0 + f1 + f2 + f3);
                let fb1 = 0.5 * (f0 - f1 + f2 - f3);
                let fb2 = 0.5 * (f0 + f1 - f2 - f3);
                let fb3 = 0.5 * (f0 - f1 - f2 + f3);
                let writes = [
                    0.5 * value + fb0,
                    -0.5 * value + fb1,
                    0.5 * value + fb2,
                    0.5 * value + fb3,
                ];
                for line in 0..4 {
                    let pos = self.fdn_positions[line];
                    self.fdn_buffers[line][pos as usize] = writes[line];
                    self.fdn_positions[line] = if pos + 1 == self.fdn_delays[line] {
                        0
                    } else {
                        pos + 1
                    };
                }
            }
        }

        self.analysis.process(
            input,
            slots,
            &mut self.qmf_re_work,
            &mut self.qmf_im_work,
            &mut self.qmf_nz_work,
        );
        self.hybrid_analysis.process(
            &self.qmf_re_work,
            &self.qmf_im_work,
            &self.qmf_nz_work,
            slots,
            &mut self.hybrid_re_work,
            &mut self.hybrid_im_work,
            &mut self.hybrid_nz_work,
        );

        for slot in 0..slots {
            self.direct_re[slot][0].fill(0.0);
            self.direct_re[slot][1].fill(0.0);
            self.direct_im[slot][0].fill(0.0);
            self.direct_im[slot][1].fill(0.0);
        }

        let base_position = self.position;
        let history_slots = self.history_slots;
        let hs = history_slots as i32;
        let max_safe_delay = hs - slots as i32;
        let hybrid_re = &*self.hybrid_re_work;
        let hybrid_im = &*self.hybrid_im_work;
        let hybrid_nz = &self.hybrid_nz_work;
        let history = &mut self.history;
        let sources = &mut self.sources;
        let direct_re = &mut *self.direct_re;
        let direct_im = &mut *self.direct_im;

        for source in (0..CHANNELS).rev() {
            let state = &mut sources[source];
            let row = &mut history[source];
            let mut any_slot_nz = false;
            for slot in 0..slots {
                if hybrid_nz[slot][source] {
                    any_slot_nz = true;
                    break;
                }
            }
            if !any_slot_nz && row.nonzero_countdown == 0 {
                if state.fade_total > 0 {
                    state.fade_position += slots as i32;
                    if state.fade_position >= state.fade_total {
                        core::mem::swap(&mut state.current, &mut state.target);
                        state.target.clear();
                        state.fade_position = 0;
                        state.fade_total = 0;
                    }
                }
                continue;
            }
            let safe_batch = state.current.iter().chain(state.target.iter()).all(|p| {
                p.delay_slots[0] >= 0
                    && p.delay_slots[0] <= max_safe_delay
                    && p.delay_slots[1] >= 0
                    && p.delay_slots[1] <= max_safe_delay
            });
            if safe_batch {
                for slot in 0..slots {
                    let pos = if base_position + slot as u32 >= history_slots {
                        base_position + slot as u32 - history_slots
                    } else {
                        base_position + slot as u32
                    } as usize;
                    if hybrid_nz[slot][source] {
                        row.re[pos] = hybrid_re[slot][source];
                        row.im[pos] = hybrid_im[slot][source];
                        row.nonzero_countdown = history_slots;
                    } else if row.nonzero_countdown > 0 {
                        row.re[pos].fill(0.0);
                        row.im[pos].fill(0.0);
                        row.nonzero_countdown -= 1;
                    }
                }
                if state.current.is_empty() && state.target.is_empty() {
                    if state.fade_total > 0 {
                        state.fade_position += slots as i32;
                        if state.fade_position >= state.fade_total {
                            state.fade_position = 0;
                            state.fade_total = 0;
                        }
                    }
                    continue;
                }
                if state.fade_total == 0 {
                    for slot in 0..slots {
                        let pos = if base_position + slot as u32 >= history_slots {
                            base_position + slot as u32 - history_slots
                        } else {
                            base_position + slot as u32
                        };
                        render_paths_steady_soa(
                            &mut direct_re[slot],
                            &mut direct_im[slot],
                            &state.current,
                            &row.re,
                            &row.im,
                            pos,
                            hs,
                        );
                    }
                } else {
                    for slot in 0..slots {
                        let pos = if base_position + slot as u32 >= history_slots {
                            base_position + slot as u32 - history_slots
                        } else {
                            base_position + slot as u32
                        };
                        if state.fade_total == 0 {
                            render_paths_steady_soa(
                                &mut direct_re[slot],
                                &mut direct_im[slot],
                                &state.current,
                                &row.re,
                                &row.im,
                                pos,
                                hs,
                            );
                            continue;
                        }
                        state.fade_position += 1;
                        let amount =
                            (state.fade_position as f64 / state.fade_total as f64).clamp(0.0, 1.0);
                        render_paths_crossfade_soa(
                            &mut direct_re[slot],
                            &mut direct_im[slot],
                            &state.current,
                            &state.target,
                            &row.re,
                            &row.im,
                            pos,
                            hs,
                            (1.0 - amount) as f32,
                            amount as f32,
                        );
                        if state.fade_position >= state.fade_total {
                            core::mem::swap(&mut state.current, &mut state.target);
                            state.target.clear();
                            state.fade_position = 0;
                            state.fade_total = 0;
                        }
                    }
                }
            } else {
                for slot in 0..slots {
                    let pos = if base_position + slot as u32 >= history_slots {
                        base_position + slot as u32 - history_slots
                    } else {
                        base_position + slot as u32
                    };
                    if hybrid_nz[slot][source] {
                        row.re[pos as usize] = hybrid_re[slot][source];
                        row.im[pos as usize] = hybrid_im[slot][source];
                        row.nonzero_countdown = history_slots;
                    } else if row.nonzero_countdown > 0 {
                        row.re[pos as usize].fill(0.0);
                        row.im[pos as usize].fill(0.0);
                        row.nonzero_countdown -= 1;
                    }
                    if state.fade_total == 0 {
                        render_paths_steady_soa(
                            &mut direct_re[slot],
                            &mut direct_im[slot],
                            &state.current,
                            &row.re,
                            &row.im,
                            pos,
                            hs,
                        );
                        continue;
                    }
                    state.fade_position += 1;
                    let amount =
                        (state.fade_position as f64 / state.fade_total as f64).clamp(0.0, 1.0);
                    render_paths_crossfade_soa(
                        &mut direct_re[slot],
                        &mut direct_im[slot],
                        &state.current,
                        &state.target,
                        &row.re,
                        &row.im,
                        pos,
                        hs,
                        (1.0 - amount) as f32,
                        amount as f32,
                    );
                    if state.fade_position >= state.fade_total {
                        core::mem::swap(&mut state.current, &mut state.target);
                        state.target.clear();
                        state.fade_position = 0;
                        state.fade_total = 0;
                    }
                }
            }
        }
        self.position = (base_position + slots as u32) % history_slots;
        self.processed_slots += slots as i64;

        self.hybrid_synthesis.process_into_flat(
            &self.direct_re,
            &self.direct_im,
            slots,
            &mut self.synthesis.flat,
        );
        self.synthesis.process_from_flat(slots, &mut self.pcm_work);

        for slot in 0..slots {
            let l_base = slot * 2 * QMF;
            let r_base = (slot * 2 + 1) * QMF;
            let s_base = slot * HOP;
            for b in 0..HOP {
                let s = s_base + b;
                let direct_left = self.pcm_work[l_base + b] as f64;
                let direct_right = self.pcm_work[r_base + b] as f64;
                self.output[s * 2] = (direct_left + self.late_pcm[s * 2]) * output_gain;
                self.output[s * 2 + 1] = (direct_right + self.late_pcm[s * 2 + 1]) * output_gain;
            }
        }
    }

    fn allpass(&mut self, line: usize) {
        let source = core::mem::take(&mut self.diffused);
        self.allpass_work.clear();
        self.allpass_work.resize(source.len(), 0.0);
        let gain = self.allpass_gains[line];
        let delay = self.allpass_delays[line];
        let buffer = &mut self.allpass_buffers[line];
        let mut position = self.allpass_positions[line];
        for i in 0..source.len() {
            let delayed = buffer[position as usize];
            let result = delayed - gain * source[i];
            buffer[position as usize] = source[i] + gain * result;
            position = if position + 1 == delay {
                0
            } else {
                position + 1
            };
            self.allpass_work[i] = result;
        }
        self.allpass_positions[line] = position;
    }
}

#[inline]
fn scale_path_f32(path: &mut Path, ratio: f32) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vld1q_f32, vmulq_f32, vst1q_f32};
        let vr = vdupq_n_f32(ratio);
        for ear in 0..2 {
            let rp = path.transfer_re[ear].as_mut_ptr();
            let ip = path.transfer_im[ear].as_mut_ptr();
            let mut b = 0usize;
            while b < HYBRID_PAD {
                vst1q_f32(rp.add(b), vmulq_f32(vld1q_f32(rp.add(b)), vr));
                vst1q_f32(ip.add(b), vmulq_f32(vld1q_f32(ip.add(b)), vr));
                b += 4;
            }
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for ear in 0..2 {
        for b in 0..HYBRID {
            path.transfer_re[ear][b] *= ratio;
            path.transfer_im[ear][b] *= ratio;
        }
    }
}

#[cfg(target_arch = "aarch64")]
#[allow(unsafe_code)]
#[inline]
unsafe fn fast_sincos_f32_neon(
    x: std::arch::aarch64::float32x4_t,
) -> (
    std::arch::aarch64::float32x4_t,
    std::arch::aarch64::float32x4_t,
) {
    use std::arch::aarch64::{
        vaddq_u32, vandq_u32, vbslq_f32, vcvtq_s32_f32, vdupq_n_f32, vdupq_n_u32, veorq_u32,
        vfmaq_f32, vfmsq_f32, vmulq_f32, vreinterpretq_f32_u32, vreinterpretq_u32_f32,
        vreinterpretq_u32_s32, vrndnq_f32, vshlq_n_u32, vtstq_u32,
    };
    let qf = vrndnq_f32(vmulq_f32(x, vdupq_n_f32(2.0 / core::f32::consts::PI)));
    let q = vreinterpretq_u32_s32(vcvtq_s32_f32(qf));
    let r = vfmsq_f32(
        vfmsq_f32(x, qf, vdupq_n_f32(1.570_796_25)),
        qf,
        vdupq_n_f32(7.549_789_4e-8),
    );
    let r2 = vmulq_f32(r, r);
    let sp = vfmaq_f32(
        vdupq_n_f32(-1.666_665_5e-1),
        r2,
        vfmaq_f32(vdupq_n_f32(8.332_161e-3), r2, vdupq_n_f32(-1.951_529_6e-4)),
    );
    let sr = vfmaq_f32(r, vmulq_f32(r, r2), sp);
    let cp = vfmaq_f32(
        vdupq_n_f32(4.166_664_6e-2),
        r2,
        vfmaq_f32(vdupq_n_f32(-1.388_731_6e-3), r2, vdupq_n_f32(2.443_315_7e-5)),
    );
    let cr = vfmaq_f32(
        vfmsq_f32(vdupq_n_f32(1.0), vdupq_n_f32(0.5), r2),
        vmulq_f32(r2, r2),
        cp,
    );
    let swap = vtstq_u32(q, vdupq_n_u32(1));
    let s0 = vbslq_f32(swap, cr, sr);
    let c0 = vbslq_f32(swap, sr, cr);
    let two = vdupq_n_u32(2);
    let s_sign = vshlq_n_u32::<30>(vandq_u32(q, two));
    let c_sign = vshlq_n_u32::<30>(vandq_u32(vaddq_u32(q, vdupq_n_u32(1)), two));
    let s_out = vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(s0), s_sign));
    let c_out = vreinterpretq_f32_u32(veorq_u32(vreinterpretq_u32_f32(c0), c_sign));
    (s_out, c_out)
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn rotate_path_transfer(
    a_re: &[f32],
    a_im: &[f32],
    centers: &[f64; HYBRID],
    centers_f32: &[f32; HYBRID_PAD],
    uniform_tail_step: Option<f64>,
    factor: f64,
    amp: f32,
    d_re: &mut [f32; HYBRID_PAD],
    d_im: &mut [f32; HYBRID_PAD],
) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vmulq_f32, vst1q_f32};
        let arp = a_re.as_ptr();
        let aip = a_im.as_ptr();
        let drp = d_re.as_mut_ptr();
        let dip = d_im.as_mut_ptr();
        let cp = centers_f32.as_ptr();
        let vf = vdupq_n_f32(factor as f32);
        let vamp = vdupq_n_f32(amp);

        if let Some(step) = uniform_tail_step {
            let mut b = 0usize;
            while b < 16 {
                let ang = vmulq_f32(vld1q_f32(cp.add(b)), vf);
                let (sp, cpv) = fast_sincos_f32_neon(ang);
                let cpa = vmulq_f32(cpv, vamp);
                let spa = vmulq_f32(sp, vamp);
                let ar = vld1q_f32(arp.add(b));
                let ai = vld1q_f32(aip.add(b));
                vst1q_f32(drp.add(b), vfmsq_f32(vmulq_f32(ar, cpa), ai, spa));
                vst1q_f32(dip.add(b), vfmaq_f32(vmulq_f32(ar, spa), ai, cpa));
                b += 4;
            }
            let init_ang = [
                (centers[16] * factor) as f32,
                ((centers[16] + step) * factor) as f32,
                ((centers[16] + 2.0 * step) * factor) as f32,
                ((centers[16] + 3.0 * step) * factor) as f32,
            ];
            let (mut sp, mut cpv) = fast_sincos_f32_neon(vld1q_f32(init_ang.as_ptr()));
            sp = vmulq_f32(sp, vamp);
            cpv = vmulq_f32(cpv, vamp);
            let (d4s_s, d4c_s) = (4.0 * step * factor).sin_cos();
            let d4c = vdupq_n_f32(d4c_s as f32);
            let d4s = vdupq_n_f32(d4s_s as f32);
            while b < HYBRID_PAD {
                let ar = vld1q_f32(arp.add(b));
                let ai = vld1q_f32(aip.add(b));
                vst1q_f32(drp.add(b), vfmsq_f32(vmulq_f32(ar, cpv), ai, sp));
                vst1q_f32(dip.add(b), vfmaq_f32(vmulq_f32(ar, sp), ai, cpv));
                let next_c = vfmsq_f32(vmulq_f32(cpv, d4c), sp, d4s);
                let next_s = vfmaq_f32(vmulq_f32(sp, d4c), cpv, d4s);
                cpv = next_c;
                sp = next_s;
                b += 4;
            }
        } else {
            let mut b = 0usize;
            while b < HYBRID_PAD {
                let ang = vmulq_f32(vld1q_f32(cp.add(b)), vf);
                let (sp, cpv) = fast_sincos_f32_neon(ang);
                let cpa = vmulq_f32(cpv, vamp);
                let spa = vmulq_f32(sp, vamp);
                let ar = vld1q_f32(arp.add(b));
                let ai = vld1q_f32(aip.add(b));
                vst1q_f32(drp.add(b), vfmsq_f32(vmulq_f32(ar, cpa), ai, spa));
                vst1q_f32(dip.add(b), vfmaq_f32(vmulq_f32(ar, spa), ai, cpa));
                b += 4;
            }
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let _ = centers_f32;
        if let Some(step) = uniform_tail_step {
            for band in 0..16 {
                let (sin_p, cos_p) = (centers[band] * factor).sin_cos();
                let cpa = cos_p as f32 * amp;
                let spa = sin_p as f32 * amp;
                d_re[band] = a_re[band] * cpa - a_im[band] * spa;
                d_im[band] = a_re[band] * spa + a_im[band] * cpa;
            }
            let (mut sin_p, mut cos_p) = (centers[16] * factor).sin_cos();
            let (ds, dc) = (step * factor).sin_cos();
            for band in 16..HYBRID {
                let cpa = cos_p as f32 * amp;
                let spa = sin_p as f32 * amp;
                d_re[band] = a_re[band] * cpa - a_im[band] * spa;
                d_im[band] = a_re[band] * spa + a_im[band] * cpa;
                let next_cos = cos_p * dc - sin_p * ds;
                let next_sin = sin_p * dc + cos_p * ds;
                cos_p = next_cos;
                sin_p = next_sin;
            }
        } else {
            for band in 0..HYBRID {
                let (sin_p, cos_p) = (centers[band] * factor).sin_cos();
                let cpa = cos_p as f32 * amp;
                let spa = sin_p as f32 * amp;
                d_re[band] = a_re[band] * cpa - a_im[band] * spa;
                d_im[band] = a_re[band] * spa + a_im[band] * cpa;
            }
        }
    }
}

#[inline]
fn hybrid_term_axpy_soa(
    value: f32,
    w_re: &[f32; 16],
    w_im: &[f32; 16],
    start_vec: usize,
    end_vec: usize,
    joined_re: &mut [f32; 16],
    joined_im: &mut [f32; 16],
) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vfmaq_f32, vld1q_f32, vst1q_f32};
        let v = vdupq_n_f32(value);
        let wrp = w_re.as_ptr();
        let wip = w_im.as_ptr();
        let orp = joined_re.as_mut_ptr();
        let oip = joined_im.as_mut_ptr();
        for vec_idx in start_vec..end_vec {
            let off = vec_idx * 4;
            vst1q_f32(orp.add(off), vfmaq_f32(vld1q_f32(orp.add(off)), vld1q_f32(wrp.add(off)), v));
            vst1q_f32(oip.add(off), vfmaq_f32(vld1q_f32(oip.add(off)), vld1q_f32(wip.add(off)), v));
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for i in start_vec * 4..end_vec * 4 {
        joined_re[i] += value * w_re[i];
        joined_im[i] += value * w_im[i];
    }
}

fn accumulate_sh_field_f32(
    aligned_flat: &mut [f32; 4 * HYBRID_PAD],
    field_coeff_t: &[f32],
    basis: &[f32; TERMS],
) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vfmaq_f32, vld1q_f32, vst1q_f32};
        let dst = aligned_flat.as_mut_ptr();
        let base_src = field_coeff_t.as_ptr();
        for chunk in 0..20usize {
            let mut a0 = vdupq_n_f32(0.0);
            let mut a1 = vdupq_n_f32(0.0);
            let mut a2 = vdupq_n_f32(0.0);
            let mut a3 = vdupq_n_f32(0.0);
            let mut p = base_src.add(chunk * TERMS * 16);
            for term in 0..TERMS {
                let sv = vdupq_n_f32(*basis.get_unchecked(term));
                a0 = vfmaq_f32(a0, vld1q_f32(p), sv);
                a1 = vfmaq_f32(a1, vld1q_f32(p.add(4)), sv);
                a2 = vfmaq_f32(a2, vld1q_f32(p.add(8)), sv);
                a3 = vfmaq_f32(a3, vld1q_f32(p.add(12)), sv);
                p = p.add(16);
            }
            let d = dst.add(chunk * 16);
            vst1q_f32(d, a0);
            vst1q_f32(d.add(4), a1);
            vst1q_f32(d.add(8), a2);
            vst1q_f32(d.add(12), a3);
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for chunk in 0..20usize {
        let mut acc = [0.0f32; 16];
        for term in 0..TERMS {
            let s = basis[term];
            if s == 0.0 {
                continue;
            }
            let row = &field_coeff_t[(chunk * TERMS + term) * 16..(chunk * TERMS + term + 1) * 16];
            for i in 0..16 {
                acc[i] += row[i] * s;
            }
        }
        aligned_flat[chunk * 16..chunk * 16 + 16].copy_from_slice(&acc);
    }
}

#[allow(clippy::too_many_arguments)]
#[inline]
fn qmf_synth_dot_128x4_x4(
    s0l: &[f32; FFT_SIZE],
    s0r: &[f32; FFT_SIZE],
    s1l: &[f32; FFT_SIZE],
    s1r: &[f32; FFT_SIZE],
    table: &[f32],
    o0l: &mut [f32; RANK],
    o0r: &mut [f32; RANK],
    o1l: &mut [f32; RANK],
    o1r: &mut [f32; RANK],
) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vaddq_f32, vdupq_n_f32, vfmaq_n_f32, vld1q_f32, vst1q_f32};
        let mut a0l = vdupq_n_f32(0.0);
        let mut a0r = vdupq_n_f32(0.0);
        let mut a1l = vdupq_n_f32(0.0);
        let mut a1r = vdupq_n_f32(0.0);
        let mut b0l = vdupq_n_f32(0.0);
        let mut b0r = vdupq_n_f32(0.0);
        let mut b1l = vdupq_n_f32(0.0);
        let mut b1r = vdupq_n_f32(0.0);
        let tp = table.as_ptr();
        let mut tap = 0usize;
        while tap < FFT_SIZE {
            let w0 = vld1q_f32(tp.add(tap * 4));
            let w1 = vld1q_f32(tp.add(tap * 4 + 4));
            a0l = vfmaq_n_f32(a0l, w0, *s0l.get_unchecked(tap));
            a0r = vfmaq_n_f32(a0r, w0, *s0r.get_unchecked(tap));
            a1l = vfmaq_n_f32(a1l, w0, *s1l.get_unchecked(tap));
            a1r = vfmaq_n_f32(a1r, w0, *s1r.get_unchecked(tap));
            b0l = vfmaq_n_f32(b0l, w1, *s0l.get_unchecked(tap + 1));
            b0r = vfmaq_n_f32(b0r, w1, *s0r.get_unchecked(tap + 1));
            b1l = vfmaq_n_f32(b1l, w1, *s1l.get_unchecked(tap + 1));
            b1r = vfmaq_n_f32(b1r, w1, *s1r.get_unchecked(tap + 1));
            tap += 2;
        }
        vst1q_f32(o0l.as_mut_ptr(), vaddq_f32(a0l, b0l));
        vst1q_f32(o0r.as_mut_ptr(), vaddq_f32(a0r, b0r));
        vst1q_f32(o1l.as_mut_ptr(), vaddq_f32(a1l, b1l));
        vst1q_f32(o1r.as_mut_ptr(), vaddq_f32(a1r, b1r));
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        for tap in 0..FFT_SIZE {
            let w = &table[tap * 4..tap * 4 + 4];
            let (v0l, v0r, v1l, v1r) = (s0l[tap], s0r[tap], s1l[tap], s1r[tap]);
            for r in 0..4 {
                o0l[r] += v0l * w[r];
                o0r[r] += v0r * w[r];
                o1l[r] += v1l * w[r];
                o1r[r] += v1r * w[r];
            }
        }
    }
}

#[inline]
fn qmf_synth_dot_128x4_x2(
    s0l: &[f32; FFT_SIZE],
    s0r: &[f32; FFT_SIZE],
    table: &[f32],
    o0l: &mut [f32; RANK],
    o0r: &mut [f32; RANK],
) {
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vaddq_f32, vdupq_n_f32, vfmaq_n_f32, vld1q_f32, vst1q_f32};
        let mut a0l = vdupq_n_f32(0.0);
        let mut a0r = vdupq_n_f32(0.0);
        let mut b0l = vdupq_n_f32(0.0);
        let mut b0r = vdupq_n_f32(0.0);
        let tp = table.as_ptr();
        let mut tap = 0usize;
        while tap < FFT_SIZE {
            let w0 = vld1q_f32(tp.add(tap * 4));
            let w1 = vld1q_f32(tp.add(tap * 4 + 4));
            a0l = vfmaq_n_f32(a0l, w0, *s0l.get_unchecked(tap));
            a0r = vfmaq_n_f32(a0r, w0, *s0r.get_unchecked(tap));
            b0l = vfmaq_n_f32(b0l, w1, *s0l.get_unchecked(tap + 1));
            b0r = vfmaq_n_f32(b0r, w1, *s0r.get_unchecked(tap + 1));
            tap += 2;
        }
        vst1q_f32(o0l.as_mut_ptr(), vaddq_f32(a0l, b0l));
        vst1q_f32(o0r.as_mut_ptr(), vaddq_f32(a0r, b0r));
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        for tap in 0..FFT_SIZE {
            let w = &table[tap * 4..tap * 4 + 4];
            let (v0l, v0r) = (s0l[tap], s0r[tap]);
            for r in 0..4 {
                o0l[r] += v0l * w[r];
                o0r[r] += v0r * w[r];
            }
        }
    }
}

#[inline]
fn wrap_delay_idx(pos_slots: i32, delay: i32, hs: i32) -> usize {
    let raw = pos_slots - delay;
    let idx = if raw >= hs {
        raw - hs
    } else if raw < 0 {
        raw + hs
    } else {
        raw
    };
    idx as usize
}

fn render_paths_steady_soa(
    out_re: &mut [[f32; HYBRID_PAD]; 2],
    out_im: &mut [[f32; HYBRID_PAD]; 2],
    paths: &[Path],
    hist_re: &[[f32; HYBRID_PAD]],
    hist_im: &[[f32; HYBRID_PAD]],
    position: u32,
    hs: i32,
) {
    if paths.is_empty() {
        return;
    }
    let pos_slots = position as i32 + hs;
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vfmaq_f32, vfmsq_f32, vld1q_f32, vst1q_f32};
        let n = paths.len();
        if n <= 8 {
            for ear in 0..2 {
                let mut idx = [0usize; 8];
                for i in 0..n {
                    idx[i] = wrap_delay_idx(pos_slots, paths[i].delay_slots[ear], hs);
                }
                let orp = out_re[ear].as_mut_ptr();
                let oip = out_im[ear].as_mut_ptr();
                let mut b = 0usize;
                while b < HYBRID_PAD {
                    let mut r0 = vld1q_f32(orp.add(b));
                    let mut r1 = vld1q_f32(orp.add(b + 4));
                    let mut i0 = vld1q_f32(oip.add(b));
                    let mut i1 = vld1q_f32(oip.add(b + 4));
                    for p_i in 0..n {
                        let hi = idx[p_i];
                        let hrp = hist_re.get_unchecked(hi).as_ptr().add(b);
                        let hip = hist_im.get_unchecked(hi).as_ptr().add(b);
                        let trp = paths.get_unchecked(p_i).transfer_re[ear].as_ptr().add(b);
                        let tip = paths.get_unchecked(p_i).transfer_im[ear].as_ptr().add(b);

                        let hr0 = vld1q_f32(hrp);
                        let hi0 = vld1q_f32(hip);
                        let tr0 = vld1q_f32(trp);
                        let ti0 = vld1q_f32(tip);
                        r0 = vfmsq_f32(vfmaq_f32(r0, hr0, tr0), hi0, ti0);
                        i0 = vfmaq_f32(vfmaq_f32(i0, hr0, ti0), hi0, tr0);

                        let hr1 = vld1q_f32(hrp.add(4));
                        let hi1 = vld1q_f32(hip.add(4));
                        let tr1 = vld1q_f32(trp.add(4));
                        let ti1 = vld1q_f32(tip.add(4));
                        r1 = vfmsq_f32(vfmaq_f32(r1, hr1, tr1), hi1, ti1);
                        i1 = vfmaq_f32(vfmaq_f32(i1, hr1, ti1), hi1, tr1);
                    }
                    vst1q_f32(orp.add(b), r0);
                    vst1q_f32(orp.add(b + 4), r1);
                    vst1q_f32(oip.add(b), i0);
                    vst1q_f32(oip.add(b + 4), i1);
                    b += 8;
                }
            }
            return;
        }
    }
    for ear in 0..2 {
        let dst_r = &mut out_re[ear];
        let dst_i = &mut out_im[ear];
        for path in paths {
            let hi = wrap_delay_idx(pos_slots, path.delay_slots[ear], hs);
            let hr = &hist_re[hi];
            let hi_s = &hist_im[hi];
            let tr = &path.transfer_re[ear];
            let ti = &path.transfer_im[ear];
            for b in 0..HYBRID {
                dst_r[b] += hr[b] * tr[b] - hi_s[b] * ti[b];
                dst_i[b] += hr[b] * ti[b] + hi_s[b] * tr[b];
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn render_paths_crossfade_soa(
    out_re: &mut [[f32; HYBRID_PAD]; 2],
    out_im: &mut [[f32; HYBRID_PAD]; 2],
    cur_paths: &[Path],
    tgt_paths: &[Path],
    hist_re: &[[f32; HYBRID_PAD]],
    hist_im: &[[f32; HYBRID_PAD]],
    position: u32,
    hs: i32,
    scale_cur: f32,
    scale_tgt: f32,
) {
    let pos_slots = position as i32 + hs;
    #[cfg(target_arch = "aarch64")]
    #[allow(unsafe_code)]
    unsafe {
        use std::arch::aarch64::{vdupq_n_f32, vfmaq_f32, vfmsq_f32, vld1q_f32, vst1q_f32};
        let nc = if scale_cur != 0.0 { cur_paths.len() } else { 0 };
        let nt = if scale_tgt != 0.0 { tgt_paths.len() } else { 0 };
        if nc <= 8 && nt <= 8 {
            let vsc = vdupq_n_f32(scale_cur);
            let vst = vdupq_n_f32(scale_tgt);
            for ear in 0..2 {
                let mut idx_c = [0usize; 8];
                for i in 0..nc {
                    idx_c[i] = wrap_delay_idx(pos_slots, cur_paths[i].delay_slots[ear], hs);
                }
                let mut idx_t = [0usize; 8];
                for i in 0..nt {
                    idx_t[i] = wrap_delay_idx(pos_slots, tgt_paths[i].delay_slots[ear], hs);
                }
                let orp = out_re[ear].as_mut_ptr();
                let oip = out_im[ear].as_mut_ptr();
                let mut b = 0usize;
                while b < HYBRID_PAD {
                    let mut or0 = vld1q_f32(orp.add(b));
                    let mut or1 = vld1q_f32(orp.add(b + 4));
                    let mut oi0 = vld1q_f32(oip.add(b));
                    let mut oi1 = vld1q_f32(oip.add(b + 4));
                    if nc > 0 {
                        let mut cr0 = vdupq_n_f32(0.0);
                        let mut cr1 = vdupq_n_f32(0.0);
                        let mut ci0 = vdupq_n_f32(0.0);
                        let mut ci1 = vdupq_n_f32(0.0);
                        for p_i in 0..nc {
                            let hi = idx_c[p_i];
                            let hrp = hist_re.get_unchecked(hi).as_ptr().add(b);
                            let hip = hist_im.get_unchecked(hi).as_ptr().add(b);
                            let trp =
                                cur_paths.get_unchecked(p_i).transfer_re[ear].as_ptr().add(b);
                            let tip =
                                cur_paths.get_unchecked(p_i).transfer_im[ear].as_ptr().add(b);

                            let hr0 = vld1q_f32(hrp);
                            let hi0 = vld1q_f32(hip);
                            let tr0 = vld1q_f32(trp);
                            let ti0 = vld1q_f32(tip);
                            cr0 = vfmsq_f32(vfmaq_f32(cr0, hr0, tr0), hi0, ti0);
                            ci0 = vfmaq_f32(vfmaq_f32(ci0, hr0, ti0), hi0, tr0);

                            let hr1 = vld1q_f32(hrp.add(4));
                            let hi1 = vld1q_f32(hip.add(4));
                            let tr1 = vld1q_f32(trp.add(4));
                            let ti1 = vld1q_f32(tip.add(4));
                            cr1 = vfmsq_f32(vfmaq_f32(cr1, hr1, tr1), hi1, ti1);
                            ci1 = vfmaq_f32(vfmaq_f32(ci1, hr1, ti1), hi1, tr1);
                        }
                        or0 = vfmaq_f32(or0, cr0, vsc);
                        or1 = vfmaq_f32(or1, cr1, vsc);
                        oi0 = vfmaq_f32(oi0, ci0, vsc);
                        oi1 = vfmaq_f32(oi1, ci1, vsc);
                    }
                    if nt > 0 {
                        let mut tr_0 = vdupq_n_f32(0.0);
                        let mut tr_1 = vdupq_n_f32(0.0);
                        let mut ti_0 = vdupq_n_f32(0.0);
                        let mut ti_1 = vdupq_n_f32(0.0);
                        for p_i in 0..nt {
                            let hi = idx_t[p_i];
                            let hrp = hist_re.get_unchecked(hi).as_ptr().add(b);
                            let hip = hist_im.get_unchecked(hi).as_ptr().add(b);
                            let trp =
                                tgt_paths.get_unchecked(p_i).transfer_re[ear].as_ptr().add(b);
                            let tip =
                                tgt_paths.get_unchecked(p_i).transfer_im[ear].as_ptr().add(b);

                            let hr0 = vld1q_f32(hrp);
                            let hi0 = vld1q_f32(hip);
                            let tr0 = vld1q_f32(trp);
                            let ti0 = vld1q_f32(tip);
                            tr_0 = vfmsq_f32(vfmaq_f32(tr_0, hr0, tr0), hi0, ti0);
                            ti_0 = vfmaq_f32(vfmaq_f32(ti_0, hr0, ti0), hi0, tr0);

                            let hr1 = vld1q_f32(hrp.add(4));
                            let hi1 = vld1q_f32(hip.add(4));
                            let tr1 = vld1q_f32(trp.add(4));
                            let ti1 = vld1q_f32(tip.add(4));
                            tr_1 = vfmsq_f32(vfmaq_f32(tr_1, hr1, tr1), hi1, ti1);
                            ti_1 = vfmaq_f32(vfmaq_f32(ti_1, hr1, ti1), hi1, tr1);
                        }
                        or0 = vfmaq_f32(or0, tr_0, vst);
                        or1 = vfmaq_f32(or1, tr_1, vst);
                        oi0 = vfmaq_f32(oi0, ti_0, vst);
                        oi1 = vfmaq_f32(oi1, ti_1, vst);
                    }
                    vst1q_f32(orp.add(b), or0);
                    vst1q_f32(orp.add(b + 4), or1);
                    vst1q_f32(oip.add(b), oi0);
                    vst1q_f32(oip.add(b + 4), oi1);
                    b += 8;
                }
            }
            return;
        }
    }
    for &(paths, scale) in &[(cur_paths, scale_cur), (tgt_paths, scale_tgt)] {
        if paths.is_empty() || scale == 0.0 {
            continue;
        }
        for ear in 0..2 {
            let dst_r = &mut out_re[ear];
            let dst_i = &mut out_im[ear];
            for path in paths {
                let hi = wrap_delay_idx(pos_slots, path.delay_slots[ear], hs);
                let hr = &hist_re[hi];
                let hi_s = &hist_im[hi];
                let tr = &path.transfer_re[ear];
                let ti = &path.transfer_im[ear];
                for b in 0..HYBRID {
                    let xr = hr[b] * scale;
                    let xi = hi_s[b] * scale;
                    dst_r[b] += xr * tr[b] - xi * ti[b];
                    dst_i[b] += xr * ti[b] + xi * tr[b];
                }
            }
        }
    }
}

const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn rotate(matrix: &[[f64; 3]; 3], vector: &[f64; 3]) -> [f64; 3] {
    let mut out = [0.0f64; 3];
    for row in 0..3 {
        out[row] = matrix[row][0] * vector[0] + matrix[row][1] * vector[1] + matrix[row][2] * vector[2];
    }
    out
}

/// The world -> head rotation for [`BinauralRenderer::set_listener_pose`], in ADM axes (+X right,
/// +Y front, +Z up): the head turns left by `yaw`, then looks up by `pitch`, then tilts its right
/// ear down by `roll` (radians).  All zero gives the identity.
pub fn head_rotation(yaw: f64, pitch: f64, roll: f64) -> [[f64; 3]; 3] {
    if yaw == 0.0 && pitch == 0.0 && roll == 0.0 {
        return IDENTITY;
    }
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sr, cr) = roll.sin_cos();
    let turn = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
    let nod = [[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]];
    let tilt = [[cr, 0.0, sr], [0.0, 1.0, 0.0], [-sr, 0.0, cr]];
    let product = |a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]| {
        let mut out = [[0.0f64; 3]; 3];
        for row in 0..3 {
            for column in 0..3 {
                out[row][column] = (0..3).map(|k| a[row][k] * b[k][column]).sum();
            }
        }
        out
    };
    // The head's orientation in the world, transposed: world directions in the head's frame
    let orientation = product(&product(&turn, &nod), &tilt);
    let mut inverse = [[0.0f64; 3]; 3];
    for row in 0..3 {
        for column in 0..3 {
            inverse[row][column] = orientation[column][row];
        }
    }
    inverse
}

/// Where the renderer places an ADM position, in metres from the listening position: the
/// position scaled by the profile's distance (the visualisation and the focus use this too).
pub fn source_offset(position: &[f64; 3], profile: u32) -> [f64; 3] {
    let scale = DISTANCE_M[(profile as usize).min(2)];
    [position[0] * scale, position[1] * scale, position[2] * scale]
}

fn normalize_adm(position: &[f64; 3]) -> ([f64; 3], f64) {
    let r = (position[0] * position[0] + position[1] * position[1] + position[2] * position[2]).sqrt();
    if r > 1.0e-15 {
        ([position[0] / r, position[1] / r, position[2] / r], r)
    } else {
        ([0.0, 1.0, 0.0], r)
    }
}

#[cfg(test)]
mod hrtf_regression {
    use super::*;
    use crate::jochrtf::{builtin_kernels, load_jochrtf};

    const D2: &[u8] = include_bytes!("../../../web/joc/hrtf/D2.jochrtf");
    const H3: &[u8] = include_bytes!("../../../web/joc/hrtf/H3.jochrtf");

    fn render_impulse(field: &crate::jochrtf::Field, position: [f64; 3]) -> (f64, f64) {
        render_posed(field, position, None)
    }

    fn render_posed(
        field: &crate::jochrtf::Field,
        position: [f64; 3],
        pose: Option<([[f64; 3]; 3], [f64; 3])>,
    ) -> (f64, f64) {
        let mut renderer = Box::new(BinauralRenderer::new());
        renderer
            .configure_kernels(&builtin_kernels())
            .expect("kernels");
        renderer.configure_field(field).expect("field");
        renderer.configure_room(&RoomConstants::default()).expect("room");
        if let Some((rotation, walk)) = pose {
            renderer.set_listener_pose(&rotation, &walk);
        }
        renderer
            .set_source(0, &position, 1, 1.0, true, false, false)
            .expect("source");
        let mut left = 0.0;
        let mut right = 0.0;
        let mut input = vec![0.0f64; 16 * 512];
        input[0] = 1.0;
        let mut output = vec![0.0f64; 512 * 2];
        for block in 0..24 {
            let written = renderer.process(&input, 512, 1.0, &mut output).expect("process");
            for frame in 0..written {
                left += output[frame * 2] * output[frame * 2];
                right += output[frame * 2 + 1] * output[frame * 2 + 1];
            }
            if block == 0 {
                input[0] = 0.0;
            }
        }
        (left, right)
    }

    #[test]
    fn every_shipped_field_loads_with_the_expected_shape() {
        for (name, bytes) in [("D2", D2), ("H3", H3)] {
            let field = load_jochrtf(bytes).expect(name);
            assert_eq!(field.coefficients.len(), 36 * 2 * 77 * 2, "{name} coefficients");
            assert_eq!(field.band_centers_hz.len(), 77, "{name} bands");
            assert_eq!(field.order, 5, "{name} order");
        }
    }

    #[test]
    fn hrtf_maps_adm_left_and_right_to_the_matching_ear() {
        // The renderer owns several megabyte-sized filter histories, so run it
        // on a thread with an explicit stack rather than the 2 MiB test default.
        std::thread::Builder::new()
            .stack_size(64 * 1024 * 1024)
            .spawn(|| {
                let field = load_jochrtf(D2).expect("D2");
                let (left_l, left_r) = render_impulse(&field, [-1.0, 0.0, 0.0]);
                let (right_l, right_r) = render_impulse(&field, [1.0, 0.0, 0.0]);
                let (front_l, front_r) = render_impulse(&field, [0.0, 1.0, 0.0]);
                assert!(left_l > left_r * 1.2, "ADM left: L={left_l} R={left_r}");
                assert!(right_r > right_l * 1.2, "ADM right: L={right_l} R={right_r}");
                let balance = (front_l - front_r).abs() / (front_l + front_r);
                assert!(balance < 0.2, "front is not centred: L={front_l} R={front_r}");
            })
            .expect("spawn")
            .join()
            .expect("hrtf direction test");
    }

    #[test]
    fn head_rotation_turns_the_scene_the_other_way() {
        let left = head_rotation(std::f64::consts::FRAC_PI_2, 0.0, 0.0);
        let front = rotate(&left, &[0.0, 1.0, 0.0]);
        assert!((front[0] - 1.0).abs() < 1e-12 && front[1].abs() < 1e-12, "{front:?}");
        let up = rotate(&head_rotation(0.0, std::f64::consts::FRAC_PI_2, 0.0), &[0.0, 1.0, 0.0]);
        assert!((up[2] + 1.0).abs() < 1e-12, "looking up puts the front below: {up:?}");
        assert_eq!(head_rotation(0.0, 0.0, 0.0), IDENTITY);
    }

    #[test]
    fn listener_pose_moves_the_image() {
        std::thread::Builder::new()
            .stack_size(64 * 1024 * 1024)
            .spawn(|| {
                let field = load_jochrtf(D2).expect("D2");
                let front = [0.0, 1.0, 0.0];
                let plain = render_impulse(&field, front);
                // The identity pose renders exactly as without one
                assert_eq!(render_posed(&field, front, Some((IDENTITY, [0.0; 3]))), plain);
                let quarter = std::f64::consts::FRAC_PI_2;
                let (l, r) = render_posed(&field, front, Some((head_rotation(quarter, 0.0, 0.0), [0.0; 3])));
                assert!(r > l * 1.2, "head turned left: the front source is on the right: L={l} R={r}");
                let (l, r) = render_posed(&field, front, Some((head_rotation(-quarter, 0.0, 0.0), [0.0; 3])));
                assert!(l > r * 1.2, "head turned right: the front source is on the left: L={l} R={r}");
                // Walking 1.5 m towards the source (2.19 m ahead) brings it closer and louder
                let (l, r) = render_posed(&field, front, Some((IDENTITY, [0.0, 1.5, 0.0])));
                assert!(l + r > (plain.0 + plain.1) * 2.0, "closer: {} vs {}", l + r, plain.0 + plain.1);
                // Walking past it puts it behind, still centred
                let (l, r) = render_posed(&field, front, Some((IDENTITY, [0.0, 4.0, 0.0])));
                assert!((l - r).abs() / (l + r) < 0.2, "behind is centred: L={l} R={r}");
            })
            .expect("spawn")
            .join()
            .expect("pose test");
    }
}
