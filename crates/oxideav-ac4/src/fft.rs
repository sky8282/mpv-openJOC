//! Mixed-radix complex DFT plans shared by the MDCT / IMDCT pair.
//!
//! The AC-4 transform lengths (TS 103 190-1 §5.5.3) are `2^a · 3^b ·
//! 5^c`: the `N/2`-point complex transform the §5.5.2.2 IMDCT needs is
//! therefore built from radix-2 / 3 / 4 / 5 stages (any other prime
//! factor falls back to a direct `p`-point stage, so every length is
//! supported). Arithmetic is `f64` throughout; a plan is computed once
//! per length and cached per thread ([`plan`]).

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// A complex DFT of one fixed length.
///
/// `forward` computes `Y[k] = Σ_n y[n]·e^{−2πj·kn/len}`, `inverse` the
/// conjugate kernel (`e^{+2πj·kn/len}`), both unnormalised.
#[derive(Debug)]
pub(crate) struct FftPlan {
    len: usize,
    /// Prime-ish factors, outermost stage first.
    factors: Vec<usize>,
    /// `e^{−2πj·i/len}` for `i` in `0..len`.
    tw_re: Vec<f64>,
    tw_im: Vec<f64>,
}

const C3: f64 = -0.5;
const S3: f64 = -0.866_025_403_784_438_6;
const C5_1: f64 = 0.309_016_994_374_947_45;
const S5_1: f64 = -0.951_056_516_295_153_5;
const C5_2: f64 = -0.809_016_994_374_947_5;
const S5_2: f64 = -0.587_785_252_292_473_1;

impl FftPlan {
    fn new(len: usize) -> Self {
        let mut factors = Vec::new();
        let mut rest = len.max(1);
        for &p in &[5usize, 3] {
            while rest.is_multiple_of(p) {
                factors.push(p);
                rest /= p;
            }
        }
        let mut pow4 = 0usize;
        while rest.is_multiple_of(4) {
            pow4 += 1;
            rest /= 4;
        }
        if rest.is_multiple_of(2) {
            factors.push(2);
            rest /= 2;
        }
        for _ in 0..pow4 {
            factors.push(4);
        }
        let mut p = 7;
        while rest > 1 {
            if rest.is_multiple_of(p) {
                factors.push(p);
                rest /= p;
            } else {
                p += 2;
            }
        }
        let mut tw_re = Vec::with_capacity(len);
        let mut tw_im = Vec::with_capacity(len);
        for i in 0..len {
            let a = -2.0 * std::f64::consts::PI * i as f64 / len as f64;
            let (s, c) = a.sin_cos();
            tw_re.push(c);
            tw_im.push(s);
        }
        Self {
            len,
            factors,
            tw_re,
            tw_im,
        }
    }

    pub(crate) fn len(&self) -> usize {
        self.len
    }

    pub(crate) fn forward(&self, re: &mut [f64], im: &mut [f64], scratch: &mut FftScratch) {
        self.run(re, im, scratch);
    }

    pub(crate) fn inverse(&self, re: &mut [f64], im: &mut [f64], scratch: &mut FftScratch) {
        self.run(im, re, scratch);
    }

    fn run(&self, re: &mut [f64], im: &mut [f64], scratch: &mut FftScratch) {
        let n = self.len;
        debug_assert_eq!(re.len(), n);
        debug_assert_eq!(im.len(), n);
        if n <= 1 {
            return;
        }
        if scratch.re.len() < n {
            scratch.re.resize(n, 0.0);
        }
        if scratch.im.len() < n {
            scratch.im.resize(n, 0.0);
        }
        let mut src_is_inout = true;
        let mut m = 1usize;
        for &p in &self.factors {
            if src_is_inout {
                self.stockham_stage(
                    re,
                    im,
                    &mut scratch.re[..n],
                    &mut scratch.im[..n],
                    m,
                    p,
                );
            } else {
                self.stockham_stage(
                    &scratch.re[..n],
                    &scratch.im[..n],
                    re,
                    im,
                    m,
                    p,
                );
            }
            m *= p;
            src_is_inout = !src_is_inout;
        }
        if !src_is_inout {
            re.copy_from_slice(&scratch.re[..n]);
            im.copy_from_slice(&scratch.im[..n]);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn stockham_stage(
        &self,
        src_re: &[f64],
        src_im: &[f64],
        dst_re: &mut [f64],
        dst_im: &mut [f64],
        m: usize,
        p: usize,
    ) {
        let n = self.len;
        let q_next = n / (m * p);
        let stride_in = q_next * m;
        let (twr, twi) = (&self.tw_re, &self.tw_im);
        match p {
            2 => {
                if m == 1 {
                    for j in 0..q_next {
                        let a_re = src_re[j];
                        let a_im = src_im[j];
                        let b_re = src_re[j + stride_in];
                        let b_im = src_im[j + stride_in];
                        let o = j * 2;
                        dst_re[o] = a_re + b_re;
                        dst_im[o] = a_im + b_im;
                        dst_re[o + 1] = a_re - b_re;
                        dst_im[o + 1] = a_im - b_im;
                    }
                } else {
                    for j in 0..q_next {
                        let in0 = j * m;
                        let in1 = in0 + stride_in;
                        let out0 = (j * 2) * m;
                        let out1 = out0 + m;
                        for k in 0..m {
                            let t = k * q_next;
                            let wr = twr[t];
                            let wi = twi[t];
                            let ar = src_re[in0 + k];
                            let ai = src_im[in0 + k];
                            let r1 = src_re[in1 + k];
                            let i1 = src_im[in1 + k];
                            let br = r1 * wr - i1 * wi;
                            let bi = r1 * wi + i1 * wr;
                            dst_re[out0 + k] = ar + br;
                            dst_im[out0 + k] = ai + bi;
                            dst_re[out1 + k] = ar - br;
                            dst_im[out1 + k] = ai - bi;
                        }
                    }
                }
            }
            3 => {
                if m == 1 {
                    for j in 0..q_next {
                        let i1 = j + stride_in;
                        let i2 = i1 + stride_in;
                        let (ar, ai) = (src_re[j], src_im[j]);
                        let (br, bi) = (src_re[i1], src_im[i1]);
                        let (cr, ci) = (src_re[i2], src_im[i2]);
                        let (t1r, t1i) = (br + cr, bi + ci);
                        let (t2r, t2i) = (ar + C3 * t1r, ai + C3 * t1i);
                        let (t3r, t3i) = (S3 * (br - cr), S3 * (bi - ci));
                        let o = j * 3;
                        dst_re[o] = ar + t1r;
                        dst_im[o] = ai + t1i;
                        dst_re[o + 1] = t2r - t3i;
                        dst_im[o + 1] = t2i + t3r;
                        dst_re[o + 2] = t2r + t3i;
                        dst_im[o + 2] = t2i - t3r;
                    }
                } else {
                    for j in 0..q_next {
                        let in0 = j * m;
                        let in1 = in0 + stride_in;
                        let in2 = in1 + stride_in;
                        let out0 = (j * 3) * m;
                        let out1 = out0 + m;
                        let out2 = out1 + m;
                        for k in 0..m {
                            let t1 = k * q_next;
                            let (w1r, w1i) = (twr[t1], twi[t1]);
                            let (w2r, w2i) = (twr[2 * t1], twi[2 * t1]);
                            let (ar, ai) = (src_re[in0 + k], src_im[in0 + k]);
                            let (r1, i1) = (src_re[in1 + k], src_im[in1 + k]);
                            let (r2, i2) = (src_re[in2 + k], src_im[in2 + k]);
                            let (br, bi) = (r1 * w1r - i1 * w1i, r1 * w1i + i1 * w1r);
                            let (cr, ci) = (r2 * w2r - i2 * w2i, r2 * w2i + i2 * w2r);
                            let (s1r, s1i) = (br + cr, bi + ci);
                            let (s2r, s2i) = (ar + C3 * s1r, ai + C3 * s1i);
                            let (s3r, s3i) = (S3 * (br - cr), S3 * (bi - ci));
                            dst_re[out0 + k] = ar + s1r;
                            dst_im[out0 + k] = ai + s1i;
                            dst_re[out1 + k] = s2r - s3i;
                            dst_im[out1 + k] = s2i + s3r;
                            dst_re[out2 + k] = s2r + s3i;
                            dst_im[out2 + k] = s2i - s3r;
                        }
                    }
                }
            }
            4 => {
                if m == 1 {
                    for j in 0..q_next {
                        let i1 = j + stride_in;
                        let i2 = i1 + stride_in;
                        let i3 = i2 + stride_in;
                        let (ar, ai) = (src_re[j], src_im[j]);
                        let (br, bi) = (src_re[i1], src_im[i1]);
                        let (cr, ci) = (src_re[i2], src_im[i2]);
                        let (dr, di) = (src_re[i3], src_im[i3]);
                        let (s0r, s0i) = (ar + cr, ai + ci);
                        let (s1r, s1i) = (ar - cr, ai - ci);
                        let (s2r, s2i) = (br + dr, bi + di);
                        let (s3r, s3i) = (br - dr, bi - di);
                        let o = j * 4;
                        dst_re[o] = s0r + s2r;
                        dst_im[o] = s0i + s2i;
                        dst_re[o + 1] = s1r + s3i;
                        dst_im[o + 1] = s1i - s3r;
                        dst_re[o + 2] = s0r - s2r;
                        dst_im[o + 2] = s0i - s2i;
                        dst_re[o + 3] = s1r - s3i;
                        dst_im[o + 3] = s1i + s3r;
                    }
                } else {
                    for j in 0..q_next {
                        let in0 = j * m;
                        let in1 = in0 + stride_in;
                        let in2 = in1 + stride_in;
                        let in3 = in2 + stride_in;
                        let out0 = (j * 4) * m;
                        let out1 = out0 + m;
                        let out2 = out1 + m;
                        let out3 = out2 + m;
                        for k in 0..m {
                            let t1 = k * q_next;
                            let (w1r, w1i) = (twr[t1], twi[t1]);
                            let (w2r, w2i) = (twr[2 * t1], twi[2 * t1]);
                            let (w3r, w3i) = (twr[3 * t1], twi[3 * t1]);
                            let (ar, ai) = (src_re[in0 + k], src_im[in0 + k]);
                            let (r1, i1) = (src_re[in1 + k], src_im[in1 + k]);
                            let (r2, i2) = (src_re[in2 + k], src_im[in2 + k]);
                            let (r3, i3) = (src_re[in3 + k], src_im[in3 + k]);
                            let (br, bi) = (r1 * w1r - i1 * w1i, r1 * w1i + i1 * w1r);
                            let (cr, ci) = (r2 * w2r - i2 * w2i, r2 * w2i + i2 * w2r);
                            let (dr, di) = (r3 * w3r - i3 * w3i, r3 * w3i + i3 * w3r);
                            let (s0r, s0i) = (ar + cr, ai + ci);
                            let (s1r, s1i) = (ar - cr, ai - ci);
                            let (s2r, s2i) = (br + dr, bi + di);
                            let (s3r, s3i) = (br - dr, bi - di);
                            dst_re[out0 + k] = s0r + s2r;
                            dst_im[out0 + k] = s0i + s2i;
                            dst_re[out1 + k] = s1r + s3i;
                            dst_im[out1 + k] = s1i - s3r;
                            dst_re[out2 + k] = s0r - s2r;
                            dst_im[out2 + k] = s0i - s2i;
                            dst_re[out3 + k] = s1r - s3i;
                            dst_im[out3 + k] = s1i + s3r;
                        }
                    }
                }
            }
            5 => {
                if m == 1 {
                    for j in 0..q_next {
                        let i1 = j + stride_in;
                        let i2 = i1 + stride_in;
                        let i3 = i2 + stride_in;
                        let i4 = i3 + stride_in;
                        let (x0r, x0i) = (src_re[j], src_im[j]);
                        let (x1r, x1i) = (src_re[i1], src_im[i1]);
                        let (x2r, x2i) = (src_re[i2], src_im[i2]);
                        let (x3r, x3i) = (src_re[i3], src_im[i3]);
                        let (x4r, x4i) = (src_re[i4], src_im[i4]);
                        let (t1r, t1i) = (x1r + x4r, x1i + x4i);
                        let (t2r, t2i) = (x2r + x3r, x2i + x3i);
                        let (t3r, t3i) = (x1r - x4r, x1i - x4i);
                        let (t4r, t4i) = (x2r - x3r, x2i - x3i);
                        let (m1r, m1i) = (
                            x0r + C5_1 * t1r + C5_2 * t2r,
                            x0i + C5_1 * t1i + C5_2 * t2i,
                        );
                        let (m2r, m2i) = (
                            x0r + C5_2 * t1r + C5_1 * t2r,
                            x0i + C5_2 * t1i + C5_1 * t2i,
                        );
                        let (s1r, s1i) = (S5_1 * t3r + S5_2 * t4r, S5_1 * t3i + S5_2 * t4i);
                        let (s2r, s2i) = (S5_2 * t3r - S5_1 * t4r, S5_2 * t3i - S5_1 * t4i);
                        let o = j * 5;
                        dst_re[o] = x0r + t1r + t2r;
                        dst_im[o] = x0i + t1i + t2i;
                        dst_re[o + 1] = m1r - s1i;
                        dst_im[o + 1] = m1i + s1r;
                        dst_re[o + 2] = m2r - s2i;
                        dst_im[o + 2] = m2i + s2r;
                        dst_re[o + 3] = m2r + s2i;
                        dst_im[o + 3] = m2i - s2r;
                        dst_re[o + 4] = m1r + s1i;
                        dst_im[o + 4] = m1i - s1r;
                    }
                } else {
                    for j in 0..q_next {
                        let in0 = j * m;
                        let in1 = in0 + stride_in;
                        let in2 = in1 + stride_in;
                        let in3 = in2 + stride_in;
                        let in4 = in3 + stride_in;
                        let out0 = (j * 5) * m;
                        let out1 = out0 + m;
                        let out2 = out1 + m;
                        let out3 = out2 + m;
                        let out4 = out3 + m;
                        for k in 0..m {
                            let t1 = k * q_next;
                            let (w1r, w1i) = (twr[t1], twi[t1]);
                            let (w2r, w2i) = (twr[2 * t1], twi[2 * t1]);
                            let (w3r, w3i) = (twr[3 * t1], twi[3 * t1]);
                            let (w4r, w4i) = (twr[4 * t1], twi[4 * t1]);
                            let (x0r, x0i) = (src_re[in0 + k], src_im[in0 + k]);
                            let (r1, i1) = (src_re[in1 + k], src_im[in1 + k]);
                            let (r2, i2) = (src_re[in2 + k], src_im[in2 + k]);
                            let (r3, i3) = (src_re[in3 + k], src_im[in3 + k]);
                            let (r4, i4) = (src_re[in4 + k], src_im[in4 + k]);
                            let (x1r, x1i) = (r1 * w1r - i1 * w1i, r1 * w1i + i1 * w1r);
                            let (x2r, x2i) = (r2 * w2r - i2 * w2i, r2 * w2i + i2 * w2r);
                            let (x3r, x3i) = (r3 * w3r - i3 * w3i, r3 * w3i + i3 * w3r);
                            let (x4r, x4i) = (r4 * w4r - i4 * w4i, r4 * w4i + i4 * w4r);
                            let (u1r, u1i) = (x1r + x4r, x1i + x4i);
                            let (u2r, u2i) = (x2r + x3r, x2i + x3i);
                            let (u3r, u3i) = (x1r - x4r, x1i - x4i);
                            let (u4r, u4i) = (x2r - x3r, x2i - x3i);
                            let (m1r, m1i) = (
                                x0r + C5_1 * u1r + C5_2 * u2r,
                                x0i + C5_1 * u1i + C5_2 * u2i,
                            );
                            let (m2r, m2i) = (
                                x0r + C5_2 * u1r + C5_1 * u2r,
                                x0i + C5_2 * u1i + C5_1 * u2i,
                            );
                            let (s1r, s1i) = (S5_1 * u3r + S5_2 * u4r, S5_1 * u3i + S5_2 * u4i);
                            let (s2r, s2i) = (S5_2 * u3r - S5_1 * u4r, S5_2 * u3i - S5_1 * u4i);
                            dst_re[out0 + k] = x0r + u1r + u2r;
                            dst_im[out0 + k] = x0i + u1i + u2i;
                            dst_re[out1 + k] = m1r - s1i;
                            dst_im[out1 + k] = m1i + s1r;
                            dst_re[out2 + k] = m2r - s2i;
                            dst_im[out2 + k] = m2i + s2r;
                            dst_re[out3 + k] = m2r + s2i;
                            dst_im[out3 + k] = m2i - s2r;
                            dst_re[out4 + k] = m1r + s1i;
                            dst_im[out4 + k] = m1i - s1r;
                        }
                    }
                }
            }
            _ => {
                let mut vr = vec![0.0f64; p];
                let mut vi = vec![0.0f64; p];
                for j in 0..q_next {
                    for k in 0..m {
                        vr[0] = src_re[j * m + k];
                        vi[0] = src_im[j * m + k];
                        for r in 1..p {
                            let idx = j * m + r * stride_in + k;
                            let t = (r * k * q_next) % n;
                            let (wr, wi) = (twr[t], twi[t]);
                            vr[r] = src_re[idx] * wr - src_im[idx] * wi;
                            vi[r] = src_re[idx] * wi + src_im[idx] * wr;
                        }
                        for s in 0..p {
                            let mut accr = vr[0];
                            let mut acci = vi[0];
                            for r in 1..p {
                                let t = (r * s * stride_in) % n;
                                accr += vr[r] * twr[t] - vi[r] * twi[t];
                                acci += vr[r] * twi[t] + vi[r] * twr[t];
                            }
                            let o = (j * p + s) * m + k;
                            dst_re[o] = accr;
                            dst_im[o] = acci;
                        }
                    }
                }
            }
        }
    }
}

/// Reusable work buffers for [`FftPlan`] transforms.
#[derive(Debug, Default)]
pub(crate) struct FftScratch {
    re: Vec<f64>,
    im: Vec<f64>,
}

thread_local! {
    static PLANS: RefCell<HashMap<usize, Rc<FftPlan>>> = RefCell::new(HashMap::new());
}

/// The per-thread shared plan for a `len`-point transform.
pub(crate) fn plan(len: usize) -> Rc<FftPlan> {
    PLANS.with(|p| {
        p.borrow_mut()
            .entry(len)
            .or_insert_with(|| Rc::new(FftPlan::new(len)))
            .clone()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn direct(re: &[f64], im: &[f64], sign: f64) -> (Vec<f64>, Vec<f64>) {
        let n = re.len();
        let mut or = vec![0.0; n];
        let mut oi = vec![0.0; n];
        for k in 0..n {
            for t in 0..n {
                let a = sign * 2.0 * std::f64::consts::PI * (k * t % n) as f64 / n as f64;
                or[k] += re[t] * a.cos() - im[t] * a.sin();
                oi[k] += re[t] * a.sin() + im[t] * a.cos();
            }
        }
        (or, oi)
    }

    #[test]
    fn plans_match_the_direct_sum_for_every_ac4_length() {
        for &n in &[
            1usize, 2, 3, 4, 5, 7, 8, 12, 15, 48, 60, 64, 96, 120, 128, 192, 240, 256, 384, 480,
            512, 768, 960, 1024, 14,
        ] {
            let mut re: Vec<f64> = (0..n)
                .map(|i| ((i * 37 + 11) % 101) as f64 - 50.0)
                .collect();
            let mut im: Vec<f64> = (0..n).map(|i| ((i * 53 + 7) % 89) as f64 - 44.0).collect();
            let (er, ei) = direct(&re, &im, -1.0);
            let (ir, ii) = direct(&re, &im, 1.0);
            let p = plan(n);
            assert_eq!(p.len(), n);
            let mut s = FftScratch::default();
            let (mut fr, mut fi) = (re.clone(), im.clone());
            p.forward(&mut fr, &mut fi, &mut s);
            p.inverse(&mut re, &mut im, &mut s);
            let tol = 1e-8 * n as f64;
            for k in 0..n {
                assert!(
                    (fr[k] - er[k]).abs() < tol && (fi[k] - ei[k]).abs() < tol,
                    "fwd {n} {k}"
                );
                assert!(
                    (re[k] - ir[k]).abs() < tol && (im[k] - ii[k]).abs() < tol,
                    "inv {n} {k}"
                );
            }
        }
    }
}
