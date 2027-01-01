//! JOC object reconstruction: 5/7-channel core PCM -> 16-channel objects.
//!
//! A port of `eac3joc_core.cpp` with its float64 arithmetic, table order and
//! frame-state layout preserved.  Channel 0 of the output is the delayed,
//! clipped LFE; channels 1..15 are the reconstructed objects, each already scaled
//! by the frame's clipgain and by the caller's gain.

use crate::tables_qmf as tables;
use crate::{FRAME_SAMPLES, LFE_DELAY_SAMPLES, MAX_CORE_CHANNELS, MAX_DPOINTS, MAX_OBJECTS,
            MAX_PARAMETER_BANDS, OUTPUT_CHANNELS, SUBBANDS, TIMESLOTS};

use std::f64::consts::PI;

#[derive(Clone, Copy, Default)]
struct Complex {
    re: f64,
    im: f64,
}

#[inline]
fn cmul(a: Complex, b: Complex) -> Complex {
    Complex {
        re: a.re * b.re - a.im * b.im,
        im: a.re * b.im + a.im * b.re,
    }
}

#[inline]
fn clamp_unit(value: f64) -> f64 {
    value.clamp(-1.0, 1.0)
}

fn parameter_band_map(bands: u8) -> Option<&'static [u8; 64]> {
    match bands {
        1 => Some(&tables::PB_MAP_1),
        3 => Some(&tables::PB_MAP_3),
        5 => Some(&tables::PB_MAP_5),
        7 => Some(&tables::PB_MAP_7),
        9 => Some(&tables::PB_MAP_9),
        12 => Some(&tables::PB_MAP_12),
        15 => Some(&tables::PB_MAP_15),
        23 => Some(&tables::PB_MAP_23),
        _ => None,
    }
}

/// Per-frame descriptors, in the layout the reference kernel consumes.
pub struct ObjectDescriptor {
    pub n_bands: u8,
    pub n_dpoints: u8,
    pub slope_idx: u8,
    pub offset_ts: [u8; MAX_DPOINTS],
    /// `[object][dpoint][channel][band]`
    pub dq: Vec<f64>,
}

impl Default for ObjectDescriptor {
    fn default() -> Self {
        Self::new()
    }
}

impl ObjectDescriptor {
    pub fn new() -> Self {
        Self {
            n_bands: 0,
            n_dpoints: 0,
            slope_idx: 0,
            offset_ts: [0; MAX_DPOINTS],
            dq: vec![0.0; MAX_OBJECTS * MAX_DPOINTS * MAX_CORE_CHANNELS * MAX_PARAMETER_BANDS],
        }
    }

    #[inline]
    fn dq(&self, object: usize, point: usize, channel: usize, band: usize) -> f64 {
        self.dq[(((object * MAX_DPOINTS + point) * MAX_CORE_CHANNELS + channel)
            * MAX_PARAMETER_BANDS)
            + band]
    }
}

const RADIX4_PERM16: [usize; 16] = [0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15];

pub struct Renderer {
    analysis_fifo: [[[f64; 64]; 16]; MAX_CORE_CHANNELS],
    analysis_fifo_head: [usize; MAX_CORE_CHANNELS],
    analysis_delay: [[[f32; 64]; 10]; 5],
    analysis_delay_head: [usize; 5],
    analysis_phase: f32,
    surround_delay: [[[Complex; 64]; 10]; 2],
    surround_history: [[Complex; 20]; 2],
    lfe_delay: Vec<f64>,
    matrix_previous: [[[f64; 64]; MAX_CORE_CHANNELS]; MAX_OBJECTS],
    synthesis_state: [[f64; 640]; MAX_OBJECTS],
    x: [[[Complex; TIMESLOTS]; SUBBANDS]; MAX_CORE_CHANNELS],
    z: [[[Complex; TIMESLOTS]; SUBBANDS]; MAX_OBJECTS],
    fft_twiddle: [Complex; 64],
    rotation_sin: [f64; 64],
    rotation_cos: [f64; 64],
    core_channels: usize,
    phase_shift: bool,
}

impl Default for Renderer {
    fn default() -> Self {
        Self::new()
    }
}

impl Renderer {
    pub fn new() -> Self {
        let mut renderer = Self {
            analysis_fifo: [[[0.0; 64]; 16]; MAX_CORE_CHANNELS],
            analysis_fifo_head: [0; MAX_CORE_CHANNELS],
            analysis_delay: [[[0.0f32; 64]; 10]; 5],
            analysis_delay_head: [0; 5],
            analysis_phase: -0.5,
            surround_delay: [[[Complex::default(); 64]; 10]; 2],
            surround_history: [[Complex::default(); 20]; 2],
            lfe_delay: vec![0.0; LFE_DELAY_SAMPLES],
            matrix_previous: [[[0.0; 64]; MAX_CORE_CHANNELS]; MAX_OBJECTS],
            synthesis_state: [[0.0; 640]; MAX_OBJECTS],
            x: [[[Complex::default(); TIMESLOTS]; SUBBANDS]; MAX_CORE_CHANNELS],
            z: [[[Complex::default(); TIMESLOTS]; SUBBANDS]; MAX_OBJECTS],
            fft_twiddle: [Complex::default(); 64],
            rotation_sin: [0.0; 64],
            rotation_cos: [0.0; 64],
            core_channels: 5,
            phase_shift: true,
        };
        renderer.initialize_tables();
        renderer.reset();
        renderer
    }

    fn initialize_tables(&mut self) {
        for i in 0..64usize {
            let theta = PI * i as f64 / 128.0;
            let (ts, tc) = theta.sin_cos();
            self.rotation_sin[i] = 0.5 * ts;
            self.rotation_cos[i] = 0.5 * tc;
            let angle = -2.0 * PI * i as f64 / 64.0;
            let (im, re) = angle.sin_cos();
            self.fft_twiddle[i] = Complex { re, im };
        }
    }

    pub fn reset(&mut self) {
        self.analysis_fifo = [[[0.0; 64]; 16]; MAX_CORE_CHANNELS];
        self.analysis_fifo_head = [0; MAX_CORE_CHANNELS];
        self.analysis_delay = [[[0.0f32; 64]; 10]; 5];
        self.analysis_delay_head = [0; 5];
        self.surround_delay = [[[Complex::default(); 64]; 10]; 2];
        self.surround_history = [[Complex::default(); 20]; 2];
        self.lfe_delay.fill(0.0);
        self.matrix_previous = [[[0.0; 64]; MAX_CORE_CHANNELS]; MAX_OBJECTS];
        self.synthesis_state = [[0.0; 640]; MAX_OBJECTS];
        self.x = [[[Complex::default(); TIMESLOTS]; SUBBANDS]; MAX_CORE_CHANNELS];
        self.z = [[[Complex::default(); TIMESLOTS]; SUBBANDS]; MAX_OBJECTS];
        self.analysis_phase = -0.5;
    }

    fn fft64_radix4(twiddle: &[Complex; 64], src: &[Complex; 64], dst: &mut [Complex; 64]) {
        for m in 0..16 {
            let r = RADIX4_PERM16[m];
            let a = src[r];
            let b = src[r + 16];
            let c = src[r + 32];
            let d = src[r + 48];
            let s0r = a.re + c.re;
            let s0i = a.im + c.im;
            let s1r = a.re - c.re;
            let s1i = a.im - c.im;
            let s2r = b.re + d.re;
            let s2i = b.im + d.im;
            let s3r = b.re - d.re;
            let s3i = b.im - d.im;
            let base = m * 4;
            dst[base] = Complex { re: s0r + s2r, im: s0i + s2i };
            dst[base + 1] = Complex { re: s1r + s3i, im: s1i - s3r };
            dst[base + 2] = Complex { re: s0r - s2r, im: s0i - s2i };
            dst[base + 3] = Complex { re: s1r - s3i, im: s1i + s3r };
        }
        let mut base = 0usize;
        while base < 64 {
            let a = dst[base];
            let b = dst[base + 4];
            let c = dst[base + 8];
            let d = dst[base + 12];
            let s0r = a.re + c.re;
            let s0i = a.im + c.im;
            let s1r = a.re - c.re;
            let s1i = a.im - c.im;
            let s2r = b.re + d.re;
            let s2i = b.im + d.im;
            let s3r = b.re - d.re;
            let s3i = b.im - d.im;
            dst[base] = Complex { re: s0r + s2r, im: s0i + s2i };
            dst[base + 4] = Complex { re: s1r + s3i, im: s1i - s3r };
            dst[base + 8] = Complex { re: s0r - s2r, im: s0i - s2i };
            dst[base + 12] = Complex { re: s1r - s3i, im: s1i + s3r };
            for k in 1..4 {
                let i0 = base + k;
                let i1 = i0 + 4;
                let i2 = i0 + 8;
                let i3 = i0 + 12;
                let a = dst[i0];
                let b = cmul(dst[i1], twiddle[k * 4]);
                let c = cmul(dst[i2], twiddle[k * 8]);
                let d = cmul(dst[i3], twiddle[k * 12]);
                let s0r = a.re + c.re;
                let s0i = a.im + c.im;
                let s1r = a.re - c.re;
                let s1i = a.im - c.im;
                let s2r = b.re + d.re;
                let s2i = b.im + d.im;
                let s3r = b.re - d.re;
                let s3i = b.im - d.im;
                dst[i0] = Complex { re: s0r + s2r, im: s0i + s2i };
                dst[i1] = Complex { re: s1r + s3i, im: s1i - s3r };
                dst[i2] = Complex { re: s0r - s2r, im: s0i - s2i };
                dst[i3] = Complex { re: s1r - s3i, im: s1i + s3r };
            }
            base += 16;
        }
        {
            let a = dst[0];
            let b = dst[16];
            let c = dst[32];
            let d = dst[48];
            let s0r = a.re + c.re;
            let s0i = a.im + c.im;
            let s1r = a.re - c.re;
            let s1i = a.im - c.im;
            let s2r = b.re + d.re;
            let s2i = b.im + d.im;
            let s3r = b.re - d.re;
            let s3i = b.im - d.im;
            dst[0] = Complex { re: s0r + s2r, im: s0i + s2i };
            dst[16] = Complex { re: s1r + s3i, im: s1i - s3r };
            dst[32] = Complex { re: s0r - s2r, im: s0i - s2i };
            dst[48] = Complex { re: s1r - s3i, im: s1i + s3r };
        }
        for k in 1..16 {
            let a = dst[k];
            let b = cmul(dst[k + 16], twiddle[k]);
            let c = cmul(dst[k + 32], twiddle[k * 2]);
            let d = cmul(dst[k + 48], twiddle[k * 3]);
            let s0r = a.re + c.re;
            let s0i = a.im + c.im;
            let s1r = a.re - c.re;
            let s1i = a.im - c.im;
            let s2r = b.re + d.re;
            let s2i = b.im + d.im;
            let s3r = b.re - d.re;
            let s3i = b.im - d.im;
            dst[k] = Complex { re: s0r + s2r, im: s0i + s2i };
            dst[k + 16] = Complex { re: s1r + s3i, im: s1i - s3r };
            dst[k + 32] = Complex { re: s0r - s2r, im: s0i - s2i };
            dst[k + 48] = Complex { re: s1r - s3i, im: s1i + s3r };
        }
    }

    fn analysis_slot(&mut self, channel: usize, ring: &[f32; 64], timeslot: usize) {
        let mut v36 = [0.0f64; 64];
        let mut v40 = [0.0f64; 64];
        let mut freq_in = [Complex::default(); 64];
        let mut frequency = [Complex::default(); 64];
        let h = self.analysis_fifo_head[channel];
        let fifo = &self.analysis_fifo[channel];
        let f0 = &fifo[h];
        let f1 = &fifo[(h + 15) & 15];
        let f2 = &fifo[(h + 14) & 15];
        let f3 = &fifo[(h + 13) & 15];
        let f4 = &fifo[(h + 12) & 15];
        let f5 = &fifo[(h + 11) & 15];
        let f6 = &fifo[(h + 10) & 15];
        let f7 = &fifo[(h + 9) & 15];
        let f8 = &fifo[(h + 8) & 15];
        let w = &tables::ANALYSIS_WINDOW;
        for sample in 0..64 {
            v36[sample] = f0[sample] * w[8 * 64 + sample]
                + f2[sample] * w[6 * 64 + sample]
                + f4[sample] * w[4 * 64 + sample]
                + f6[sample] * w[2 * 64 + sample]
                + f8[sample] * w[sample];
            v40[sample] = f1[sample] * w[7 * 64 + sample]
                + f3[sample] * w[5 * 64 + sample]
                + f5[sample] * w[3 * 64 + sample]
                + f7[sample] * w[64 + sample]
                + f64::from(ring[sample]) * w[9 * 64 + sample];
        }
        for k in 0..64 {
            let source = 63 - k;
            let re = v40[source];
            let im = v36[source];
            let a = self.rotation_sin[k];
            let b = self.rotation_cos[k];
            freq_in[k] = Complex { re: im * a - re * b, im: im * b + re * a };
        }
        Self::fft64_radix4(&self.fft_twiddle, &freq_in, &mut frequency);
        const SCALE: f64 = 1.0 / 64.0;
        for k in 0..32 {
            self.x[channel][2 * k][timeslot] =
                Complex { re: frequency[k].re * SCALE, im: -frequency[k].im * SCALE };
            self.x[channel][2 * k + 1][timeslot] =
                Complex { re: frequency[63 - k].re * SCALE, im: frequency[63 - k].im * SCALE };
        }
        let next = (h + 1) & 15;
        self.analysis_fifo_head[channel] = next;
        let dst = &mut self.analysis_fifo[channel][next];
        for sample in 0..64 {
            dst[sample] = f64::from(ring[sample]);
        }
    }

    fn surround_post(&mut self) {
        const DC_A: [f64; 21] = [
            -0.0006242550443857908, -0.0019234686624258757, -0.0042654648423194885,
            -0.008168308064341545, -0.014327201060950756, -0.023759860545396805,
            -0.03757232800126076, -0.05577569454908371, -0.07568276673555374,
            -0.09172472357749939, -0.5979374051094055, -0.09172472357749939,
            -0.07568276673555374, -0.05577569454908371, -0.03757232800126076,
            -0.023759860545396805, -0.014327201060950756, -0.008168308064341545,
            -0.0042654648423194885, -0.0019234686624258757, -0.0006242550443857908,
        ];
        const DC_B: [f64; 21] = [
            0.0013996040215715766, 0.003839150769636035, 0.007512642536312342,
            0.012419373728334904, 0.018367428332567215, 0.0249701626598835,
            0.03167900815606117, 0.03785000368952751, 0.04283412545919418,
            0.04607561603188515, 0.047200120985507965, 0.04607561603188515,
            0.04283412545919418, 0.03785000368952751, 0.03167900815606117,
            0.0249701626598835, 0.018367428332567215, 0.012419373728334904,
            0.007512642536312342, 0.003839150769636035, 0.0013996040215715766,
        ];
        for surround in 0..2 {
            let channel = surround + 3;
            let mut group = 0usize;
            while group < 24 {
                let mut current = [[Complex::default(); 64]; 4];
                let mut dc_buffer = [Complex::default(); 24];
                for slot in 0..4 {
                    for band in 0..64 {
                        current[slot][band] = self.x[channel][band][group + slot];
                        let delayed = self.surround_delay[surround][slot][band];
                        self.x[channel][band][group + slot] = if self.phase_shift {
                            Complex { re: delayed.im, im: -delayed.re }
                        } else {
                            delayed
                        };
                    }
                }
                dc_buffer[..20].copy_from_slice(&self.surround_history[surround]);
                for i in 0..4 {
                    dc_buffer[20 + i] = current[i][0];
                }
                if self.phase_shift {
                    for slot in 0..4 {
                        let mut sum = Complex::default();
                        for tap in 0..21 {
                            let sample = dc_buffer[slot + tap];
                            let cr = DC_B[tap];
                            let ci = DC_A[tap];
                            sum.re += sample.re * cr - sample.im * ci;
                            sum.im += sample.re * ci + sample.im * cr;
                        }
                        self.x[channel][0][group + slot] =
                            Complex { re: 2.0 * sum.re, im: 2.0 * sum.im };
                    }
                }
                self.surround_history[surround].copy_from_slice(&dc_buffer[4..24]);
                // Shift the 10-slot delay line by four and append this group.
                for slot in 0..6 {
                    self.surround_delay[surround][slot] = self.surround_delay[surround][slot + 4];
                }
                self.surround_delay[surround][6..10].copy_from_slice(&current);
                group += 4;
            }
        }
    }

    fn analysis_channel(
        &mut self,
        channel: usize,
        bed_planar: &[f32],
        phase_old: f32,
        phase_new: f32,
    ) {
        let ramp_phase = phase_old != phase_new;
        let phase_step = (phase_new - phase_old) / 256.0;
        let mut scaled = [0.0f32; 64];
        for timeslot in 0..TIMESLOTS {
            for sample in 0..64 {
                let frame_sample = timeslot * 64 + sample;
                let mut gain = phase_new;
                if ramp_phase && frame_sample < 256 {
                    gain = phase_old + (frame_sample as f32) * phase_step;
                }
                scaled[sample] = bed_planar[channel * FRAME_SAMPLES + frame_sample] * gain;
            }
            // L/R/C and, for 7 core channels, the extra pair (5 and 6) take the
            // ten-slot delay here; Ls/Rs take the same delay inside surround_post().
            let delay_lane = if channel < 3 { channel } else { channel - 2 };
            let use_delay = !(3..5).contains(&channel);
            let ring: [f32; 64] = if use_delay {
                let pos = self.analysis_delay_head[delay_lane];
                let delayed = self.analysis_delay[delay_lane][pos];
                self.analysis_delay[delay_lane][pos] = scaled;
                self.analysis_delay_head[delay_lane] = if pos == 9 { 0 } else { pos + 1 };
                delayed
            } else {
                scaled
            };
            self.analysis_slot(channel, &ring, timeslot);
        }
    }

    fn analysis(&mut self, bed_planar: &[f32], clipgain: f64, phase_new: f32) {
        // Analysis-side scalar = the structural 1/16 times this frame's clipgain.
        let scalar = (f64::from(phase_new) * clipgain) as f32;
        let mut phase_old = self.analysis_phase;
        if phase_old < 0.0 {
            phase_old = scalar;
        }
        for channel in 0..self.core_channels {
            self.analysis_channel(channel, bed_planar, phase_old, scalar);
        }
        self.analysis_phase = scalar;
        self.surround_post();
    }

    fn matrix_object(&mut self, object: usize, descriptors: &ObjectDescriptor) {
        self.z[object] = [[Complex::default(); TIMESLOTS]; SUBBANDS];
        let points = descriptors.n_dpoints as usize;
        let slope = descriptors.slope_idx;
        let Some(pb_map) = parameter_band_map(descriptors.n_bands) else {
            return;
        };
        let off0_raw = descriptors.offset_ts[0] as usize;
        let off1_raw = descriptors.offset_ts[1] as usize;
        let z_obj = &mut self.z[object];
        let prev_obj = &mut self.matrix_previous[object];
        let x_all = &self.x;
        for channel in 0..self.core_channels {
            let x_ch = &x_all[channel];
            let prev_ch = &mut prev_obj[channel];
            for subband in 0..64 {
                let parameter_band = pb_map[subband] as usize;
                let previous = prev_ch[subband];
                let target0 = descriptors.dq(object, 0, channel, parameter_band);
                let target1 = if points == 2 {
                    descriptors.dq(object, 1, channel, parameter_band)
                } else {
                    target0
                };
                if previous == 0.0 && target0 == 0.0 && target1 == 0.0 {
                    continue;
                }
                let x_row = &x_ch[subband];
                let z_row = &mut z_obj[subband];
                if previous == target0 && target0 == target1 {
                    for ts in 0..TIMESLOTS {
                        z_row[ts].re += x_row[ts].re * target0;
                        z_row[ts].im += x_row[ts].im * target0;
                    }
                    prev_ch[subband] = target0;
                    continue;
                }
                if slope == 0 {
                    if points == 1 {
                        let step = (target0 - previous) * (1.0 / 24.0);
                        for ts in 0..TIMESLOTS {
                            let c = previous + (ts + 1) as f64 * step;
                            z_row[ts].re += x_row[ts].re * c;
                            z_row[ts].im += x_row[ts].im * c;
                        }
                        prev_ch[subband] = target0;
                    } else {
                        let step0 = (target0 - previous) * (1.0 / 12.0);
                        for ts in 0..12 {
                            let c = previous + (ts + 1) as f64 * step0;
                            z_row[ts].re += x_row[ts].re * c;
                            z_row[ts].im += x_row[ts].im * c;
                        }
                        let step1 = (target1 - target0) * (1.0 / 12.0);
                        for ts in 12..TIMESLOTS {
                            let c = target0 + (ts - 11) as f64 * step1;
                            z_row[ts].re += x_row[ts].re * c;
                            z_row[ts].im += x_row[ts].im * c;
                        }
                        prev_ch[subband] = target1;
                    }
                } else if points == 1 {
                    let off0 = off0_raw.min(TIMESLOTS);
                    if previous != 0.0 {
                        for ts in 0..off0 {
                            z_row[ts].re += x_row[ts].re * previous;
                            z_row[ts].im += x_row[ts].im * previous;
                        }
                    }
                    if target0 != 0.0 {
                        for ts in off0..TIMESLOTS {
                            z_row[ts].re += x_row[ts].re * target0;
                            z_row[ts].im += x_row[ts].im * target0;
                        }
                    }
                    prev_ch[subband] = if off0 < TIMESLOTS { target0 } else { previous };
                } else {
                    let off1 = off1_raw.min(TIMESLOTS);
                    let off0 = off0_raw.min(off1);
                    if previous != 0.0 {
                        for ts in 0..off0 {
                            z_row[ts].re += x_row[ts].re * previous;
                            z_row[ts].im += x_row[ts].im * previous;
                        }
                    }
                    if target0 != 0.0 {
                        for ts in off0..off1 {
                            z_row[ts].re += x_row[ts].re * target0;
                            z_row[ts].im += x_row[ts].im * target0;
                        }
                    }
                    if target1 != 0.0 {
                        for ts in off1..TIMESLOTS {
                            z_row[ts].re += x_row[ts].re * target1;
                            z_row[ts].im += x_row[ts].im * target1;
                        }
                    }
                    prev_ch[subband] = if off1 < TIMESLOTS {
                        target1
                    } else if off0 < TIMESLOTS {
                        target0
                    } else {
                        previous
                    };
                }
            }
        }
    }

    fn qmf5_step(state: &mut [f64; 640], rotated: &[f64; 128], output: &mut [f64; 64]) {
        let w = &tables::QMF5_WINDOW;
        for block in 0..16 {
            let st = &mut state[block * 36..block * 36 + 36];
            for lane in 0..4 {
                let sample = block * 4 + lane;
                let even = rotated[block * 8 + lane * 2];
                let odd = rotated[block * 8 + lane * 2 + 1];
                output[sample] = 2.0 * (w[sample] * even + st[lane]);
                st[lane] = w[64 + sample] * odd + st[lane + 4];
                st[lane + 4] = w[128 + sample] * even + st[lane + 8];
                st[lane + 8] = w[192 + sample] * odd + st[lane + 12];
                st[lane + 12] = w[256 + sample] * even + st[lane + 16];
                st[lane + 16] = w[320 + sample] * odd + st[lane + 20];
                st[lane + 20] = w[384 + sample] * even + st[lane + 24];
                st[lane + 24] = w[448 + sample] * odd + st[lane + 28];
                st[lane + 28] = w[512 + sample] * even + st[lane + 32];
                st[lane + 32] = w[576 + sample] * odd;
            }
        }
    }

    fn synthesis_object(&mut self, object: usize, output_scale: f32, output16: &mut [f32]) {
        let mut freq_in = [Complex::default(); 64];
        let mut frequency = [Complex::default(); 64];
        let mut rotated = [0.0f64; 128];
        let mut pcm64 = [0.0f64; 64];
        let sin_table = &self.rotation_sin;
        let cos_table = &self.rotation_cos;
        let twiddle = &self.fft_twiddle;
        let z = &self.z[object];
        let state = &mut self.synthesis_state[object];
        let destination = (object + 1) * FRAME_SAMPLES;
        let scale_f64 = f64::from(output_scale);
        for timeslot in 0..TIMESLOTS {
            for k in 0..32 {
                let even = z[2 * k][timeslot];
                let odd = z[2 * k + 1][timeslot];
                freq_in[k] = Complex { re: even.re, im: -even.im };
                freq_in[63 - k] = Complex { re: odd.re, im: odd.im };
            }
            Self::fft64_radix4(twiddle, &freq_in, &mut frequency);
            for k in 0..64 {
                let re = frequency[k].re;
                let im = frequency[k].im;
                let sin_component = sin_table[k];
                let cos_component = cos_table[k];
                rotated[2 * k] = 2.0 * (re * cos_component + im * sin_component);
                rotated[2 * k + 1] = 2.0 * (im * cos_component - re * sin_component);
            }
            Self::qmf5_step(state, &rotated, &mut pcm64);
            let dst = &mut output16[destination + timeslot * 64..destination + timeslot * 64 + 64];
            for sample in 0..64 {
                let clipped = clamp_unit(16.0 * pcm64[sample]);
                dst[sample] = (clipped * scale_f64) as f32;
            }
        }
    }

    fn render_lfe(&mut self, lfe: Option<&[f32]>, output_scale: f32, output16: &mut [f32]) {
        let Some(lfe) = lfe else {
            return;
        };
        for sample in 0..LFE_DELAY_SAMPLES {
            let value = clamp_unit(self.lfe_delay[sample]);
            output16[sample] = (value * f64::from(output_scale)) as f32;
        }
        for sample in LFE_DELAY_SAMPLES..FRAME_SAMPLES {
            let value = clamp_unit(f64::from(lfe[sample - LFE_DELAY_SAMPLES]));
            output16[sample] = (value * f64::from(output_scale)) as f32;
        }
        for sample in 0..LFE_DELAY_SAMPLES {
            self.lfe_delay[sample] = f64::from(lfe[sample + (FRAME_SAMPLES - LFE_DELAY_SAMPLES)]);
        }
    }

    /// Rebuilds one frame into `output16` (`[16][1536]`, planar, zeroed first).
    #[allow(clippy::too_many_arguments)]
    pub fn process(
        &mut self,
        bed_planar: &[f32],
        lfe: Option<&[f32]>,
        core_channels: usize,
        phase_shift: bool,
        object_mask: u32,
        descriptors: &ObjectDescriptor,
        clipgain: f64,
        phase_new: f32,
        output_scale: f32,
        output16: &mut [f32],
    ) -> crate::Result<()> {
        if core_channels != 5 && core_channels != 7 {
            return crate::fail(
                crate::ErrorKind::JocUnsupportedVariant,
                "dsp",
                "core_channel_count must be 5 or 7",
            );
        }
        if bed_planar.len() < core_channels * FRAME_SAMPLES {
            return crate::fail(
                crate::ErrorKind::InvalidArgument,
                "dsp",
                "bed PCM is shorter than one frame",
            );
        }
        self.core_channels = core_channels;
        self.phase_shift = phase_shift;
        output16[..OUTPUT_CHANNELS * FRAME_SAMPLES].fill(0.0);
        self.analysis(bed_planar, clipgain, phase_new);
        self.render_lfe(lfe, output_scale, output16);
        for object in 0..MAX_OBJECTS {
            if object_mask & (1 << object) == 0 {
                continue;
            }
            self.matrix_object(object, descriptors);
            self.synthesis_object(object, output_scale, output16);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{ObjectDescriptor, Renderer};
    use crate::{FRAME_SAMPLES, OUTPUT_CHANNELS};

    /// The renderer keeps megabyte-sized fixed arrays; give the test a large stack.
    fn on_big_stack(f: impl FnOnce() + Send + 'static) {
        std::thread::Builder::new()
            .stack_size(64 * 1024 * 1024)
            .spawn(f)
            .expect("spawn")
            .join()
            .expect("clipgain test");
    }

    /// One frame of a synthetic 5-channel bed driving a single object through a
    /// single parameter band, so the analysis scalar is the only variable.
    struct Inputs {
        bed: Vec<f32>,
        lfe: Vec<f32>,
        descriptor: ObjectDescriptor,
    }

    fn inputs() -> Inputs {
        let mut bed = vec![0.0f32; 5 * FRAME_SAMPLES];
        let mut lfe = vec![0.0f32; FRAME_SAMPLES];
        for sample in 0..FRAME_SAMPLES {
            let t = sample as f64 / 48000.0;
            bed[sample] = (0.05 * (2.0 * std::f64::consts::PI * 440.0 * t).sin()) as f32;
            lfe[sample] = (0.02 * (2.0 * std::f64::consts::PI * 55.0 * t).sin()) as f32;
        }
        let mut descriptor = ObjectDescriptor::new();
        descriptor.n_bands = 1;
        descriptor.n_dpoints = 1;
        descriptor.dq[0] = 1.0;
        Inputs {
            bed,
            lfe,
            descriptor,
        }
    }

    fn render(renderer: &mut Renderer, inputs: &Inputs, clipgain: f64) -> Vec<f32> {
        let mut out = vec![0.0f32; OUTPUT_CHANNELS * FRAME_SAMPLES];
        renderer
            .process(
                &inputs.bed,
                Some(&inputs.lfe),
                5,
                false,
                1,
                &inputs.descriptor,
                clipgain,
                0.0625,
                1.0,
                &mut out,
            )
            .expect("process");
        out
    }

    #[test]
    fn first_frame_uses_its_own_clipgain() {
        on_big_stack(|| {
            let inputs = inputs();
            let unity = render(&mut Renderer::new(), &inputs, 1.0);
            let doubled = render(&mut Renderer::new(), &inputs, 2.0);
            let mut peak = 0.0f32;
            for sample in 0..FRAME_SAMPLES {
                let value = unity[FRAME_SAMPLES + sample]; // object 0 is channel 1
                peak = peak.max(value.abs());
                // A fresh renderer takes the current gain with no transition.
                assert_eq!(doubled[FRAME_SAMPLES + sample], 2.0 * value);
            }
            assert!(peak > 1.0e-3, "the object path carries no signal");
            // LFE bypasses the scalar.
            assert_eq!(&unity[..FRAME_SAMPLES], &doubled[..FRAME_SAMPLES]);
        });
    }

    #[test]
    fn a_clipgain_change_lands_in_the_frame_that_carries_it() {
        on_big_stack(|| {
            let inputs = inputs();
            let mut changed_renderer = Renderer::new();
            let _ = render(&mut changed_renderer, &inputs, 1.0);
            let changed = render(&mut changed_renderer, &inputs, 2.0);
            let mut held_renderer = Renderer::new();
            let _ = render(&mut held_renderer, &inputs, 1.0);
            let held = render(&mut held_renderer, &inputs, 1.0);

            // A gain applied one frame late would leave these frames identical.
            let mut difference = 0.0f64;
            let mut energy = 0.0f64;
            for object in 1..OUTPUT_CHANNELS {
                for sample in 0..FRAME_SAMPLES {
                    let index = object * FRAME_SAMPLES + sample;
                    difference += f64::from(changed[index] - held[index]).abs();
                    energy += f64::from(held[index]).abs();
                }
            }
            assert!(
                difference > 0.05 * energy,
                "the gain did not reach the frame: {difference} vs {energy}"
            );

            // The analysis delay lines and the QMF windows hold the new gain back,
            // so the head of the frame still carries the old value...
            assert_eq!(
                &changed[FRAME_SAMPLES..FRAME_SAMPLES + 256],
                &held[FRAME_SAMPLES..FRAME_SAMPLES + 256]
            );
            // ...and by the end of the frame it is scaled by the new gain.
            for sample in 1504..FRAME_SAMPLES {
                let index = FRAME_SAMPLES + sample;
                let error = f64::from(changed[index]) - 2.0 * f64::from(held[index]);
                assert!(
                    error.abs() < 1.0e-4,
                    "sample {sample} is not scaled: {error}"
                );
            }
        });
    }

    #[test]
    fn reset_clears_the_previous_clipgain() {
        on_big_stack(|| {
            let inputs = inputs();
            let mut renderer = Renderer::new();
            let _ = render(&mut renderer, &inputs, 3.0);
            let _ = render(&mut renderer, &inputs, 3.0);
            renderer.reset();
            let after_reset = render(&mut renderer, &inputs, 1.0);
            let fresh = render(&mut Renderer::new(), &inputs, 1.0);
            assert_eq!(after_reset, fresh, "gain state survived the reset");
        });
    }
}
