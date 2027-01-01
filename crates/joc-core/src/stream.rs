//! Streaming JOC decoder: E-AC-3 syncframes + the core PCM of those frames in,
//! rendered stereo out.  Mirrors the reference push/pull stream, including its
//! bed planning, missing-metadata handling and binaural tail.

use std::collections::VecDeque;

use crate::binaural::{BinauralRuntime, Controls, Scene};
use crate::eac3::{Frame, FrameReader, Next};
use crate::id14::{self, BedPlan, CrossLayerNotes, FrameParams};
use crate::jochrtf::{self, Field};
use crate::oamd::{self, BedAssignment, OamdUpdate, OBJECTS};
use crate::objects16;
use crate::qmf::Renderer as JocKernel;
use crate::speaker::{SpeakerLayout, SpeakerRenderer};
use crate::{fail, ErrorKind, Result, FRAME_SAMPLES, OUTPUT_CHANNELS};

const LEGACY_BINAURAL_REF_GAIN: f64 = 1.9054607;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    Speaker20,
    Speaker,
    Binaural,
    Objects16,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BinauralProfile {
    Near = 0,
    Mid = 1,
    Far = 2,
}

pub struct StreamConfig {
    pub mode: Mode,
    pub speaker_layout: String,
    pub gain_db: f64,
    pub object_delay_samples: u32,
    pub tail_seconds: f64,
    pub binaural_profile: BinauralProfile,
    pub hrtf: Option<Vec<u8>>,
}

impl Default for StreamConfig {
    fn default() -> Self {
        Self {
            mode: Mode::Speaker20,
            speaker_layout: String::from("2.0"),
            gain_db: 0.0,
            object_delay_samples: 1473,
            tail_seconds: 5.0,
            binaural_profile: BinauralProfile::Mid,
            hrtf: None,
        }
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct StreamInfo {
    pub frames_in: u64,
    pub frames_out: u64,
    pub samples_in: u64,
    pub samples_out: u64,
    pub output_channels: u32,
    pub missing_joc_frames: u64,
    pub objects_clamped_frames: u64,
    pub chanmap_pair_mismatch_frames: u64,
    pub bed_mask_mismatch_frames: u64,
    pub oamd_payloads: u64,
    pub peak: f64,
    pub over_unity: u64,
    pub non_finite: u64,
    pub ended: bool,
}

struct FrameMetadata {
    streams: Vec<Frame>,
    core_frame: Option<Frame>,
    has_core: bool,
    has_dependent: bool,
    has_chanmap: bool,
    chanmap: u16,
    params: FrameParams,
    has_joc: bool,
    has_update: bool,
    update: OamdUpdate,
    bed_assignments: Vec<BedAssignment>,
    outer_offset: i64,
    syncframe_offset: usize,
    syncframe_size: usize,
}

impl FrameMetadata {
    fn new() -> Self {
        Self {
            streams: Vec::new(),
            core_frame: None,
            has_core: false,
            has_dependent: false,
            has_chanmap: false,
            chanmap: 0,
            params: FrameParams::default(),
            has_joc: false,
            has_update: false,
            update: OamdUpdate::new(),
            bed_assignments: Vec::new(),
            outer_offset: 0,
            syncframe_offset: 0,
            syncframe_size: 0,
        }
    }

    fn reset(&mut self) {
        self.streams.clear();
        self.core_frame = None;
        self.has_core = false;
        self.has_dependent = false;
        self.has_chanmap = false;
        self.chanmap = 0;
        self.has_joc = false;
        self.has_update = false;
        self.bed_assignments.clear();
        self.outer_offset = 0;
        self.syncframe_offset = 0;
        self.syncframe_size = 0;
    }
}

pub struct Stream {
    config: StreamConfig,
    reader: FrameReader,
    pending_frame: Box<FrameMetadata>,
    metadata: VecDeque<Box<FrameMetadata>>,
    metadata_pool: Vec<Box<FrameMetadata>>,
    frame_buf: Vec<u8>,
    bed_pending: Vec<f32>,
    bed_read_offset: usize,
    bed_plan: BedPlan,
    bed_channels: usize,
    config_idx: i32,
    core_channels: i32,
    bed_plan_failed: Option<crate::Error>,
    bed_input_channels: usize,
    gain: f32,
    kernel: JocKernel,
    speaker: SpeakerRenderer,
    binaural: Option<BinauralRuntime>,
    bed5: Vec<f32>,
    lfe: Vec<f32>,
    objects16: Vec<f32>,
    render_buf: Vec<f64>,
    payload_buf: Vec<u8>,
    output: Vec<f32>,
    read_offset: usize,
    lim_gain: f64,
    info: StreamInfo,
}

impl Stream {
    pub fn new(mut config: StreamConfig) -> Result<Self> {
        config.gain_db = if config.gain_db.is_finite() {
            config.gain_db.clamp(-60.0, 12.0)
        } else {
            0.0
        };
        let gain = 10f64.powf(config.gain_db / 20.0) as f32;
        let speaker_layout = match config.mode {
            Mode::Speaker => SpeakerLayout::parse(&config.speaker_layout)?,
            _ => SpeakerLayout::default_20(),
        };
        let output_channels = match config.mode {
            Mode::Binaural => 2u32,
            Mode::Objects16 => OUTPUT_CHANNELS as u32,
            Mode::Speaker20 | Mode::Speaker => speaker_layout.channels as u32,
        };
        let binaural = if config.mode == Mode::Binaural {
            let Some(bytes) = config.hrtf.as_deref() else {
                return fail(
                    ErrorKind::HrtfNotFound,
                    "render",
                    "binaural playback needs a compiled .jochrtf file",
                );
            };
            let field: Field = jochrtf::load_jochrtf(bytes)?;
            let kernels = jochrtf::builtin_kernels();
            let mut runtime = BinauralRuntime::new();
            runtime.open(&field, &kernels, config.binaural_profile as u32)?;
            Some(runtime)
        } else {
            None
        };
        Ok(Self {
            config,
            reader: FrameReader::new(),
            pending_frame: Box::new(FrameMetadata::new()),
            metadata: VecDeque::new(),
            metadata_pool: Vec::new(),
            frame_buf: Vec::with_capacity(4096),
            bed_pending: Vec::new(),
            bed_read_offset: 0,
            bed_plan: BedPlan::default(),
            bed_channels: 0,
            config_idx: -1,
            core_channels: 0,
            bed_plan_failed: None,
            bed_input_channels: 0,
            gain,
            kernel: JocKernel::new(),
            speaker: SpeakerRenderer::new(speaker_layout),
            binaural,
            bed5: Vec::new(),
            lfe: Vec::new(),
            objects16: vec![0.0; OUTPUT_CHANNELS * FRAME_SAMPLES],
            render_buf: Vec::with_capacity(FRAME_SAMPLES * output_channels as usize),
            payload_buf: Vec::with_capacity(512),
            output: Vec::new(),
            read_offset: 0,
            lim_gain: 1.0,
            info: StreamInfo { output_channels, ..StreamInfo::default() },
        })
    }

    pub fn info(&self) -> StreamInfo {
        self.info
    }

    pub fn chmap(&self) -> &'static str {
        match self.config.mode {
            Mode::Binaural => "fl-fr",
            Mode::Objects16 => "",
            Mode::Speaker20 | Mode::Speaker => self.speaker.layout().chmap,
        }
    }

    pub fn set_gain_db(&mut self, gain_db: f64) {
        if gain_db.is_finite() {
            self.config.gain_db = gain_db.clamp(-60.0, 12.0);
            self.gain = 10f64.powf(self.config.gain_db / 20.0) as f32;
        }
    }

    pub fn set_controls(&mut self, controls: &Controls) {
        if let Some(binaural) = self.binaural.as_mut() {
            binaural.set_controls(controls);
        }
    }

    pub fn set_object_gains(&mut self, gains: &[f64; OUTPUT_CHANNELS]) {
        self.speaker.set_gains(gains);
    }

    pub fn controls(&self) -> Option<Controls> {
        self.binaural.as_ref().map(BinauralRuntime::controls)
    }

    pub fn take_scene(&mut self) -> Option<Scene> {
        self.binaural.as_mut().map(BinauralRuntime::take_scene)
    }

    pub fn take_speaker_scene(&mut self) -> Option<([[f64; 3]; OBJECTS], [f64; OUTPUT_CHANNELS])> {
        self.speaker.take_scene()
    }

    pub fn reset(&mut self) {
        self.reader = FrameReader::new();
        while let Some(mut entry) = self.metadata.pop_front() {
            if self.metadata_pool.len() < 8 {
                entry.reset();
                self.metadata_pool.push(entry);
            }
        }
        self.pending_frame.reset();
        self.frame_buf.clear();
        self.bed_plan = BedPlan::default();
        self.bed_channels = 0;
        self.config_idx = -1;
        self.core_channels = 0;
        self.bed_plan_failed = None;
        self.bed_input_channels = 0;
        self.bed_pending.clear();
        self.bed_read_offset = 0;
        self.output.clear();
        self.read_offset = 0;
        self.lim_gain = 1.0;
        self.render_buf.clear();
        self.payload_buf.clear();
        self.objects16.fill(0.0);
        self.kernel.reset();
        self.speaker.reset();
        if let Some(binaural) = self.binaural.as_mut() {
            binaural.reset();
        }
        self.info.frames_in = 0;
        self.info.frames_out = 0;
        self.info.samples_in = 0;
        self.info.samples_out = 0;
        self.info.ended = false;
    }

    /// Feeds one E-AC-3 syncframe (the metadata stream).
    pub fn push_eac3(&mut self, data: &[u8]) -> Result<()> {
        self.reader.push(data);
        let mut buf = core::mem::take(&mut self.frame_buf);
        let result = (|| -> Result<()> {
            loop {
                let next = self.reader.next_frame();
                let frame = match next {
                    Next::End => break,
                    Next::Fail(error) => return Err(error),
                    Next::Frame(frame) => frame,
                };
                buf.clear();
                buf.extend_from_slice(self.reader.frame_at(&frame));
                self.accept_frame(&frame, &buf)?;
            }
            self.process_ready_frames()?;
            Ok(())
        })();
        self.frame_buf = buf;
        result
    }

    fn accept_frame(&mut self, frame: &Frame, bytes: &[u8]) -> Result<()> {
        let repeats = self.pending_frame.streams.iter().any(|prior| prior.same_stream(frame));
        if repeats {
            self.flush_pending_frame()?;
        }
        let mut header = *frame;
        header.size = frame.size;
        self.pending_frame.streams.push(header);
        if header.codec == 0 || header.strmtyp == 0 {
            self.pending_frame.core_frame = Some(header);
            self.pending_frame.has_core = true;
        } else {
            self.pending_frame.has_dependent = true;
            if header.has_chanmap {
                self.pending_frame.has_chanmap = true;
                self.pending_frame.chanmap = header.chanmap;
            }
        }

        let predicate = |container: &crate::emdf::Container| id14::score_container_as_joc(bytes, container);
        let found = crate::emdf::find_joc_emdf_optional(bytes, Some(&predicate))?;
        let Some((container, _ignored_extra)) = found else {
            return Ok(());
        };
        if container.find(crate::emdf::ID_JOC).is_none() {
            return Ok(());
        }
        self.pending_frame.params = FrameParams::default();
        let mut parsed_container = crate::emdf::Container::default();
        id14::parse_eac3_frame(
            bytes,
            &mut self.pending_frame.params,
            Some(&mut parsed_container),
        )?;
        self.pending_frame.has_joc = true;
        self.pending_frame.syncframe_offset = frame.offset;
        self.pending_frame.syncframe_size = frame.size;
        if let Some(payload) = container.find(crate::emdf::ID_OAMD) {
            self.payload_buf.clear();
            crate::emdf::extract_payload_bytes(bytes, payload, &mut self.payload_buf)?;
            let update = oamd::parse_id11(&self.payload_buf)?;
            let assignments = oamd::parse_id11_bed_assignments(&self.payload_buf)?;
            self.pending_frame.update = update;
            self.pending_frame.has_update = true;
            self.pending_frame.outer_offset = i64::from(payload.sample_offset);
            self.pending_frame.bed_assignments = assignments;
        }
        Ok(())
    }

    fn flush_pending_frame(&mut self) -> Result<()> {
        if self.pending_frame.streams.is_empty() {
            return Ok(());
        }
        let fresh = self
            .metadata_pool
            .pop()
            .unwrap_or_else(|| Box::new(FrameMetadata::new()));
        let mut entry = core::mem::replace(&mut self.pending_frame, fresh);
        if entry.has_joc {
            let assignments = if entry.bed_assignments.is_empty() {
                None
            } else {
                Some(entry.bed_assignments.as_slice())
            };
            let notes: CrossLayerNotes = id14::cross_layer_for_frame(
                &entry.params,
                entry.core_frame.as_ref(),
                entry.has_core,
                entry.has_dependent,
                entry.has_chanmap,
                entry.chanmap,
                assignments,
            )?;
            if notes.chanmap_pair_mismatch {
                self.info.chanmap_pair_mismatch_frames += 1;
            }
            if notes.bed_mask_mismatch {
                self.info.bed_mask_mismatch_frames += 1;
            }
            if entry.params.objects_clamped {
                self.info.objects_clamped_frames += 1;
            }
        } else {
            self.info.missing_joc_frames += 1;
            entry.params = id14::make_silent_frame_params();
            entry.has_update = false;
        }
        if entry.has_update {
            self.info.oamd_payloads += 1;
        }
        self.metadata.push_back(entry);
        Ok(())
    }

    /// Feeds the core PCM of the pushed syncframes, interleaved 6 or 8 channels.
    pub fn push_pcm(&mut self, interleaved: &[f32], channels: usize) -> Result<()> {
        if channels != 6 && channels != 8 {
            return fail(
                ErrorKind::InvalidArgument,
                "dsp",
                format!("the core PCM must be interleaved as 6 or 8 channels, got {channels}"),
            );
        }
        if self.bed_input_channels == 0 {
            self.bed_input_channels = channels;
        } else if self.bed_input_channels != channels {
            return fail(
                ErrorKind::InvalidArgument,
                "dsp",
                format!(
                    "the core PCM channel count changed from {} to {channels}",
                    self.bed_input_channels
                ),
            );
        }
        self.bed_pending.extend_from_slice(interleaved);
        self.process_ready_frames()
    }

    fn resolve_bed_plan(&mut self) -> bool {
        if self.bed_channels != 0 {
            return true;
        }
        let Some(entry) = self.metadata.iter().find(|entry| entry.has_joc) else {
            return false;
        };
        let mut plan = BedPlan::default();
        let status = id14::compute_bed_plan(
            entry.core_frame.as_ref(),
            entry.has_core,
            entry.has_dependent,
            entry.has_chanmap,
            entry.chanmap,
            entry.params.dmx_config_idx,
            &mut plan,
        );
        if let Err(error) = status {
            self.bed_plan_failed = Some(error);
            return false;
        }
        self.bed_plan = plan;
        self.bed_channels = plan.channels;
        self.config_idx = i32::from(entry.params.dmx_config_idx);
        self.core_channels = i32::from(entry.params.n_channels);
        true
    }

    fn process_ready_frames(&mut self) -> Result<()> {
        if let Some(error) = &self.bed_plan_failed {
            return fail(error.kind, error.stage, error.message.clone());
        }
        self.resolve_bed_plan();
        if self.bed_channels == 0 {
            return Ok(());
        }
        if self.bed_input_channels != 0 && self.bed_input_channels != self.bed_channels {
            return fail(
                ErrorKind::JocUnsupportedVariant,
                "eac3",
                format!(
                    "core_channel_count_mismatch: the caller pushed {}-channel bed PCM but joc_dmx_config_idx={} decodes to {} channels",
                    self.bed_input_channels, self.config_idx, self.bed_channels
                ),
            );
        }
        while self.bed_pending.len() - self.bed_read_offset >= FRAME_SAMPLES * self.bed_channels
            && !self.metadata.is_empty()
        {
            let mut entry = self.metadata.pop_front().unwrap();
            let core_channels = if entry.has_joc {
                entry.params.n_channels as i32
            } else {
                self.core_channels
            };
            if core_channels <= 0 {
                return fail(ErrorKind::State, "dsp", "the JOC core channel count is not known yet");
            }
            if !entry.has_joc {
                entry.params.dmx_config_idx = self.config_idx as u8;
                entry.params.n_channels = core_channels as u8;
            }
            let channels = self.bed_channels;
            let core_ch = core_channels as usize;
            let bed5_len = core_ch * FRAME_SAMPLES;
            if self.bed5.len() != bed5_len {
                self.bed5.resize(bed5_len, 0.0);
            }
            if self.lfe.len() != FRAME_SAMPLES {
                self.lfe.resize(FRAME_SAMPLES, 0.0);
            }
            let bed = &self.bed_pending[self.bed_read_offset..self.bed_read_offset + FRAME_SAMPLES * channels];
            for lane in 0..core_ch {
                let dst = &mut self.bed5[lane * FRAME_SAMPLES..(lane + 1) * FRAME_SAMPLES];
                if let Some(source) = self.bed_plan.lane[lane] {
                    for sample in 0..FRAME_SAMPLES {
                        dst[sample] = bed[sample * channels + source];
                    }
                } else {
                    dst.fill(0.0);
                }
            }
            if let Some(channel) = self.bed_plan.lfe_channel {
                for sample in 0..FRAME_SAMPLES {
                    self.lfe[sample] = bed[sample * channels + channel];
                }
            } else {
                self.lfe.fill(0.0);
            }
            self.bed_read_offset += FRAME_SAMPLES * channels;
            self.compact_bed_pending();

            objects16::rebuild(
                &mut self.kernel,
                &entry.params,
                &self.bed5,
                &self.lfe,
                self.gain,
                &mut self.objects16,
            )?;
            self.render_objects(&entry, &entry.params)?;
            if self.metadata_pool.len() < 8 {
                entry.reset();
                self.metadata_pool.push(entry);
            }
            self.info.frames_in += 1;
            self.info.samples_in += FRAME_SAMPLES as u64;
        }
        Ok(())
    }

    fn compact_bed_pending(&mut self) {
        if self.bed_read_offset == 0 {
            return;
        }
        if self.bed_read_offset == self.bed_pending.len() {
            self.bed_pending.clear();
            self.bed_read_offset = 0;
        } else if self.bed_read_offset >= 1 << 20 {
            self.bed_pending.drain(..self.bed_read_offset);
            self.bed_read_offset = 0;
        }
    }

    fn push_limited_interleaved(
        output: &mut Vec<f32>,
        lim_gain: &mut f64,
        samples: &[f64],
        chs: usize,
        scale: f64,
    ) {
        if chs == 0 || samples.is_empty() {
            return;
        }
        const KNEE: f64 = 0.88;
        const CEIL: f64 = 0.985;
        const SPAN: f64 = CEIL - KNEE;
        const ATTACK: f64 = 0.15;
        const RELEASE: f64 = 0.0004;

        output.reserve(samples.len());
        if *lim_gain >= 0.999999 {
            let thresh = KNEE / scale.abs().max(1.0e-12);
            let mut fast_ok = true;
            for &raw in samples {
                fast_ok &= raw.abs() <= thresh;
            }
            if fast_ok {
                if (scale - 1.0).abs() < 1.0e-12 {
                    for &raw in samples {
                        output.push(raw as f32);
                    }
                } else {
                    for &raw in samples {
                        output.push((raw * scale) as f32);
                    }
                }
                return;
            }
        }
        for frame in samples.chunks_exact(chs) {
            let row_start = output.len();
            let mut peak = 0.0_f64;
            for &raw in frame {
                let v = raw * scale;
                if !v.is_finite() {
                    output.push(0.0);
                    continue;
                }
                let a = v.abs();
                if a > peak {
                    peak = a;
                }
                output.push(v as f32);
            }
            let target_lim = if peak > KNEE {
                let soft_peak = KNEE + SPAN * ((peak - KNEE) / SPAN).tanh();
                soft_peak / peak
            } else {
                1.0
            };
            if target_lim < *lim_gain {
                *lim_gain += (target_lim - *lim_gain) * ATTACK;
            } else {
                *lim_gain += (target_lim - *lim_gain) * RELEASE;
            }
            if *lim_gain < 0.999999 {
                let g = *lim_gain;
                for s in &mut output[row_start..] {
                    let mut v = f64::from(*s) * g;
                    let a = v.abs();
                    if a > CEIL {
                        v = v.signum() * (KNEE + SPAN * ((a - KNEE) / SPAN).tanh());
                    }
                    *s = v as f32;
                }
            }
        }
    }

    fn render_objects(&mut self, entry: &FrameMetadata, params: &FrameParams) -> Result<()> {
        let _ = params;
        let update = if entry.has_update { Some(&entry.update) } else { None };
        let frames_out = self.info.frames_out;
        if self.config.mode == Mode::Objects16 {
            self.output.reserve(FRAME_SAMPLES * OUTPUT_CHANNELS);
            for sample in 0..FRAME_SAMPLES {
                for ch in 0..OUTPUT_CHANNELS {
                    self.output.push(self.objects16[ch * FRAME_SAMPLES + sample]);
                }
            }
            self.info.samples_out += FRAME_SAMPLES as u64;
            self.info.frames_out += 1;
            return Ok(());
        }
        if let Some(binaural) = self.binaural.as_mut() {
            self.render_buf.clear();
            binaural.submit_frame(
                &self.objects16,
                update,
                frames_out as i64,
                entry.outer_offset,
                i64::from(self.config.object_delay_samples),
            )?;
            binaural.take_output(&mut self.render_buf);
            self.info.samples_out += (self.render_buf.len() / 2) as u64;
            Self::push_limited_interleaved(
                &mut self.output,
                &mut self.lim_gain,
                &self.render_buf,
                2,
                LEGACY_BINAURAL_REF_GAIN,
            );
        } else {
            let chs = self.speaker.channels();
            self.render_buf.clear();
            self.render_buf.resize(FRAME_SAMPLES * chs, 0.0);
            self.speaker.process(&self.objects16, update, &mut self.render_buf);
            Self::push_limited_interleaved(
                &mut self.output,
                &mut self.lim_gain,
                &self.render_buf,
                chs,
                1.0,
            );
            self.info.samples_out += FRAME_SAMPLES as u64;
        }
        self.info.frames_out += 1;
        Ok(())
    }

    pub fn pull_objects16(&mut self, out: &mut [f32]) -> Result<usize> {
        let block_len = OUTPUT_CHANNELS * FRAME_SAMPLES;
        let available_blocks = (self.output.len() - self.read_offset) / block_len;
        let max_blocks = out.len() / block_len;
        let blocks = available_blocks.min(max_blocks);
        for b in 0..blocks {
            let in_base = self.read_offset + b * block_len;
            let out_base = b * block_len;
            for sample in 0..FRAME_SAMPLES {
                for ch in 0..OUTPUT_CHANNELS {
                    out[out_base + ch * FRAME_SAMPLES + sample] =
                        self.output[in_base + sample * OUTPUT_CHANNELS + ch];
                }
            }
        }
        if blocks != 0 {
            self.read_offset += blocks * block_len;
            if self.read_offset == self.output.len() {
                self.output.clear();
                self.read_offset = 0;
            } else if self.read_offset >= 1 << 20 {
                self.output.drain(..self.read_offset);
                self.read_offset = 0;
            }
        }
        Ok(blocks * FRAME_SAMPLES)
    }

    pub fn pull(&mut self, out: &mut [f32], frames: usize) -> Result<usize> {
        let chs = self.info.output_channels as usize;
        if chs == 0 {
            return Ok(0);
        }
        let available = (self.output.len() - self.read_offset) / chs;
        let count = available.min(frames);
        if count != 0 {
            let start = self.read_offset;
            let samples = count * chs;
            let end = start + samples;
            out[..samples].copy_from_slice(&self.output[start..end]);
            let mut max_abs = 0.0_f32;
            let mut all_ok = true;
            for &value in &out[..samples] {
                let a = value.abs();
                all_ok &= a <= 1.0;
                if a > max_abs {
                    max_abs = a;
                }
            }
            if all_ok {
                let peak = f64::from(max_abs);
                if peak > self.info.peak {
                    self.info.peak = peak;
                }
            } else {
                for &value in &out[..samples] {
                    let magnitude = f64::from(value.abs());
                    if !value.is_finite() {
                        self.info.non_finite += 1;
                    } else {
                        if magnitude > self.info.peak {
                            self.info.peak = magnitude;
                        }
                        if magnitude > 1.0 {
                            self.info.over_unity += 1;
                        }
                    }
                }
            }
            self.read_offset = end;
            if self.read_offset == self.output.len() {
                self.output.clear();
                self.read_offset = 0;
            } else if self.read_offset >= 1 << 20 {
                self.output.drain(..self.read_offset);
                self.read_offset = 0;
            }
        }
        Ok(count)
    }

    pub fn buffered_frames(&self) -> usize {
        let chs = self.info.output_channels as usize;
        if chs == 0 {
            0
        } else {
            (self.output.len() - self.read_offset) / chs
        }
    }

    /// Renders the frame group that is still pending, without ending the stream.
    /// The browser worker calls this at a fragment boundary: every syncframe of
    /// the group has been pushed by then, so the frame is complete.
    pub fn flush_pending(&mut self) -> Result<()> {
        self.flush_pending_frame()?;
        self.process_ready_frames()
    }

    /// End of input: drains the last grouped frame and the binaural room tail.
    pub fn flush(&mut self) -> Result<()> {
        self.flush_pending_frame()?;
        self.process_ready_frames()?;
        self.render_buf.clear();
        if let Some(binaural) = self.binaural.as_mut() {
            let capacity = binaural.finish_capacity(self.config.tail_seconds);
            binaural.finish(capacity, &mut self.render_buf)?;
        }
        if !self.render_buf.is_empty() {
            Self::push_limited_interleaved(
                &mut self.output,
                &mut self.lim_gain,
                &self.render_buf,
                2,
                LEGACY_BINAURAL_REF_GAIN,
            );
        }
        self.info.ended = true;
        Ok(())
    }

    /// Number of output frames the binaural tail still holds (for UI progress).
    pub fn tail_capacity(&self) -> u32 {
        self.binaural
            .as_ref()
            .map(|runtime| runtime.finish_capacity(self.config.tail_seconds))
            .unwrap_or(0)
    }
}
