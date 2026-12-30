English / [简体中文](./README-CN.md)

# mpv-spatial (E-AC-3 JOC & Dolby AC-4 Native Spatial Audio Build)

> A deeply customized `mpv` / `libmpv` build engineered for **Dolby Atmos (E-AC-3 JOC)** and **Dolby AC-4 (A-JOC / IMS / Immersive)**, powered by a dual-backend native Rust + C++20 spatial audio core (`joc-core` + `OpenJOC` + `oxideav-ac4` + `ac4ims` + `joc-native`). It features fast-loading **`.sofa` / `.jochrtf` binaural HRTF rendering**, **native Table A AC-4 IMS headphone rendering**, **cross-engine loudness alignment with soft-knee limiting**, **built-in CLI 360° orbit rotation and 3-axis pose options**, **built-in and up to 64-channel custom `.json` speaker layouts**, a **native AirPods head-tracking bridge**, a unified extended UDP protocol (`JOCC v1/v2` + `IMSC v1` + `JOCS v1/v2` + `JOCX`), and deep first-class integration with **Feishin**.

## Table of Contents

- [1. Overview & Highlights](#1-overview--highlights)
- [2. System Architecture](#2-system-architecture)
- [3. Audio Decoding & Spatial Rendering Engines](#3-audio-decoding--spatial-rendering-engines)
  - [3.1 E-AC-3 / AC-3 JOC Dolby Atmos Engine (ad_joc)](#31-e-ac-3--ac-3-joc-dolby-atmos-engine-ad_joc)
  - [3.2 Native Dolby AC-4 Decoder & Spatial Engine (ad_ac4 + oxideav-ac4)](#32-native-dolby-ac-4-decoder--spatial-engine-ad_ac4--oxideav-ac4)
  - [3.3 Binaural HRTF & Room Acoustics Engine (.sofa / .jochrtf / Built-in HRTF)](#33-binaural-hrtf--room-acoustics-engine-sofa--jochrtf--built-in-hrtf)
  - [3.4 Multi-Channel Speaker Panning & Custom Speaker JSON Layouts](#34-multi-channel-speaker-panning--custom-speaker-json-layouts)
  - [3.5 Native AirPods Head-Tracking Bridge (airpods_joc_udp.swift)](#35-native-airpods-head-tracking-bridge-airpods_joc_udpswift)
- [4. Engine & Feature Matrix](#4-engine--feature-matrix)
- [5. Real-Time UDP Control & 3D Scene Telemetry Protocol (JOCC / JOCS / JOCX)](#5-real-time-udp-control--3d-scene-telemetry-protocol-jocc--jocs--jocx)
- [6. Feishin Integration & 3D Spatial Visualizer](#6-feishin-integration--3d-spatial-visualizer)
- [7. CLI Options Reference](#7-cli-options-reference)
- [8. Usage Examples](#8-usage-examples)
- [9. Build Instructions](#9-build-instructions)
- [10. Troubleshooting & Notes](#10-troubleshooting--notes)

---

## 1. Overview & Highlights

Upstream `mpv` relies on FFmpeg for Dolby audio playback, which typically discards object-based spatial metadata in **Dolby Digital Plus with Dolby Atmos (E-AC-3 JOC)** and lacks native immersive object rendering for **Dolby AC-4**.

This customized `mpv` / `libmpv` build links a unified native Rust library (**`libjoc_native`**) enabled via `-Djoc-core-dir=...`, delivering an end-to-end spatial audio pipeline from bitstream parsing to **`.sofa` / `.jochrtf` binaural HRTF rendering**, **built-in & custom `.json` speaker array panning**, **real-time head tracking**, and **3D soundstage telemetry**:

- **Dual-Backend E-AC-3 JOC Atmos Engine (`ad_joc`, `joc_native v4`)**: Supports both `legacy` (`joc-core` + FFmpeg 5.1/7.1 bed with zero per-frame hot-path heap allocations) and `openjoc` (pure-Rust decoding with `DialnormMode::Analog`, 40 Hz dynamic 3DoF binaural HRIR worker, extended layouts up to `22.2` and custom 64-ch JSON), with full `off` / `fixed` / `airpods` head tracking on both engines.
- **Native Dolby AC-4 & IMS Engine (`ad_ac4` + `oxideav-ac4` + `ac4ims`, `ac4_native v6`)**: Pure-Rust ETSI TS 103 190-1 / -2 decoder supporting **A-JOC object audio** (up to **31 direct spatial objects + LFE**, subblock equal-power panning), **AC-4 IMS (Immersive Stereo strictly using native Dolby Table A room acoustics, with `builtin.personalized_headphone` statically embedded at compile time and no external `rosella/` folder required)**, **7.0.4 / 7.1.4 / 9.0.4 / 9.1.4 Immersive Channel Elements**, **22.2**, and Mono / Stereo / 5.1 / 7.1 coding.
- **Unified Loudness Alignment, Gain Isolation & Soft-Knee Limiting**: E-AC-3 OpenJOC uses `DialnormMode::Analog`, Legacy binaural paths apply a `+5.6 dB` (`1.9054607`) reference gain match, and every spatial path (OpenJOC / Legacy / AC-4 A-JOC / AC-4 IMS) shares a frame-linked soft-knee peak limiter (`KNEE = 0.88`, `CEIL = 0.985`). `--ad-joc-gain-db` and `--ad-ac4-gain-db` strictly affect spatial streams only—non-spatial stereo AC-4 and plain E-AC-3 remain at `0 dB`.
- **Built-in CLI Soundstage Rotation & 3-Axis Pose Controls**: Both `ad_joc` and `ad_ac4` support `--yaw`, `--pitch`, `--roll` fixed offsets and `--rotate-dps` continuous 360° orbit rotation (signed clockwise/counter-clockwise) directly from the command line without external UDP scripts, composable with live UDP controls.
- **Fast `.sofa` & `.jochrtf` Binaural HRTF Engine**: Supports **AES69 `.sofa`** datasets (KEMAR, KU100, SADIE II, SONICOM, HUTUBS, personal scans) with single-pass HDF5 `Data.IR` loading (~0.4s startup vs. ~8.6s with per-row decompression), pre-processed **`.jochrtf`**, and embedded HRTFs. Broken or unsupported external HRTF files automatically fall back to built-in D2 and report the fallback state over telemetry.
- **Built-in & Custom Speaker Layout `.json` Support**: Supports planar and height layouts (`2.0` through `9.1.6` & `22.2`) plus custom `.json` speaker arrays (up to 64 channels) via `--ad-joc-layout-file` / `--ad-ac4-layout-file`, with real per-speaker output RMS metering.
- **Native AirPods Head Tracking (macOS 14+)**: Includes `airpods_joc_udp.swift`, leveraging Apple `CoreMotion` (`CMHeadphoneMotionManager`) at up to 120 Hz with **Off**, **Fixed**, and **Apple-style Audio-Clock Auto-Recentering (`airpods`)** modes, persisting UDP head-tracking and IMS tuning states across track changes.
- **Unified Extended UDP Protocol (`JOCC v1/v2` + `IMSC v1` + `JOCS v1/v2` + `JOCX`)**: Split control-RX / scene-TX UDP sockets with `seq` anti-rollback filtering, Rust-unified scene packing (`joc_pack_scene` / `ac4_pack_scene`), backward-compatible base packets plus a 232-byte `JOCX` v1 metadata trailer, and `IMS` / `NON_SPATIAL` / `RESET` status flags.
- **First-Class Feishin Integration**: Seamless auto-probing, 3-port dynamic UDP allocation, Electron main-process UDP↔IPC bridge, real-time 3D soundstage visualizer (up to 31 objects or live speaker array), live head-tracking & AC-4 IMS room tuning, accurate pipeline latency readout, instant seek/track-change canvas reset, and unified Apple Music HLS / MV spatial audio playback.
- **Full Cross-Platform mpv Stack**: Retains all upstream mpv backends (macOS CoreAudio / VideoToolbox / Cocoa / Vulkan / libplacebo; Windows MSYS2 `UCRT64` static builds / WASAPI / D3D11 / SMTC; Linux Debian 12 portable builds / PipeWire / PulseAudio / ALSA / Wayland / VAAPI / Vulkan), compiled with Rust `lto = "fat"` and `codegen-units = 1`.

---

## 2. System Architecture

```mermaid
flowchart TB
    MPV["<b>mpv / libmpv</b><br/>Demuxer (MP4 / MKV / M2TS / HLS ...)"]

    ADJOC["<b>audio/decode/ad_joc.c + joc_eac3.c</b><br/>FFmpeg Bed / OpenJOC Framing<br/>Split RX/TX UDP Hub + seq Filter"]
    ADAC4["<b>audio/decode/ad_ac4.c + ac4_native.h</b><br/>AC-4 Wrapper (ac4_open_v3 / push / pull)<br/>Split RX/TX UDP Hub + seq Filter"]

    MPV -- "E-AC-3 / AC-3 JOC" --> ADJOC
    MPV -- "Dolby AC-4 (syncframe / raw MP4)" --> ADAC4

    subgraph NATIVE["libjoc_native (Rust + C++20 — joc_native v4 / ac4_native v6)"]
        direction TB
        JOC["<b>joc-core + OpenJOC (E-AC-3 JOC)</b><br/>• Legacy (+5.6 dB match / zero per-frame alloc) or OpenJOC (Analog Dialnorm)<br/>• 40 Hz 3DoF HRIR worker + AirPods auto-recenter on both backends<br/>• Built-in CLI rotation/pose + soft limiter (0.88/0.985) + joc_pack_scene"]
        AC4["<b>oxideav-ac4 + ac4ims + ac4.rs (Dolby AC-4)</b><br/>• Dedicated 16MB stack worker + auto IMS / A-JOC detection<br/>• Native Table A AC-4 IMS (embedded) + on-demand DirectPair + 5.3ms fade<br/>• Up to 31 direct objects + non-spatial stereo AC-4 skips gain-db<br/>• Built-in CLI rotation/pose + soft limiter (0.88/0.985) + ac4_pack_scene"]

        subgraph RENDER["Shared Spatial Backends (joc-core & OpenJOC & ac4ims)"]
            direction LR
            BIN["<b>Binaural HRTF & IMS Renderer</b><br/>• Fast single-pass .sofa / .jochrtf / D1 / D2<br/>• Native Table A AC-4 IMS (32-slot smooth room xfade)<br/>• Near/Mid/Far + Walk / Focus / Height"]
            SPK["<b>Multi-Channel Speaker Renderer</b><br/>• Built-in 2.0 .. 9.1.6 / 22.2 layouts<br/>• Up to 64-ch custom speaker .json<br/>• Real per-speaker output RMS[16]"]
        end

        JOC --> RENDER
        AC4 --> RENDER
    end

    ADJOC -- "C FFI" --> JOC
    ADAC4 -- "C FFI" --> AC4

    AO["<b>mpv Audio Output</b><br/>CoreAudio / WASAPI / PipeWire / ALSA ..."]
    FEISHIN["<b>Feishin (Electron Main UDP↔IPC Bridge)</b><br/>atmos-udp.ts → atmos.store.ts → 3D Soundstage UI"]
    AIRPODS["<b>airpods_joc_udp.swift</b><br/>macOS 14+ CoreMotion Head Tracking (60Hz)"]

    RENDER -- "Float32 PCM (optional int24)" --> AO
    RENDER -- "UDP JOCS v1+JOCX (512B) / v2+JOCX (776B)" --> FEISHIN
    FEISHIN -. "UDP JOCC v1 (116B)" .-> ADJOC
    FEISHIN -. "UDP JOCC v2 (180B) / IMSC v1 (116B)" .-> ADAC4
    AIRPODS -- "UDP JOCC (116B)" --> ADJOC
    AIRPODS -- "UDP JOCC (116B)" --> ADAC4
```

---

## 3. Audio Decoding & Spatial Rendering Engines

### 3.1 E-AC-3 / AC-3 JOC Dolby Atmos Engine (`ad_joc`)

Source files: `audio/decode/ad_joc.c`, `audio/decode/joc_eac3.c`, `crates/joc-core`, `crates/joc-native`

- **Framing & Parsing**: `joc_eac3_audio_frame_bytes()` extracts frame-aligned E-AC-3 packets from the incoming byte stream and feeds JOC extension payloads into `joc_push_eac3()` / `joc_flush_pending()`.
- **Hybrid Bed + Object Reconstruction**:
  - Decodes the underlying 6-channel (5.1) or 8-channel (7.1) E-AC-3 bed via FFmpeg `libavcodec` (`push_bed`) into interleaved float PCM and supplies it to `joc_push_pcm()` whenever `needs_bed_pcm` is active.
  - Reconstructs full 3D bed + dynamic object channels (up to 16 channels) inside `joc-core`.
- **Loudness, Limiting & Tracking Refinements**:
  - The `OpenJOC` backend sets `DialnormMode::Analog` to bypass stream dialnorm attenuation (~11–13 dB on typical Atmos music) and tightens HRIR refresh throttling to `25 ms / 0.015 rad` (40 Hz) to match AC-4.
  - The `Legacy` backend (`joc-core`) applies `+5.6 dB` (`1.9054607`) binaural reference gain alignment, reuses internal `render_buf` / `payload_buf` buffers to eliminate per-frame heap allocations, and implements full `off` / `fixed` / `airpods` audio-clock auto-recentering in `lib.rs`.
  - Both backends include a multi-channel linked soft-knee limiter (`KNEE = 0.88`, `CEIL = 0.985`). Plain E-AC-3 streams without JOC metadata fall back to FFmpeg's `ad_lavc` untouched by `--ad-joc-gain-db`.
- **Sample-Accurate Playback & Built-in CLI Rotation**:
  - Pulls 48 kHz float PCM in 512-sample blocks (`joc_pull()`).
  - Accurately trims trailing room reverberation at EOF to `frames_in * JOC_FRAME_SAMPLES`.
  - Supports built-in CLI fixed pose (`--ad-joc-yaw/pitch/roll`) and continuous 360° orbit rotation (`--ad-joc-rotate-dps`), cross-track UDP head-tracking persistence, `.sofa` / `.jochrtf` HRTFs, custom speaker `.json` layouts, optional 24-bit quantization (`int24`), and full UDP control/scene telemetry.

---

### 3.2 Native Dolby AC-4 Decoder & Spatial Engine (`ad_ac4` + `oxideav-ac4`)

Source files: `audio/decode/ad_ac4.c`, `audio/decode/ad_ac4.h`, `audio/decode/ac4_native.h`, `crates/joc-native/src/ac4.rs`, `crates/oxideav-ac4/src/*`

The AC-4 bridge isolates decoding and rendering onto a dedicated worker thread (`ac4-decoder`) configured with a **16 MB stack**, ensuring safe execution of deep QMF/filterbank state across all platforms.

#### (1) Framing, TOC & Error Concealment (`decoder.rs`)
- **Dual Framing Support**: Handles both `0xAC40` / `0xAC41` syncframes (with Annex G.4.2 CRC validation on `0xAC41`) and bare ISO BMFF MP4 `raw_ac4_frame()` payloads.
- **Latency Modes**: Supports `Raw`, `Aligned` (Table 188 `d_pcm` + aligned QMF tool delay), and `Trimmed` delay compensation; `ad_ac4` operates in `Raw` mode for minimal playback latency.
- **Discontinuity & Seek Recovery**: Tracks `sequence_counter` continuity with error concealment (`concealment`, `await_iframe`). On seek (`ad_ac4_reset` → `ac4_reset`), the decoder, smooth peak limiter, and `BinauralStage` are cleanly reset—including re-registering all 16 spatial sources and current head pose—eliminating post-seek silence.

#### (2) Spectral Frontends & Bandwidth Extension
- **ASF (`asf_data.rs`)**: Supports long and short block-switched window groups, all 11 spectral Huffman codebooks (with unsigned sign bits and codebook 11 escape decoding), continuous cross-group DPCM scalefactors, `sign(q) * |q|^(4/3)` dequantization, §5.1.4 Spectral Noise Fill (SNF) seeded from `sequence_counter`, and KBD-windowed IMDCT overlap-add.
- **SSF (`ssf_synth`)**: Speech Spectral Frontend granule synthesis and multi-block IMDCT concatenation.
- **A-SPX (`aspx.rs`)**:
  - Implements all **18 Annex A.2 Huffman codebooks** (`ENV` & `NOISE`, `LEVEL` & `BALANCE`, `15/30 dB`, `F0/DF/DT`).
  - Handles `FIXFIX`, `FIXVAR`, `VARFIX`, and `VARVAR` framing with **cross-frame `var_bord_left` inheritance** from the previous frame's `var_bord_right` per channel—ensuring bit-exact `DurationDependent` frequency resolution resolution and eliminating bitstream desync artifacts on P-frames.
  - Supports TNS covariance/chirp HF generation, `aspx_balance` joint stereo dequantization (Pseudocode 84, `PAN_OFFSET = 12`), harmonic tone & noise floor injection, envelope limiter (Pseudocodes 96–101), and per-channel / cross-channel geometric-mean synchronized companding (§5.7.5).
- **A-CPL**: Channel-pair and multichannel parametric coupling (`ASPX_ACPL_1/2/3`) with SAP matrix processing and QMF group-delay alignment for LFE/residual tracks.

#### (3) A-JOC Object-Based Audio Reconstruction (`ajoc.rs`, `ajoc_data.rs`, `ajoc_substream.rs`)
- **Dynamic & Static Downmixes**:
  - **Dynamic (`var_channel_element`)**: Supports SIMPLE and A-SPX modes for arbitrary even/odd downmix counts, properly ordering `odd_tail` + `pairs` spectra and transform metadata so inverse-phase cancellation coefficients align accurately with main channels.
  - **Static 5.0/5.1 (`b_static_dmx`)**: Supports SIMPLE and full 5_X carrier rendering (`ASPX`, `ASPX_ACPL_1..3`).
- **Adaptive Differential Matrix Decoding**:
  - 64-subband complex QMF domain with all 8 parameter-band configurations (23 / 15 / 12 / 9 / 7 / 5 / 3 / 1 bands).
  - Supports Fine (101 dry / 41 wet) and Coarse (51 dry / 21 wet) quantizers with `DIFF_FREQ` and `DIFF_TIME` modulo decoding.
  - **`AjocDiffState` Adaptation**: Automatically remaps bands and rescales previous quantization indices whenever an object switches `quant_select` (Fine ↔ Coarse) or `num_bands`, preventing `DIFF_TIME` divergence spikes.
- **Decorrelation, Interpolation & Dialogue Enhancement**:
  - Computes pre-matrix parameters `D = |C_wet^T| × C_dry`, drives cyclic decorrelators (`D0, D2, D1` per §5.7.3.5), and applies linear-ramp per-slot interpolation (`AjocInterpolator`) across multi-data-point frames without overshoot.
  - Implements both Full-mode (§5.8.2.3) and Core-mode (§5.8.2.4) Dialogue Enhancement (`0–12 dB`), clamped by bitstream `de_max_gain`.
- **OAMD Metadata**: Continuously tracks per-object 3D coordinates (`x: 0..62`, `y: 0..62`, `z: -15..15`), active state, and dynamic object gain.

#### (4) Immersive Channel Elements (ICE) & 22.2
- Decodes **7.0.4 / 7.1.4 / 9.0.4 / 9.1.4** across all five codec modes (`SCPL`, `ASPX_SCPL`, `ASPX_ACPL_1`, `ASPX_ACPL_2`, `ASPX_AJCC`) in both **Full** (§4.7.2) and **Core** (§4.7.3) modes with optional QMF-domain Dialogue Enhancement, as well as **22.2** (24-channel with dual LFE).

#### (5) Native Table A Dolby AC-4 IMS Headphone Engine (`ac4ims` / `ims.rs`)
- **Strict Native Dolby Table A Rendering**: Automatically detects AC-4 IMS packets and routes them through `ac4ims`. External Table B and external `.sofa`/`.jochrtf` spectral override paths are completely removed so direct sound remains transparent without hollow/muffled coloration.
- **Compile-Time Room Embedding & Custom Table A Profiles**: `build.rs` statically embeds `builtin.personalized_headphone` into the binary (panicking at build time if missing so CI never produces silent fallbacks), eliminating the need to ship an external `rosella/` folder in release archives. Custom Table A `.personalized_headphone` / `.npz` room profiles remain supported via `--ad-ac4-ims-profile` or UDP.
- **On-Demand Core Synthesis & Pop-Free Switching**:
  - Skips the redundant second 64-band QMF `DirectPair` stereo synthesis while playing purely in `headphones` mode; switching to `core` automatically warms up one frame and performs a **256-sample (~5.3 ms) smooth cross-fade**.
  - Hot-switching room files or adjusting native FDN parameters (`decay`, `hf-damp`, `room-size`, `predelay`) smoothly cross-fades `eff_damping_`, `eff_output_`, and delay lines over 32 slots.
  - UDP IMS tuning, mode, and profile selections persist across track changes.

#### (6) Spatial Rendering, Subblock Panning, Gain Isolation & Built-in Rotation (`ac4.rs` / `ad_ac4.c`)
- Renders up to **31 direct spatial objects + LFE** (`JOCS v2`) with per-subblock equal-power gain interpolation across OAMD object blocks, eliminating 42 ms step artifacts on fast-moving objects.
- Supports both `openjoc` (40 Hz dynamic 3DoF binaural worker over configurable virtual layouts `5.1`..`9.1.4`, unity reference gain) and `legacy` (`BinauralRenderer` over virtual `7.1.4`, `+5.6 dB` reference gain `1.9054607`) binaural engines, plus direct multi-channel speaker output with real-time per-speaker output RMS (`speaker_rms[16]`).
- Includes a transparent soft-knee smooth peak limiter (`KNEE = 0.88`, `CEIL = 0.985`) and master/channel gain ramping; non-spatial stereo AC-4 streams (neither A-JOC nor IMS) automatically bypass `--ad-ac4-gain-db` (staying at `0 dB`) and skip binaural tail flushing at EOF.
- Supports built-in CLI pose and 360° rotation (`--ad-ac4-yaw/pitch/roll/rotate-dps`, composable with UDP controls) and emits an explicit `RESET`-flagged `JOCS` packet with an incremented `scene_epoch` on seek/reset.

---

### 3.3 Binaural HRTF & Room Acoustics Engine (`.sofa` / `.jochrtf` / Built-in HRTF)

Source files: `crates/joc-core/src/sofa_binaural.rs`, `crates/joc-core/src/jochrtf.rs`, `crates/joc-native/src/ac4.rs`

`BinauralRenderer` performs hybrid complex-QMF HRIR convolution and virtual early-reflection room synthesis and supports **three HRTF sources**:

#### (1) Supported HRTF Formats

| Format | Extension / Input | Description & Use Cases |
| :--- | :--- | :--- |
| **AES69 SOFA Standard** | `.sofa` file path | Industry-standard **Spatially Oriented Format for Acoustics** (`SimpleFreeFieldHRIR` convention). Load public or personalized HRIR datasets directly—such as **KEMAR, Neumann KU100, SADIE II, HUTUBS, CIPIC, IRCAM Listen, or Mesh2HRTF personal ear scans**—automatically parsed and converted into 48 kHz hybrid QMF filter kernels |
| **Native Precompiled HRTF** | `.jochrtf` file path | Compact binary HRTF field format optimized for `joc-core`, pre-converted for instant startup and minimal memory footprint |
| **Built-in Embedded HRTF** | Empty `""` or preset name | Statically embedded inside `libjoc_native` (`embedded_hrtf`), enabling zero-configuration spatial headphone playback out of the box |

#### (2) HRTF Resolution, Fast SOFA Loading & Fallback Order (`--ad-joc-hrtf` / `--ad-ac4-hrtf`)
1. **External file path**: If the option points to an existing local `.sofa` or `.jochrtf` file, the engine loads it directly. In OpenJOC (`openjoc-sofa`), HDF5 `Data.IR` datasets are read in a single pass rather than row-by-row, avoiding repeated zlib chunk decompression and cutting typical 48 kHz `.sofa` startup time from ~8.6s down to ~0.4s.
2. **Embedded preset lookup**: Supports built-in presets (`D1` / `KU100`, `D2` / `KEMAR`, and any compiled-in `.jochrtf` names).
3. **Automatic fallback & telemetry**: If an external `.sofa` or `.jochrtf` file is missing, corrupt, or incompatible, both `ad_joc` and `ad_ac4` automatically fall back to built-in `D2` (`D2 (fallback)`), set `JOC_SCENE_FLAG_HRTF_FALLBACK` in `JOCS`, and report the active HRTF name/taps inside the `JOCX` extension trailer.

#### (3) Room Acoustics & Real-Time Interactive Controls
- **Virtual 7.1.4 Spatial Stage (AC-4 Binaural)**: AC-4 objects are equal-power panned onto a virtual `7.1.4` spatial array (LFE on slot 0 + 11 directional virtual speakers across floor and height layers) before entering `BinauralRenderer` for hybrid QMF HRTF convolution and room reflection synthesis; E-AC-3 JOC feeds all 16 reconstructed bed/object channels directly into the binaural stage.
- **Distance / Room Profiles (`--mode`)**:
  - `near` (profile `0`): Intimate near-field monitoring with strong direct-to-reverberant ratio.
  - `mid` (profile `1`, default): Balanced studio/cinema soundstage.
  - `far` (profile `2`): Spacious hall acoustics with deeper spatial reflections.
- **Interactive Acoustic Controls**:
  - **Focus (`0.0..1.0`)**: Directional beam-like emphasis toward the listener's facing direction (up to `+6 dB` on-axis, `-15 dB` off-axis).
  - **Height (`0.0..3.0`)**: Scales vertical elevation of overhead channels/objects.
  - **Room Walk (`x, y, z`)**: Moves the listener physically inside the virtual room (clamped to safe margins), updating both direct angles and early reflections.
  - **16-Channel Independent Gains (`gains[16]`, `0.0..4.0`)**: Per-channel/object level adjustment or solo/mute.

---

### 3.4 Multi-Channel Speaker Panning & Custom Speaker JSON Layouts

Source files: `crates/joc-core/src/speaker.rs`, `crates/joc-native/src/ac4.rs`

The speaker renderer performs multi-layer equal-power panning from 3D object space `(u, v, w)` to physical speaker outputs, supporting both **built-in standard presets** and **custom speaker layout `.json` files**:

#### (1) Built-in Speaker Layout Presets
Pass any standard layout name to `--ad-joc-layout` / `--ad-ac4-layout`:
- Planar layouts: `mono`, `2.0` / `stereo` / `fl-fr`, `3.0`, `4.0`, `5.0`, `5.1`, `7.0`, `7.1`
- Height-enabled layouts: `5.1.2`, `5.1.4`, `7.1.2`, `7.1.4`, `9.1.4`, `9.1.6`, etc.
- **Automatic Folddown & LFE Routing**:
  - Layouts without height rows automatically apply smooth folddown attenuation (`-4.5 dB` rear/height attenuation for stereo; `-3.0 dB` height attenuation for planar surround).
  - Layouts with height rows split energy between floor and ceiling via equal-power `cos(π/2 · w)` / `sin(π/2 · w)` weighting.
  - LFE routes directly to the dedicated LFE channel when present, or folds into L/R at `0.25` gain for stereo/no-LFE layouts.

#### (2) Custom Speaker Layout `.json` Configuration
For **non-standard speaker counts (up to 64 channels), asymmetric room placements, custom overhead/wide speaker angles, or custom physical output channel maps (`chmap`)**, pass a `.json` file path via `--ad-joc-layout-file` / `--ad-ac4-layout-file` (or directly to `--ad-joc-layout`):

- **Configurable Properties**:
  - **Output channel count & mpv `chmap`**: Match the exact channel order expected by your AVR, audio interface, CoreAudio, WASAPI, or PipeWire sink.
  - **Per-speaker 3D placement & channel index**: Define each physical speaker's name, output channel slot, layer (floor vs. height), and normalized room coordinates `(x, y, z)`.
  - **LFE & Folddown Controls**: Assign an explicit `lfe_channel` (or omit/null for automatic L/R folddown) and toggle stereo folddown attenuation.

**Example Custom Speaker `.json` (Asymmetric 5.1.2 Living-Room Layout):**

```json
{
  "name": "custom-living-room-5.1.2",
  "chmap": "fl-fr-fc-lfe-bl-br-tfl-tfr",
  "lfe_channel": 3,
  "stereo_attenuation": false,
  "speakers": [
    { "name": "FL",  "channel": 0, "x": 0.0,  "y": 0.0,  "z": 0.0 },
    { "name": "FR",  "channel": 1, "x": 1.0,  "y": 0.0,  "z": 0.0 },
    { "name": "FC",  "channel": 2, "x": 0.5,  "y": 0.0,  "z": 0.0 },
    { "name": "BL",  "channel": 4, "x": 0.0,  "y": 0.85, "z": 0.0 },
    { "name": "BR",  "channel": 5, "x": 1.0,  "y": 0.85, "z": 0.0 },
    { "name": "TFL", "channel": 6, "x": 0.1,  "y": 0.35, "z": 1.0 },
    { "name": "TFR", "channel": 7, "x": 0.9,  "y": 0.35, "z": 1.0 }
  ]
}
```

> **Note**: Coordinates follow the Dolby Atmos / OAMD room convention—`x` (`0.0` left → `0.5` center → `1.0` right), `y` (`0.0` front wall → `1.0` rear wall), `z` (`0.0` ear-level floor → `1.0` ceiling). Refer to `crates/joc-core/src/speaker.rs` (or bundled sample presets) for exact schema field names in your branch.

---

### 3.5 Native AirPods Head-Tracking Bridge (`airpods_joc_udp.swift`)

Source file: `airpods_joc_udp.swift` (Requires **macOS 14.0+**)

- Reads live headphone IMU orientation via Apple's `CMHeadphoneMotionManager` (`CoreMotion`) for AirPods Pro / AirPods Max / AirPods 3 & 4 / compatible Beats headphones.
- Streams standard 116-byte `JOCC` UDP packets to `127.0.0.1:17650` (configurable host, port, 5–120 Hz update rate, and per-axis inversion).
- **Head-Tracking Modes**:
  - **`off` (`0`)**: Disables head rotation.
  - **`fixed` (`1`)**: World-locked soundstage relative to the initial reference pose.
  - **`airpods` (`2`)**: Apple-style adaptive recentering—once the head remains still (`< 0.015 rad` across all axes for `>= 0.6s`), the reference frame exponentially glides toward the listener's new heading using `--recenter-sec` (default `4.0s`).
- **Quick Recenter & Lifecycle**:
  - Auto-recenters on AirPods connect/reconnect.
  - Interactive terminal commands (`r`/`reset` to recenter, `q`/`quit` to exit) plus `SIGUSR1` signal support for external GUI recentering triggers.

---

## 4. Engine & Feature Matrix

| Feature / Capability | E-AC-3 / AC-3 JOC (`ad_joc`, `joc_native v4`) | Dolby AC-4 (`ad_ac4` / `oxideav-ac4` / `ac4ims`, `ac4_native v6`) |
| :--- | :--- | :--- |
| **Core Engine** | Dual backend: `legacy` (`joc-core` + FFmpeg) / `openjoc` | Pure-Rust `oxideav-ac4` + C++20 `ac4ims` + `openjoc` / `legacy` binaural |
| **Containers / Framing** | MP4 / MKV / M2TS / HLS / Raw E-AC-3 | MP4 (`raw_ac4_frame`) / `0xAC40` & `0xAC41` syncframes / HLS |
| **Spatial Formats** | Joint Object Coding (LFE + 15 objects) | A-JOC (LFE + up to 31 objects), **IMS Native Table A**, ICE 7.1.4/9.1.4, 22.2, 5.1/7.1 |
| **Spectral / Coding Tools** | FFmpeg 5.1/7.1 Bed + JOC / OpenJOC (`DialnormMode::Analog`) | ASF (block-switched + SNF), SSF, A-SPX (18 HCBs + TNS + Sync Companding), A-CPL, IMS FDN |
| **Binaural HRTF / Room** | Fast **`.sofa` (AES69)** / **`.jochrtf`** / Built-in D1 & D2 + auto fallback | A-JOC: `.sofa` / `.jochrtf` / D1 & D2; IMS: embedded Native Table A + `.personalized_headphone` / `.npz` |
| **Loudness & Limiting** | OpenJOC `Analog` + Legacy `+5.6 dB` match + soft limiter (`0.88/0.985`) | A-JOC/IMS soft limiter (`0.88/0.985`) + Legacy `+5.6 dB` match; non-spatial stereo AC-4 skips `gain-db` |
| **Room Distance Modes** | `near` / `mid` / `far` | A-JOC: `near` / `mid` / `far`; IMS: native FDN tuning (`room-mix`/`size`/`decay`/`hf-damp`/`tilt`/`predelay`) |
| **Speaker Output & Custom** | Built-in `2.0`..`22.2` + **Custom `.json` (up to 64ch)** | Built-in `2.0`..`9.1.6` + **Custom `.json`** + real `speaker_rms[16]` |
| **Dialogue Enhancement** | — | `0–12 dB` (Full & Core modes) |
| **Head Tracking & CLI Pose** | `off` / `fixed` / `airpods` (both backends) + CLI `yaw/pitch/roll/rotate-dps` | `off` / `fixed` / `airpods` + CLI `yaw/pitch/roll/rotate-dps` (A-JOC) |
| **Spatial Controls** | Walk / Focus / Height / 16-ch Gains / Gain dB | Walk / Focus / Height / 32-ch Gains / Gain dB / live IMS tuning & cross-faded mode switch |
| **UDP Telemetry & Ctrl** | `JOCC v1` (116B) / `JOCS v1 + JOCX` (512B, 280B compat prefix) | `JOCC v1/v2` (116B/180B) + `IMSC v1` (116B) / `JOCS v2 + JOCX` (776B, 544B compat prefix) |
| **24-bit Quantization** | Yes (`--ad-joc-int24`) | Yes (`--ad-ac4-int24`) |

---

## 5. Real-Time UDP Control & 3D Scene Telemetry Protocol (JOCC / JOCS / JOCX)

Both `ad_joc` and `ad_ac4` use a unified little-endian binary UDP protocol over `127.0.0.1` with **separated control-RX (`bind`) and scene-TX (`connect`) sockets**. Scene packets are packed in Rust (`joc_pack_scene` / `ac4_pack_scene`) with backward-compatible base layouts plus a versioned **`JOCX`** extension trailer.

### 5.1 Control Packet `JOCC` (External → mpv `--ctrl-port`, 116B v1 / 180B v2)

- **Sequence Anti-Rollback**: Non-reset packets with `seq != 0` are checked via signed wrap-around difference (`(int32_t)(seq - last_seq)`); stale/duplicate packets in `(-1024, 0]` are dropped while `FLAG_RESET` always applies immediately.

| Offset (Bytes) | Type | Field | Description |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | `0x43434F4A` (ASCII `"JOCC"`) |
| `4` | `uint32` | `version` | `1` (116B, 16-ch gains) or `2` (180B, 32-ch gains for AC-4) |
| `8` | `uint32` | `flags` | Bitmask flags (see below) |
| `12` | `uint32` | `seq` | Monotonically increasing sequence number (`0` bypasses rollback filter) |
| `16` | `float32` | `yaw` | Head yaw angle (radians) |
| `20` | `float32` | `pitch` | Head pitch angle (radians) |
| `24` | `float32` | `roll` | Head roll angle (radians) |
| `28` | `float32` | `x` | Listener room walk X offset (meters) |
| `32` | `float32` | `y` | Listener room walk Y offset (meters) |
| `36` | `float32` | `z` | Listener room walk Z offset (meters) |
| `40` | `float32` | `focus` | Directional focus (`0.0` .. `1.0`) |
| `44` | `float32` | `height` | Elevation height scale (`0.0` .. `3.0`, default `1.0`) |
| `48` | `float32` | `gain_db` | Master gain (`-60.0` .. `12.0` dB, requires `FLAG_GAIN_DB`) |
| `52` | `float32[16]` / `float32[32]` | `gains` | Per-channel linear gains (`0.0` .. `4.0`, requires `FLAG_GAINS`) |

**`flags` Bitmask:**

| Bitmask | Flag Name | Action |
| :---: | :--- | :--- |
| `1 << 0` (`0x01`) | `FLAG_GAINS` | Apply `gains` channel gain multipliers |
| `1 << 1` (`0x02`) | `FLAG_GAIN_DB` | Apply master `gain_db` |
| `1 << 2` (`0x04`) | `FLAG_RESET` | Reset pose, walk, focus, height, and gains to defaults & recenter |
| `1 << 3` (`0x08`) | `FLAG_AIRPODS` | Switch head tracking to `airpods` (adaptive auto-recenter) |
| `1 << 4` (`0x10`) | `FLAG_FIXED` | Switch head tracking to `fixed` (world-locked) |
| `1 << 5` (`0x20`) | `FLAG_RECENTER` | Immediately recenter current head attitude as forward |
| `1 << 6` (`0x40`) | `FLAG_OFF` | Disable head tracking (`off`) |

**AC-4 IMS Control Packet `IMSC` (External → mpv `--ad-ac4-ctrl-port`, 116 Bytes):**
- `0..15`: `magic` (`0x43534D49`, ASCII `"IMSC"`), `version` (`1`), `flags` (`1<<0` `TUNING`, `1<<1` `MODE`, `1<<2` `PROFILE`, `1<<3` `RESET`), `seq`.
- `16..47`: 8 IMS tuning fields (`float32` `room_mix`, `direct_mix`, `room_tilt`, `room_size`, `decay`, `hf_damp`, `diffusion`, plus `int32` `predelay`).
- `48..115`: `uint32` `mode` (`1=headphones`, `0=core`, with 256-sample cross-fade) + `char[64]` `profile` (native Table A `.personalized_headphone` / `.npz` filename).

### 5.2 3D Scene Telemetry Packet `JOCS` (mpv → External `--scene-port`)

| Variant | Base Bytes | Total with `JOCX` | Emitted By | Object Capacity |
| :--- | :---: | :---: | :--- | :--- |
| **`JOCS v1`** | `280` | `512` | `ad_joc` (E-AC-3 JOC) | LFE + 15 objects (`scene[64]`) |
| **`JOCS v2`** | `544` | `776` | `ad_ac4` (Dolby AC-4) | LFE + up to 31 direct objects (`scene[128]`) |

**Header & Base Layout:**
- `0..23`: `magic` (`0x53434F4A`, `"JOCS"`), `version` (`1` or `2`), `flags`, `profile` (`0=near`, `1=mid`, `2=far`), `pts` (`float64`, seconds).
- **`flags` Bitmask**:
  - `1 << 0` (`0x01`): `BINAURAL` — Binaural HRTF rendering active.
  - `1 << 1` (`0x02`): `CONFIRMED` — Confirmed JOC / A-JOC spatial metadata present.
  - `1 << 2` (`0x04`): `RESET` — Emitted immediately on seek/flush/reset with an incremented `scene_epoch` to clear stale UI trails.
  - `1 << 3` (`0x08`): `HAS_EXT` — Indicates the 232-byte `JOCX` v1 trailer is appended right after the base payload.
  - `1 << 4` (`0x10`): `HRTF_FALLBACK` — External `.sofa`/`.jochrtf` failed validation and automatically fell back to built-in HRTF.
  - `1 << 5` (`0x20`): `NON_SPATIAL` — Plain non-spatial stereo AC-4 stream (`--ad-ac4-gain-db` bypassed).
  - `1 << 6` (`0x40`): `IMS` — Native Table A Dolby AC-4 IMS active (`scene` carries 19-band room ratios plus direct/room RMS).
- **v1 Payload (`offset 24`, `float32[64]`)**: `scene[0..44]` = 15 objects `(x, y, z)`; `scene[45]` = LFE RMS; `scene[46..60]` = 15 objects RMS; `scene[61..63]` = listener walk `(x, y, z)`.
- **v2 Payload (`offset 24`)**: `object_count` (`uint32`), `reserved` (`uint32`), followed at `offset 32` by `float32[128]`: `scene[0..92]` = up to 31 objects `(x, y, z)`; `scene[93]` = LFE RMS; `scene[94..124]` = 31 objects RMS; `scene[125..127]` = listener walk `(x, y, z)`.

### 5.3 Extended Metadata Trailer `JOCX` (Version 1, 232 Bytes)

Appended at byte offset `280` (`v1`) or `544` (`v2`) whenever `FLAG_HAS_EXT` is set; legacy receivers reading only the base prefix remain 100% compatible:

| Rel. Offset | Type | Field | Description |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `ext_magic` | `0x58434F4A` (ASCII `"JOCX"`) |
| `4` | `uint16` | `ext_version` | Extension version (`1`) |
| `6` | `uint16` | `ext_size` | Extension byte size (`232`) |
| `8` | `uint64` | `frame_id` | Monotonic rendered scene frame ID |
| `16` | `uint32` | `scene_epoch` | Incremented on every seek / reset discontinuity |
| `20` | `uint32` | `control_seq` | Last `JOCC` control packet `seq` applied by mpv |
| `24` | `int32` | `presentation_id` | Active AC-4 presentation ID (`-1` for E-AC-3 JOC) |
| `28` | `uint32` | `substream_id` | Active substream index |
| `32` | `uint32` | `sequence` | Bitstream frame sequence counter |
| `36` | `uint32` | `source_object_count` | Decoded source object count |
| `40` | `uint32` | `visible_object_count` | Visible object count carried in `scene` |
| `44` | `uint32` | `delay_samples` | Decoder + binaural/QMF algorithmic delay (samples) |
| `48` | `uint32` | `buffered_samples` | Currently queued output PCM frames (samples) |
| `52` | `uint32` | `sample_rate` | Active output sample rate (Hz) |
| `56` | `uint32` | `block_samples` | Samples in the latest rendered audio block |
| `60` | `uint32` | `non_finite_samples` | Cumulative sanitized NaN/Inf sample count |
| `64` | `uint32` | `dropped_or_concealed` | Cumulative concealed/dropped frame count |
| `68` | `uint32` | `head_mode` | Effective head-tracking mode (`0=off`, `1=fixed`, `2=airpods`) |
| `72` | `uint32` | `recenter_seq` | Incremented on each completed manual recenter |
| `76` | `uint32` | `hrtf_sample_rate` | Active HRTF sample rate (Hz, `0` in speaker mode) |
| `80` | `uint32` | `hrtf_taps` | Active HRIR filter tap length |
| `84` | `uint32` | `speaker_count` | Active physical/virtual speaker count (clamped to `16`) |
| `88` | `float32[3]` | `effective_pose` | Applied `(yaw, pitch, roll)` after head-tracking/recentering |
| `100` | `float32[3]` | `requested_pose` | Raw requested `(yaw, pitch, roll)` from latest control input |
| `112` | `float32[3]` | `ref_pose` | Current auto-recenter reference `(ref_yaw, ref_pitch, ref_roll)` |
| `124` | `float32` | `focus` | Applied directional focus (`0.0..1.0`) |
| `128` | `float32` | `height` | Applied height elevation scale (`0.0..3.0`) |
| `132` | `float32` | `gain_db` | Applied master gain (dB) |
| `136` | `float32[16]` | `speaker_rms[16]` | Real post-mix/output per-speaker RMS levels |
| `200` | `char[32]` | `hrtf_name` | Active HRTF file/preset name (UTF-8, NUL-padded) |

---

## 6. Feishin Integration & 3D Spatial Visualizer

This build is designed as the native spatial audio backend for customized **Feishin** desktop builds, forming a complete closed-loop integration across Electron main process, preload IPC, Zustand store, and the interactive 3D soundstage view:

- **Automatic Capability Probing & Resource Discovery (`index.ts`)**:
  - Automatically probes the configured `mpv` binary via `--list-options` to detect E-AC-3 JOC, OpenJOC, multi-channel output, and AC-4 support (`--ad-joc-*`, `--ad-ac4-*`).
  - Scans `hrtf/`, `HRTF/`, and `joc-hrtf/` alongside the `mpv` binary and app resources for `.sofa`, `.jochrtf`, and custom speaker `.json` layouts (including `layout_64ch.json`).
  - Dynamically allocates 3 conflict-free localhost UDP ports (`ctrlPort`, `scenePort`, `ac4CtrlPort`, defaulting to `17650/17651/17652`) so multiple instances never collide.
  - Supports seamless spatial playback for both **music tracks (local & Apple Music HLS proxy)** and **music video (MV) Atmos audio tracks** with clean state restoration.
- **Electron Main-Process UDP↔IPC Bridge (`atmos-udp.ts` / `atmos.ts` / `atmos.store.ts`)**:
  - Broadcasts unified-`seq` `JOCC v1` (E-AC-3) and `JOCC v2` (AC-4, 32-channel gains) packets simultaneously.
  - Parses both legacy and `JOCX`-extended `JOCS v1/v2` telemetry, forwarding unthrottled `RESET` / `sceneEpoch` events immediately to both the main window and optional detached **Atmos Popup Window**.
  - Computes real-time audio-visual pipeline latency from `pts` lead plus exact backend `(delaySamples + bufferedSamples) / sampleRate` instead of fixed estimates.
  - Automatically switches the fullscreen player tab to the **Atmos** view when confirmed spatial audio begins and restores lyrics/comments on non-Atmos tracks.
- **Interactive 3D Soundstage Visualizer & Spatial Console (`full-screen-player-atmos.tsx`)**:
  - **Dual-Mode 3D Stage**: Renders up to **31 real-time spatial objects + LFE** with motion trails in Binaural mode, or full 3D physical speaker cabinets (built-in `2.0`..`22.2` and custom up-to-64ch layouts) driven by **real backend `speaker_rms[16]` levels** in Multi-Channel Speaker mode.
  - **Live Engine, HRTF & Head-Tracking Controls**: Switch `auto` / `legacy` / `openjoc`, binaural vs. multi-channel layouts, virtual binaural arrays (`2.0`..`22.2`), external `.sofa`/`.jochrtf` HRTFs, and head-tracking modes (`fixed` / `airpods` / `off` + `recenter-sec` & instant one-click recenter). Switching head-tracking mode under OpenJOC applies live over UDP without restarting playback.
  - **Backend-Synced AirPods Anchor & Instant Reset**: In `airpods` mode, the 3D `Master` forward badge tracks the backend's actual `refPose[0]` rather than drifting on client-side guesses; on seek or track switch, `RESET` / `sceneEpoch` clears stale orbs, trails, and meters immediately.
  - **HRTF Fallback Readout**: When an external `.sofa` or `.jochrtf` fails validation and falls back to built-in D2, the status header displays `HRTF回退:<name>` on a dedicated second line beneath the latency indicator.
  - **Rich Interactive Exploration**: Supports Orbit & First-Person camera views, pointer-lock mouse look, WASD room walk, configurable Auto-Tour (yaw speed, pitch angle & speed), Focus & Height sliders, per-object/speaker Solo & Mute chips, 3D perspective album cover projection, and first-person cheering lightsticks.

---

## 7. CLI Options Reference

### 7.1 Dolby AC-4 Decoder Options (`--ad-ac4-*`)

| Option | Type / Values | Default | Description |
| :--- | :--- | :---: | :--- |
| `--ad-ac4-output` | `auto` / `speaker` / `binaural` | `auto` | Output mode (`auto` defers to `--ad-ac4-binaural`) |
| `--ad-ac4-engine` | `auto` / `legacy` / `openjoc` | `auto` | Binaural rendering engine (`auto` prefers `openjoc`) |
| `--ad-ac4-binaural` | `yes` / `no` | `no` | Shortcut to enable binaural HRTF when `output=auto` |
| `--ad-ac4-layout` | Preset (`2.0`/`5.1`/`7.1`/`5.1.4`/`7.1.4`/`9.1.4`/`9.1.6`) or **`.json` path** | `5.1` | Target speaker or virtual binaural layout |
| `--ad-ac4-hrtf` | **`.sofa`** / **`.jochrtf`** file path or preset (`D1`/`D2`) | `""` | Custom HRTF source (empty or invalid falls back to built-in HRTF) |
| `--ad-ac4-mode` | `near` / `mid` / `far` | `mid` | Binaural room distance & acoustics profile |
| `--ad-ac4-head-track` | `off` / `fixed` / `airpods` | `fixed` | Head-tracking behavior |
| `--ad-ac4-recenter-sec` | `0.5` .. `30.0` | `4.0` | Auto-recenter time constant in `airpods` mode (seconds) |
| `--ad-ac4-dialogue-enhancement` | `0` .. `12` | `0` | Dialogue enhancement gain in dB (clamped to stream `de_max_gain`) |
| `--ad-ac4-presentation` | `-1` .. `511` | `-1` | AC-4 Presentation ID (`-1` = auto) |
| `--ad-ac4-drc` | `off` / `normal` / `heavy` | `off` | Dynamic range control mode |
| `--ad-ac4-gain-db` | `-60.0` .. `12.0` | `0.0` | Spatial master gain in dB (A-JOC / IMS only; bypassed for non-spatial stereo AC-4) |
| `--ad-ac4-yaw` | `-180.0` .. `180.0` | `0.0` | Fixed horizontal yaw offset in degrees (negative = counter-clockwise soundstage, positive = clockwise) |
| `--ad-ac4-pitch` | `-90.0` .. `90.0` | `0.0` | Fixed pitch offset in degrees (positive = look up, negative = look down) |
| `--ad-ac4-roll` | `-90.0` .. `90.0` | `0.0` | Fixed roll offset in degrees (positive = tilt right ear down) |
| `--ad-ac4-rotate-dps` | `-360.0` .. `360.0` | `0.0` | Continuous 360° orbit rotation speed in deg/s (e.g., `-30` = 12s CCW orbit; `0` = off) |
| `--ad-ac4-int24` | `yes` / `no` | `no` | Enable 24-bit sample quantization |
| `--ad-ac4-ctrl-port` | `0` .. `65535` | `0` | Localhost UDP port to listen for `JOCC v1/v2` + `IMSC v1` packets (`0` = off) |
| `--ad-ac4-scene-port` | `0` .. `65535` | `0` | Localhost UDP port to emit `JOCS v2 + JOCX` scene packets (`0` = off) |
| `--ad-ac4-ims-profile` | `.personalized_headphone` / `.npz` path or empty | `""` | Custom native Table A room profile for AC-4 IMS (empty uses embedded builtin room) |
| `--ad-ac4-ims-mode` | `auto` / `headphones` / `core` | `auto` | AC-4 IMS output mode (`headphones` binaural room vs. `core` stereo) |
| `--ad-ac4-ims-room-mix` | `0.0` .. `2.5` | `1.0` | AC-4 IMS room reverb mix gain |
| `--ad-ac4-ims-direct-mix` | `0.0` .. `2.0` | `1.0` | AC-4 IMS direct path mix gain |
| `--ad-ac4-ims-room-tilt` | `-1.0` .. `1.0` | `0.0` | AC-4 IMS room spectral tilt |
| `--ad-ac4-ims-room-size` | `0.5` .. `2.5` | `1.0` | AC-4 IMS virtual room size scale |
| `--ad-ac4-ims-decay` | `0.25` .. `2.5` | `1.0` | AC-4 IMS reverb decay multiplier |
| `--ad-ac4-ims-hf-damp` | `-1.0` .. `1.0` | `0.0` | AC-4 IMS high-frequency damping offset |
| `--ad-ac4-ims-diffusion` | `-1.0` .. `0.95` | `-1.0` | AC-4 IMS allpass diffusion override (`< 0` keeps native room default) |
| `--ad-ac4-ims-predelay` | `0` .. `63` | `0` | AC-4 IMS pre-delay slots override (`0` keeps native room default) |

> **Note**: The E-AC-3 JOC decoder (`--ad-joc-*`) mirrors the same spatial and rotation option set (including `--ad-joc-yaw`, `--ad-joc-pitch`, `--ad-joc-roll`, and `--ad-joc-rotate-dps`; `--ad-joc-gain-db` applies only to JOC Atmos streams), adding `--ad-joc-output=auto|speaker|binaural|objects16`, `--ad-joc-engine=auto|legacy|openjoc`, and `--ad-joc-layout-file=<path.json>` for custom up-to-64-channel speaker arrays.

### 7.2 AirPods Head-Tracking Companion Options (`airpods-joc-udp`)

| Option | Default | Description |
| :--- | :---: | :--- |
| `--host <ip>` | `127.0.0.1` | Target UDP IP address |
| `--port <port>` | `17650` | Target UDP port (must match mpv `--ctrl-port`) |
| `--hz <5..120>` | `60` | Motion polling & packet send rate (Hz) |
| `--mode <airpods\|fixed>` | None | Head-tracking mode flag sent on startup & reconnect |
| `--invert-yaw` / `--invert-pitch` / `--invert-roll` | Off | Invert respective rotation axes |
| `--debug` | Off | Print live yaw/pitch/roll angles every 0.2s |

---

## 8. Usage Examples

### 1) Binaural Playback with External `.sofa` (AES69) HRTF Files

```bash
# E-AC-3 JOC Atmos with a custom .sofa HRTF
./mpv --no-video \
  --ad-joc-hrtf="/path/to/D2_48K_24bit_256tap_FIR_SOFA.sofa" \
  --ad-joc-mode=mid \
  --audio-channels=stereo \
  "sample_eac3_atmos.m4a"

# Dolby AC-4 with a custom .sofa or .jochrtf + Dialogue Enhancement (+6 dB)
./mpv --no-video \
  --ad-ac4-output=binaural \
  --ad-ac4-hrtf="/path/to/SADIE_KU100.sofa" \
  --ad-ac4-mode=near \
  --ad-ac4-dialogue-enhancement=6 \
  --audio-channels=stereo \
  "movie_ac4.mp4"
```

### 2) Multi-Channel Speaker Output with Custom Speaker `.json` Layouts

```bash
# E-AC-3 JOC with a custom speaker layout JSON
./mpv --ad-joc-layout="/path/to/custom_speakers.json" "sample_eac3_atmos.mkv"

# Dolby AC-4 with a custom speaker layout JSON
./mpv --ad-ac4-output=speaker --ad-ac4-layout="/path/to/custom_speakers.json" "sample_ac4.mp4"

# Standard built-in 7.1.4 or stereo folddown
./mpv --ad-ac4-output=speaker --ad-ac4-layout=7.1.4 "sample_ac4.mp4"
./mpv --ad-ac4-output=speaker --ad-ac4-layout=stereo --audio-channels=stereo "sample_ac4.mp4"
```

### 3) AirPods Head Tracking + 3D Soundstage Telemetry

```bash
# Terminal 1: Start AirPods CoreMotion UDP bridge (macOS 14+)
./airpods-joc-udp --port 17650 --hz 60 --mode airpods --debug

# Terminal 2: Play Dolby AC-4 with binaural HRTF & UDP telemetry
./mpv --no-video \
  --ad-ac4-output=binaural \
  --ad-ac4-mode=mid \
  --ad-ac4-head-track=airpods \
  --ad-ac4-recenter-sec=4.0 \
  --ad-ac4-ctrl-port=17650 \
  --ad-ac4-scene-port=17651 \
  --audio-channels=stereo \
  "sample_atmos.mp4"
```

### 4) Built-in CLI 360° Orbit Rotation, Pitch/Yaw Pose & AC-4 IMS Tuning

```bash
# E-AC-3 JOC with 12s counter-clockwise 360° orbit + 15° upward pitch (no external script)
./mpv --no-video \
  --ad=joc, \
  --ad-joc-output=binaural --ad-joc-engine=legacy \
  --ad-joc-hrtf="/path/to/D2.jochrtf" \
  --ad-joc-head-track=fixed --ad-joc-gain-db=6 \
  --ad-joc-rotate-dps=-30 --ad-joc-pitch=15 \
  "sample_eac3_atmos.m4a"

# Dolby AC-4 A-JOC with fixed -45° yaw + -10° downward pitch
./mpv --no-video \
  --ad-ac4-output=binaural --ad-ac4-head-track=fixed --ad-ac4-gain-db=6 \
  --ad-ac4-yaw=-45 --ad-ac4-pitch=-10 \
  "sample_ac4_ajoc.m4a"

# Dolby AC-4 IMS native Table A room tuning
./mpv --no-video \
  --ad-ac4-output=binaural --ad-ac4-gain-db=6 \
  --ad-ac4-ims-mode=headphones --ad-ac4-ims-room-mix=1.15 --ad-ac4-ims-room-size=1.1 \
  "sample_ac4_ims.m4a"
```

### 5) Persistent `mpv.conf` Configuration

```ini
# E-AC-3 JOC defaults
ad-joc-hrtf=/path/to/my_hrtf.sofa
ad-joc-mode=mid
ad-joc-head-track=airpods
ad-joc-ctrl-port=17650
ad-joc-scene-port=17651

# Dolby AC-4 defaults
ad-ac4-output=binaural
ad-ac4-hrtf=/path/to/my_hrtf.jochrtf
ad-ac4-mode=mid
ad-ac4-head-track=airpods
ad-ac4-recenter-sec=4.0
ad-ac4-ctrl-port=17650
ad-ac4-scene-port=17651
```

---

## 9. Build Instructions

### Prerequisites

- **Rust toolchain** (`rustc` / `cargo`) for building `crates/joc-native`
- **Meson >= 1.3.0** and **Ninja**
- **C11 / C++20 compiler** (Clang / GCC; Windows static builds use MSYS2 `UCRT64` with `mingw-w64-ucrt-x86_64-rust`)
- **AC-4 IMS Built-in Room Asset**: Place `builtin.personalized_headphone` under `crates/joc-native/ac4ims/rosella/`, `crates/joc-native/rosella/`, or `hrtf/` before building `crates/joc-native`; `build.rs` embeds it statically into the binary so release packages do not need to ship a `rosella/` directory
- **Core media libraries**:
  - FFmpeg: `libavcodec >= 60.31.102`, `libavformat >= 60.16.100`, `libavfilter >= 9.12.100`, `libavutil >= 58.29.100`, `libswresample >= 4.12.100`, `libswscale >= 7.5.100`
  - `libplacebo >= 7.360.1`, `libass >= 0.12.2`
- **macOS (optional)**: Xcode Command Line Tools (Swift >= 4.1, macOS SDK >= 10.15; macOS 14.0+ SDK required for `airpods_joc_udp.swift`)

### Step 1: Test & Build the Rust Native Spatial Audio Library (`libjoc_native`)

```bash
cargo test --manifest-path crates/joc-native/Cargo.toml
RUSTFLAGS="-C target-cpu=native" cargo build --release --manifest-path crates/joc-native/Cargo.toml
```

Artifacts are emitted to `crates/joc-native/target/release/` (`libjoc_native.a`/`.dylib` on macOS/Linux, `joc_native.lib` on Windows).

### Step 2: Configure & Build `mpv` / `libmpv` via Meson & Ninja

Pass `-Djoc-core-dir` pointing to the directory containing `libjoc_native`. `meson.build` automatically sets `HAVE_JOC=1` and `HAVE_AC4=1`, compiles `ad_joc.c`, `joc_eac3.c`, and `ad_ac4.c`, and links all required platform libraries (including `synchronization`, `ws2_32`, `userenv`, `ntdll`, `bcrypt`, and static `stdc++` on Windows):

```bash
meson setup build \
  -Dbuildtype=release \
  -Djoc-core-dir="$(pwd)/crates/joc-native/target/release" \
  -Dcplayer=true \
  -Dlibmpv=true

ninja -C build
```

To build a macOS `.app` bundle:

```bash
ninja -C build macos-bundle
```

### Step 3: Build the AirPods Head-Tracking Companion (macOS 14.0+ Only)

```bash
swiftc -O airpods_joc_udp.swift -o airpods-joc-udp
```

---

## 10. Troubleshooting & Notes

- **Verify Active Decoder**: Run with `--msg-level=ad=v` and confirm `ac4_native v6` (`Selected decoder: ac4 - Dolby AC-4 decoder (ac4_native)`) or `joc_native v4` (`ad_joc`) appears in the verbose log.
- **Gain Option Scope**: `--ad-joc-gain-db` and `--ad-ac4-gain-db` only apply to spatial audio streams (E-AC-3 JOC, AC-4 A-JOC, AC-4 IMS). Standard stereo tracks (FLAC, ALAC, AAC, plain AC-3, and non-spatial stereo AC-4) remain completely unaffected.
- **`.sofa` File Compatibility & Fallback**: Use **AES69 `SimpleFreeFieldHRIR`** `.sofa` files sampled at **48 kHz** for best compatibility and ~0.4s fast loading. If an external `.sofa` file is unreadable or unsupported, the renderer automatically falls back to built-in `D2`, sets `HRTF_FALLBACK` in `JOCS`, and Feishin displays the fallback status below the latency readout.
- **Custom Speaker `.json` Validation**: Ensure the speaker channel indices and `chmap` match the physical channel count supported by your OS audio output (Audio MIDI Setup on macOS, Sound Control Panel on Windows WASAPI, or PipeWire channel profile on Linux).
- **Brief Resync After Seeking**: AC-4 bitstreams typically place I-frames roughly every ~24 frames. Seeking directly onto a P-frame triggers error concealment until the next I-frame arrives (< 0.5s), ensuring clean, pop-free audio resumption.
- **UDP Port Conflicts**: If `mpv` logs `ac4 udp bind 127.0.0.1:<port> failed`, ensure no previous player instance or concurrent decoder session is already bound to the same `--ctrl-port`.
- **AirPods Motion Permissions**: Requires macOS 14.0+ with Motion & Fitness permissions granted to the terminal or host application under *System Settings → Privacy & Security*.