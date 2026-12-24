English / [简体中文](./README-CN.md)

# mpv-spatial (E-AC-3 JOC & Dolby AC-4 Native Spatial Audio Build)

> A deeply customized `mpv` / `libmpv` build engineered for **Dolby Atmos (E-AC-3 JOC)** and **Dolby AC-4 (A-JOC / Immersive)**, powered by a native Rust spatial audio decoding and rendering core (`joc-core` + `oxideav-ac4` + `joc-native`). It features full **`.sofa` / `.jochrtf` binaural HRTF room acoustics**, **built-in and custom `.json` multi-channel speaker layouts**, a **native AirPods head-tracking bridge**, and a unified binary UDP protocol for real-time spatial control and 3D soundstage telemetry.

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
- [5. Real-Time UDP Control & 3D Scene Telemetry Protocol (JOCC / JOCS)](#5-real-time-udp-control--3d-scene-telemetry-protocol-jocc--jocs)
- [6. CLI Options Reference](#6-cli-options-reference)
- [7. Usage Examples](#7-usage-examples)
- [8. Build Instructions](#8-build-instructions)
- [9. Troubleshooting & Notes](#9-troubleshooting--notes)

---

## 1. Overview & Highlights

Upstream `mpv` relies on FFmpeg for Dolby audio playback, which typically discards object-based spatial metadata in **Dolby Digital Plus with Dolby Atmos (E-AC-3 JOC)** and lacks native immersive object rendering for **Dolby AC-4**.

This customized `mpv` / `libmpv` build links a unified native Rust library (**`libjoc_native`**) enabled via `-Djoc-core-dir=...`, delivering an end-to-end spatial audio pipeline from bitstream parsing to **`.sofa` / `.jochrtf` binaural HRTF rendering**, **built-in & custom `.json` speaker array panning**, **real-time head tracking**, and **3D soundstage telemetry**:

- **Native E-AC-3 / AC-3 JOC Atmos Engine (`ad_joc`)**: Pairs FFmpeg 5.1/7.1 bed decoding with the `joc-core` (JustOneCacophony) spatial reconstruction core for up to 16 spatial channels/objects (LFE + 15 objects).
- **Native Dolby AC-4 Engine (`ad_ac4` + `oxideav-ac4`)**: Pure-Rust implementation of ETSI TS 103 190-1 & TS 103 190-2 supporting **A-JOC object audio**, **7.0.4 / 7.1.4 / 9.0.4 / 9.1.4 Immersive Channel Elements**, **22.2**, and traditional Mono / Stereo / 5.1 / 7.1 channel coding.
- **Full `.sofa` & `.jochrtf` Binaural HRTF Engine**: Supports industry-standard **AES69 `.sofa` (Spatially Oriented Format for Acoustics)** HRTF datasets (KEMAR, KU100, SADIE II, HUTUBS, personalized HRIR scans), compact pre-processed **`.jochrtf`** files, and embedded out-of-the-box HRTFs, paired with `near` / `mid` / `far` room distance profiles, early reflections, directional Focus, Height scaling, and Room Walk.
- **Built-in & Custom Speaker Layout `.json` Support**: Supports both standard layouts (`2.0`, `5.1`, `7.1`, `5.1.4`, `7.1.4`, etc.) and user-supplied custom speaker `.json` files for asymmetric rooms, bespoke overhead/wide speaker placements, and tailored channel mappings.
- **Native AirPods Head Tracking (macOS 14+)**: Includes `airpods_joc_udp.swift`, leveraging Apple's `CoreMotion` (`CMHeadphoneMotionManager`) to stream live 3-DOF head orientation at up to 120 Hz with both **Fixed** and **Apple-style Auto-Recentering (AirPods)** modes.
- **Unified Binary UDP Protocol (`JOCC` / `JOCS`)**: Both E-AC-3 JOC and AC-4 share an identical 116-byte control packet and 280-byte 3D scene telemetry packet (15 objects' 3D coordinates + RMS levels + LFE RMS + listener walk offset) for seamless integration with external 3D visualizers and spatial mixers.
- **Full Cross-Platform mpv Stack**: Retains all upstream mpv backends (macOS CoreAudio / VideoToolbox / Cocoa / Vulkan / libplacebo; Windows WASAPI / D3D11 / SMTC; Linux PipeWire / PulseAudio / ALSA / Wayland / VAAPI / Vulkan).

---

## 2. System Architecture

```mermaid
flowchart TB
    MPV["<b>mpv / libmpv</b><br/>Demuxer (MP4 / MKV / M2TS / HLS ...)"]

    ADJOC["<b>audio/decode/ad_joc.c + joc_eac3.c</b><br/>FFmpeg Bed Decoder + JOC Framing<br/>UDP Hub (JOCC / JOCS)"]
    ADAC4["<b>audio/decode/ad_ac4.c + ac4_native.h</b><br/>AC-4 Decoder Wrapper (ac4_open_v2 / push / pull)<br/>UDP Hub (JOCC / JOCS)"]

    MPV -- "E-AC-3 / AC-3 JOC" --> ADJOC
    MPV -- "Dolby AC-4 (syncframe / raw MP4)" --> ADAC4

    subgraph NATIVE["libjoc_native (Rust)"]
        direction TB
        JOC["<b>joc-core (E-AC-3 JOC)</b><br/>• JOC metadata & 16-ch object reconstruction<br/>• 5.1 / 7.1 bed PCM integration<br/>• Per-block spatial telemetry & RMS stats"]
        AC4["<b>oxideav-ac4 + ac4.rs (Dolby AC-4)</b><br/>• Dedicated 16MB stack worker thread (ac4-decoder)<br/>• ASF / SSF / A-SPX / A-CPL / S-CPL toolchains<br/>• A-JOC 64-band QMF recon + OAMD metadata<br/>• Virtual 7.1.4 projection + smooth peak limiter"]

        subgraph RENDER["Shared Spatial Backend (joc-core)"]
            direction LR
            BIN["<b>BinauralRenderer (HRTF)</b><br/>• .sofa (AES69) / .jochrtf / Built-in HRTF<br/>• Room acoustics (near / mid / far)<br/>• Head rotation / Walk / Focus / Height"]
            SPK["<b>SpeakerLayout (Multi-Channel)</b><br/>• Built-in 2.0 / 5.1 / 7.1 / 5.1.4 / 7.1.4<br/>• Custom speaker .json layouts<br/>• Equal-power height panning + 16-ch gains"]
        end

        JOC --> RENDER
        AC4 --> RENDER
    end

    ADJOC -- "C FFI" --> JOC
    ADAC4 -- "C FFI" --> AC4

    AO["<b>mpv Audio Output</b><br/>CoreAudio / WASAPI / PipeWire / ALSA ..."]
    VIS["<b>External 3D Visualizer / Spatial Mixer UI</b>"]
    AIRPODS["<b>airpods_joc_udp.swift</b><br/>macOS 14+ CoreMotion Head Tracking (60Hz)"]

    RENDER -- "Float32 PCM (optional int24)" --> AO
    RENDER -- "UDP 280B (JOCS)" --> VIS
    VIS -. "UDP 116B (JOCC)" .-> ADJOC
    VIS -. "UDP 116B (JOCC)" .-> ADAC4
    AIRPODS -- "UDP 116B (JOCC)" --> ADJOC
    AIRPODS -- "UDP 116B (JOCC)" --> ADAC4
```

---

## 3. Audio Decoding & Spatial Rendering Engines

### 3.1 E-AC-3 / AC-3 JOC Dolby Atmos Engine (`ad_joc`)

Source files: `audio/decode/ad_joc.c`, `audio/decode/joc_eac3.c`, `crates/joc-core`, `crates/joc-native`

- **Framing & Parsing**: `joc_eac3_audio_frame_bytes()` extracts frame-aligned E-AC-3 packets from the incoming byte stream and feeds JOC extension payloads into `joc_push_eac3()` / `joc_flush_pending()`.
- **Hybrid Bed + Object Reconstruction**:
  - Decodes the underlying 6-channel (5.1) or 8-channel (7.1) E-AC-3 bed via FFmpeg `libavcodec` (`push_bed`) into interleaved float PCM and supplies it to `joc_push_pcm()` whenever `needs_bed_pcm` is active.
  - Reconstructs full 3D bed + dynamic object channels (up to 16 channels) inside `joc-core`.
- **Sample-Accurate Playback**:
  - Pulls 48 kHz float PCM in 512-sample blocks (`joc_pull()`).
  - Accurately trims trailing room reverberation at EOF to `frames_in * JOC_FRAME_SAMPLES`.
  - Supports `.sofa` / `.jochrtf` HRTFs, custom speaker `.json` layouts, optional 24-bit quantization (`int24`), and full UDP control/scene telemetry.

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

#### (5) Spatial Rendering & Transient Protection (`ac4.rs`)
- Applies 256-sample linear gain ramping per object (`prev_gains → target`) for artifact-free spatial motion.
- Includes a transparent per-sample smooth peak limiter (`CEIL = 0.98`, release `0.0005`) at the output stage—completely unity-gain for normal material while preventing harsh clipping on extreme transients.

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

#### (2) HRTF Resolution & Fallback Order (`--ad-joc-hrtf` / `--ad-ac4-hrtf`)
1. **External file path**: If the option points to an existing local `.sofa` or `.jochrtf` file, the engine detects and loads it directly.
2. **Embedded preset lookup**: If a preset name is supplied instead of a file path, it resolves against the embedded HRTF registry.
3. **Graceful fallback**: If left empty or if an external file fails to load, the renderer safely falls back to the built-in default HRTF.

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
For **non-standard speaker counts, asymmetric room placements, custom overhead/wide speaker angles, or custom physical output channel maps (`chmap`)**, pass a `.json` file path directly to `--ad-joc-layout` or `--ad-ac4-layout`:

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

| Feature / Capability | E-AC-3 / AC-3 JOC (`ad_joc`) | Dolby AC-4 (`ad_ac4` / `oxideav-ac4`) |
| :--- | :--- | :--- |
| **Core Engine** | `joc-core` (JustOneCacophony) + FFmpeg Bed | Pure-Rust `oxideav-ac4` (ETSI TS 103 190-1 / -2) |
| **Containers / Framing** | MP4 / MKV / M2TS / Raw E-AC-3 | MP4 (`raw_ac4_frame`) / `0xAC40` & `0xAC41` syncframes |
| **Spatial Formats** | Joint Object Coding (up to 16 ch/objects) | A-JOC objects, ICE 7.1.4/9.1.4, 22.2, Mono/Stereo/5.1/7.1 |
| **Spectral / Coding Tools** | FFmpeg 5.1/7.1 Bed + JOC Matrix Recon | ASF (block-switched + SNF), SSF, A-SPX (18 HCBs + TNS + Sync Companding), A-CPL |
| **Binaural HRTF Support** | **`.sofa` (AES69)** / **`.jochrtf`** / Built-in HRTF | **`.sofa` (AES69)** / **`.jochrtf`** / Built-in HRTF (via virtual 7.1.4 stage) |
| **Room Distance Modes** | `near` / `mid` / `far` | `near` / `mid` / `far` |
| **Speaker Output & Custom** | Built-in layouts + **Custom Speaker `.json`** | Built-in layouts + **Custom Speaker `.json`** |
| **Dialogue Enhancement** | — | `0–12 dB` (Full & Core modes) |
| **Head Tracking** | `off` / `fixed` / `airpods` (+ auto-recenter) | `off` / `fixed` / `airpods` (+ auto-recenter) |
| **Spatial Controls** | Walk / Focus / Height / 16-ch Gains / Gain dB | Walk / Focus / Height / 16-ch Gains / Gain dB |
| **UDP Telemetry & Ctrl** | `JOCC` (116B) / `JOCS` (280B) | 100% binary compatible with `ad_joc` |
| **24-bit Quantization** | Yes (`--ad-joc-int24`) | Yes (`--ad-ac4-int24`) |

---

## 5. Real-Time UDP Control & 3D Scene Telemetry Protocol (JOCC / JOCS)

Both `ad_joc` and `ad_ac4` use an identical little-endian binary UDP protocol over `127.0.0.1` (protocol version `1`).

### 5.1 Control Packet `JOCC` (External → mpv `--ctrl-port`, 116 Bytes)

| Offset (Bytes) | Type | Field | Description |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | `0x43434F4A` (ASCII `"JOCC"`) |
| `4` | `uint32` | `version` | Protocol version (`1`) |
| `8` | `uint32` | `flags` | Bitmask flags (see below) |
| `12` | `uint32` | `seq` | Monotonically increasing sequence number |
| `16` | `float32` | `yaw` | Head yaw angle (radians) |
| `20` | `float32` | `pitch` | Head pitch angle (radians) |
| `24` | `float32` | `roll` | Head roll angle (radians) |
| `28` | `float32` | `x` | Listener room walk X offset (meters) |
| `32` | `float32` | `y` | Listener room walk Y offset (meters) |
| `36` | `float32` | `z` | Listener room walk Z offset (meters) |
| `40` | `float32` | `focus` | Directional focus (`0.0` .. `1.0`) |
| `44` | `float32` | `height` | Elevation height scale (`0.0` .. `3.0`, default `1.0`) |
| `48` | `float32` | `gain_db` | Master gain (`-60.0` .. `12.0` dB, requires `FLAG_GAIN_DB`) |
| `52` | `float32[16]` | `gains[16]` | Per-channel linear gains (`0.0` .. `4.0`, requires `FLAG_GAINS`) |

**`flags` Bitmask:**

| Bitmask | Flag Name | Action |
| :---: | :--- | :--- |
| `1 << 0` (`0x01`) | `FLAG_GAINS` | Apply `gains[16]` channel gain multipliers |
| `1 << 1` (`0x02`) | `FLAG_GAIN_DB` | Apply master `gain_db` |
| `1 << 2` (`0x04`) | `FLAG_RESET` | Reset pose, walk, focus, height, and gains to defaults & recenter |
| `1 << 3` (`0x08`) | `FLAG_AIRPODS` | Switch head tracking to `airpods` (adaptive auto-recenter) |
| `1 << 4` (`0x10`) | `FLAG_FIXED` | Switch head tracking to `fixed` (world-locked) |
| `1 << 5` (`0x20`) | `FLAG_RECENTER` | Immediately recenter current head attitude as forward |
| `1 << 6` (`0x40`) | `FLAG_OFF` | Disable head tracking (`off`) |

### 5.2 3D Scene Telemetry Packet `JOCS` (mpv → External `--scene-port`, 280 Bytes)

| Offset (Bytes) | Type | Field | Description |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | `0x53434F4A` (ASCII `"JOCS"`) |
| `4` | `uint32` | `version` | Protocol version (`1`) |
| `8` | `uint32` | `flags` | `1<<0`: Binaural active (`BINAURAL`); `1<<1`: Stream confirmed (`CONFIRMED`) |
| `12` | `uint32` | `profile` | Room profile: `0`=`near`, `1`=`mid`, `2`=`far` |
| `16` | `float64` | `pts` | Current frame presentation timestamp (seconds) |
| `24` | `float32[64]` | `scene[64]` | 64-float real-time 3D soundstage snapshot (see below) |

**`scene[64]` Layout:**
- `scene[0 .. 44]`: 15 spatial objects' normalized 3D coordinates—object `i` (`0 ≤ i < 15`) at `(scene[3i], scene[3i+1], scene[3i+2])` in `[-1.0, 1.0]`.
- `scene[45]`: LFE channel RMS level.
- `scene[46 .. 60]`: Per-object RMS levels (`scene[46 + i]`) for the 15 objects.
- `scene[61 .. 63]`: Listener walk offset `(walk_x, walk_y, walk_z)`.

---

## 6. CLI Options Reference

### 6.1 Dolby AC-4 Decoder Options (`--ad-ac4-*`)

| Option | Type / Values | Default | Description |
| :--- | :--- | :---: | :--- |
| `--ad-ac4-output` | `auto` / `speaker` / `binaural` | `auto` | Output mode (`auto` defers to `--ad-ac4-binaural`) |
| `--ad-ac4-binaural` | `yes` / `no` | `no` | Shortcut to enable binaural HRTF when `output=auto` |
| `--ad-ac4-layout` | Preset (`stereo`/`5.1`/`7.1`/`5.1.4`/`7.1.4`) or **`.json` path** | `5.1` | Target speaker layout in speaker mode; accepts custom speaker JSON files |
| `--ad-ac4-hrtf` | **`.sofa`** / **`.jochrtf`** file path or embedded name | `""` | Custom HRTF source (empty = built-in embedded HRTF) |
| `--ad-ac4-mode` | `near` / `mid` / `far` | `mid` | Binaural room distance & acoustics profile |
| `--ad-ac4-head-track` | `off` / `fixed` / `airpods` | `fixed` | Head-tracking behavior |
| `--ad-ac4-recenter-sec` | `0.5` .. `30.0` | `4.0` | Auto-recenter time constant in `airpods` mode (seconds) |
| `--ad-ac4-dialogue-enhancement` | `0` .. `12` | `0` | Dialogue enhancement gain in dB (clamped to stream `de_max_gain`) |
| `--ad-ac4-presentation` | `-1` .. `511` | `-1` | AC-4 Presentation ID (`-1` = auto) |
| `--ad-ac4-drc` | `off` / `normal` / `heavy` | `off` | Dynamic range control mode |
| `--ad-ac4-gain-db` | `-60.0` .. `12.0` | `0.0` | Master output gain in dB |
| `--ad-ac4-int24` | `yes` / `no` | `no` | Enable 24-bit sample quantization |
| `--ad-ac4-ctrl-port` | `0` .. `65535` | `0` | Localhost UDP port to listen for `JOCC` control packets (`0` = off) |
| `--ad-ac4-scene-port` | `0` .. `65535` | `0` | Localhost UDP port to emit `JOCS` 3D scene packets (`0` = off) |

> **Note**: The E-AC-3 JOC decoder (`--ad-joc-*`) mirrors the exact same option structure: `--ad-joc-hrtf` (supports `.sofa` / `.jochrtf` / embedded presets), `--ad-joc-layout` (supports built-in layouts and custom speaker `.json`), `--ad-joc-mode`, `--ad-joc-head-track`, `--ad-joc-recenter-sec`, `--ad-joc-gain-db`, `--ad-joc-int24`, `--ad-joc-ctrl-port`, and `--ad-joc-scene-port`.

### 6.2 AirPods Head-Tracking Companion Options (`airpods-joc-udp`)

| Option | Default | Description |
| :--- | :---: | :--- |
| `--host <ip>` | `127.0.0.1` | Target UDP IP address |
| `--port <port>` | `17650` | Target UDP port (must match mpv `--ctrl-port`) |
| `--hz <5..120>` | `60` | Motion polling & packet send rate (Hz) |
| `--mode <airpods\|fixed>` | None | Head-tracking mode flag sent on startup & reconnect |
| `--invert-yaw` / `--invert-pitch` / `--invert-roll` | Off | Invert respective rotation axes |
| `--debug` | Off | Print live yaw/pitch/roll angles every 0.2s |

---

## 7. Usage Examples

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

### 4) Persistent `mpv.conf` Configuration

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

## 8. Build Instructions

### Prerequisites

- **Rust toolchain** (`rustc` / `cargo`) for building `crates/joc-native`
- **Meson >= 1.3.0** and **Ninja**
- **C11 / C++20 compiler** (Clang / GCC / MinGW)
- **Core media libraries**:
  - FFmpeg: `libavcodec >= 60.31.102`, `libavformat >= 60.16.100`, `libavfilter >= 9.12.100`, `libavutil >= 58.29.100`, `libswresample >= 4.12.100`, `libswscale >= 7.5.100`
  - `libplacebo >= 7.360.1`, `libass >= 0.12.2`
- **macOS (optional)**: Xcode Command Line Tools (Swift >= 4.1, macOS SDK >= 10.15; macOS 14.0+ SDK required for `airpods_joc_udp.swift`)

### Step 1: Build the Rust Native Spatial Audio Library (`libjoc_native`)

```bash
cargo build --release --manifest-path crates/joc-native/Cargo.toml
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

## 9. Troubleshooting & Notes

- **Verify Active Decoder**: Run with `--msg-level=ad=v` and confirm `Selected decoder: ac4 - Dolby AC-4 decoder (ac4_native)` or `ad_joc` appears in the verbose log.
- **`.sofa` File Compatibility**: Use **AES69 `SimpleFreeFieldHRIR`** `.sofa` files sampled at **48 kHz** for best compatibility. If an external `.sofa` file is unreadable or unsupported, the renderer automatically falls back to the embedded default HRTF.
- **Custom Speaker `.json` Validation**: Ensure the speaker channel indices and `chmap` match the physical channel count supported by your OS audio output (Audio MIDI Setup on macOS, Sound Control Panel on Windows WASAPI, or PipeWire channel profile on Linux).
- **Brief Resync After Seeking**: AC-4 bitstreams typically place I-frames roughly every ~24 frames. Seeking directly onto a P-frame triggers error concealment until the next I-frame arrives (< 0.5s), ensuring clean, pop-free audio resumption.
- **UDP Port Conflicts**: If `mpv` logs `ac4 udp bind 127.0.0.1:<port> failed`, ensure no previous player instance or concurrent decoder session is already bound to the same `--ctrl-port`.
- **AirPods Motion Permissions**: Requires macOS 14.0+ with Motion & Fitness permissions granted to the terminal or host application under *System Settings → Privacy & Security*.