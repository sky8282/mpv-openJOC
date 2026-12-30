[English](./README.md) / 简体中文

# mpv-spatial (E-AC-3 JOC & Dolby AC-4 Native Spatial Audio Build)

> 面向 **Dolby Atmos (E-AC-3 JOC)** 与 **Dolby AC-4 (A-JOC / IMS / Immersive)** 的深度定制版 `mpv` / `libmpv`，集成双引擎原生 Rust 空间音频解码与渲染核心（`joc-core` + `OpenJOC` + `oxideav-ac4` + `ac4ims` + `joc-native`），完整支持极速加载 **`.sofa` / `.jochrtf` 双耳 HRTF 渲染**、**原生 Table A AC-4 IMS 耳机渲染**、**全链路响度对齐与软拐点限幅**、**内置 CLI 360° 自动环绕与三轴姿态控制**、**内置与最高 64 声道自定义 `.json` 音箱布局**、**AirPods 原生头部追踪桥接**、统一的扩展二进制 UDP 协议（`JOCC v1/v2` + `IMSC v1` + `JOCS v1/v2` + `JOCX`），以及与 **Feishin** 的全链路深度集成。

## 目录

- [1. 项目简介与核心特性](#1-项目简介与核心特性)
- [2. 系统架构总览](#2-系统架构总览)
- [3. 核心解码与空间渲染引擎详解](#3-核心解码与空间渲染引擎详解)
  - [3.1 E-AC-3 / AC-3 JOC 杜比全景声引擎（ad_joc）](#31-e-ac-3--ac-3-joc-杜比全景声引擎ad_joc)
  - [3.2 Dolby AC-4 原生解码与空间渲染引擎（ad_ac4 + oxideav-ac4）](#32-dolby-ac-4-原生解码与空间渲染引擎ad_ac4--oxideav-ac4)
  - [3.3 双耳 HRTF 与声学房间渲染引擎（支持 .sofa / .jochrtf / 内置 HRTF）](#33-双耳-hrtf-与声学房间渲染引擎支持-sofa--jochrtf--内置-hrtf)
  - [3.4 多声道音箱渲染引擎与自定义音箱 JSON 布局](#34-多声道音箱渲染引擎与自定义音箱-json-布局)
  - [3.5 AirPods 原生头部追踪桥接引擎（airpods_joc_udp.swift）](#35-airpods-原生头部追踪桥接引擎airpods_joc_udpswift)
- [4. 格式与引擎能力对照矩阵](#4-格式与引擎能力对照矩阵)
- [5. 实时 UDP 控制与 3D 声场遥测协议（JOCC / JOCS / JOCX）](#5-实时-udp-控制与-3d-声场遥测协议jocc--jocs--jocx)
- [6. Feishin 深度接入与 3D 空间声场特性](#6-feishin-深度接入与-3d-空间声场特性)
- [7. 命令行参数完整参考](#7-命令行参数完整参考)
- [8. 典型使用示例](#8-典型使用示例)
- [9. 编译与构建指南](#9-编译与构建指南)
- [10. 已知特性与排错建议](#10-已知特性与排错建议)

---

## 1. 项目简介与核心特性

标准版 `mpv`（依赖 FFmpeg）在播放 **Dolby Digital Plus with Dolby Atmos (E-AC-3 JOC)** 时通常只能解码底层 5.1/7.1 声床而丢弃对象空间元数据，且对 **Dolby AC-4** 沉浸式对象音频（A-JOC / Immersive Channel Element）缺乏原生空间渲染能力。

本项目通过 Meson 构建选项 `-Djoc-core-dir=...` 将统一原生库 **`libjoc_native`** 链接进 `mpv` / `libmpv`，一次性打通从**码流解析 → 核心频谱/带宽扩展/参数耦合解码 → 对象级空间重构 → 自定义多声道音箱或 `.sofa`/`.jochrtf` 双耳 HRTF 房间渲染 → 实时头部追踪与 3D 声场可视化**的完整链路：

- **双引擎 E-AC-3 JOC 全景声解码渲染（`ad_joc`，`joc_native v4`）**：同时内置 `legacy`（`joc-core` + FFmpeg 声床，热路径缓冲复用零每帧堆分配）与 `openjoc`（纯 Rust 解码 + `DialnormMode::Analog` + 40 Hz 动态 3DoF HRIR 后台工作线程 + 支持至 `22.2` 与自定义 64 声道 JSON）两套后端，支持 `--ad-joc-engine=auto|legacy|openjoc` 自动或手动切换，两套引擎均支持完整的 `off` / `fixed` / `airpods` 头部追踪与自动回中。
- **原生 Dolby AC-4 全工具链与 IMS 引擎（`ad_ac4` + `oxideav-ac4` + `ac4ims`，`ac4_native v6`）**：纯 Rust 实现 ETSI TS 103 190-1 / -2 标准，原生支持 **A-JOC 对象流（最高 31 路直出空间对象 + LFE、子块等功率插值摇像）**、**AC-4 IMS（Immersive Stereo，严格遵循杜比原生 Table A 房间渲染，编译期静态内嵌 `builtin.personalized_headphone`，无需外部 `rosella` 目录）**、**7.0.4 / 7.1.4 / 9.0.4 / 9.1.4 沉浸式声道元素**、**22.2** 及传统多声道。
- **全链路响度对齐、增益隔离与软限幅保护**：E-AC-3 OpenJOC 启用 `DialnormMode::Analog`，Legacy 双耳路径统一补齐 `+5.6 dB`（`1.9054607`）参考增益，全链路（OpenJOC / Legacy / AC-4 A-JOC / AC-4 IMS）均内置帧级联动软拐点限幅器（`KNEE = 0.88`，`CEIL = 0.985`）；`--ad-joc-gain-db` 与 `--ad-ac4-gain-db` 严格仅作用于空间音频流，普通非空间立体声 AC-4 与纯 E-AC-3 自动跳过增益保持 `0 dB`。
- **内置 CLI 声场旋转与三轴姿态控制**：`ad_joc` 与 `ad_ac4` 均新增 `--yaw`、`--pitch`、`--roll` 固定偏转/抬头低头/歪头参数及 `--rotate-dps` 360° 持续自动环绕参数（正负控制顺/逆时针），无需外挂脚本即可直接叠加使用，且与 UDP 实时控制无缝兼容。
- **极速 `.sofa` 与 `.jochrtf` 双耳 HRTF 引擎**：全面支持 **AES69 `.sofa`** 数据集（KEMAR、KU100、SADIE II、SONICOM、HUTUBS、个人实测扫描），通过单次整块读取 HDF5 `Data.IR` 消除分块重复解压，将 48 kHz `.sofa` 启动耗时从 ~8.6s 优化至 **~0.4s**；外部文件损坏或不兼容时自动安全回退内置 `D2` 并通过遥测上报回退状态。
- **内置预设 + 最高 64 声道自定义音箱 `.json` 布局**：除标准 `2.0` 至 `9.1.6` / `22.2` 布局外，支持通过 `--ad-joc-layout-file` / `--ad-ac4-layout-file` 加载自定义音箱 `.json`，并实时统计逐声道输出 `speaker_rms[16]`。
- **原生 AirPods 头部追踪（macOS 14+）**：附带 `airpods_joc_udp.swift`，通过 Apple `CoreMotion`（`CMHeadphoneMotionManager`）最高 120 Hz 推送姿态，支持 **关闭（Off）**、**固定声场（Fixed）** 与 **基于音频时钟的自适应回中（AirPods）** 模式，并在切歌时持久保留 UDP 头部追踪与 IMS 调参状态。
- **统一扩展 UDP 协议（`JOCC v1/v2` + `IMSC v1` + `JOCS v1/v2` + `JOCX`）**：控制接收与场景发送拆离双 Socket，支持 `seq` 防乱序回退过滤，由 Rust 统一打包场景包（`joc_pack_scene` / `ac4_pack_scene`）；尾部追加 232 字节 `JOCX` v1 扩展元数据，并支持 `IMS`、`NON_SPATIAL` 与 `RESET` 状态通知。
- **Feishin 深度原生集成**：开箱支持能力自动探测、3 端口无冲突动态分配、Electron 主进程 UDP↔IPC 双向桥接、3D 声场实时可视化（最高 31 对象与真实扬声器电平）、无重启切换头部追踪与 AC-4 IMS 房间调参、精准延迟估算、Seek/切歌即时清场、后端同步的 AirPods `Master` 正前方徽章，以及 Apple Music HLS 与 MV 全景声统一播放。
- **跨平台完整构建体系**：继承 `mpv` 全套音频/视频/硬件加速后端（macOS CoreAudio / VideoToolbox / Cocoa / Vulkan / libplacebo；Windows MSYS2 `UCRT64` 静态构建 / WASAPI / D3D11 / SMTC；Linux Debian 12 便携构建 / PipeWire / PulseAudio / ALSA / Wayland / VAAPI / Vulkan），Rust 核心默认启用 `lto = "fat"` 与 `codegen-units = 1`。

---

## 2. 系统架构总览

```mermaid
flowchart TB
    MPV["<b>mpv / libmpv</b><br/>Demuxer (MP4 / MKV / M2TS / HLS ...)"]

    ADJOC["<b>audio/decode/ad_joc.c + joc_eac3.c</b><br/>FFmpeg 声床 / OpenJOC 分帧<br/>收发分离双 Socket + seq 乱序过滤"]
    ADAC4["<b>audio/decode/ad_ac4.c + ac4_native.h</b><br/>AC-4 解码器封装 (ac4_open_v3 / push / pull)<br/>收发分离双 Socket + seq 乱序过滤"]

    MPV -- "E-AC-3 / AC-3 JOC" --> ADJOC
    MPV -- "Dolby AC-4 (syncframe / raw MP4)" --> ADAC4

    subgraph NATIVE["libjoc_native (Rust + C++20 — joc_native v4 / ac4_native v6)"]
        direction TB
        JOC["<b>joc-core + OpenJOC (E-AC-3 JOC)</b><br/>• Legacy (+5.6 dB 对齐 / 零帧分配) 或 OpenJOC (Analog Dialnorm)<br/>• 40 Hz 3DoF HRIR 后台线程 + Legacy/OpenJOC 全支持 AirPods 回中<br/>• 内置 CLI 旋转/俯仰 + 软限幅 (0.88/0.985) + joc_pack_scene"]
        AC4["<b>oxideav-ac4 + ac4ims + ac4.rs (Dolby AC-4)</b><br/>• 16MB 独立栈工作线程 (ac4-decoder) + 自动探测 IMS / A-JOC<br/>• AC-4 IMS 原生 Table A (静态内嵌) + 按需 DirectPair + 5.3ms 淡化<br/>• 最高 31 路对象直出 + 子块等功率摇像 + 普通立体声 AC-4 跳过增益<br/>• 内置 CLI 旋转/俯仰 + 软限幅 (0.88/0.985) + ac4_pack_scene"]

        subgraph RENDER["共享空间渲染后端 (joc-core & OpenJOC & ac4ims)"]
            direction LR
            BIN["<b>双耳 HRTF 与 IMS 渲染器</b><br/>• 极速单次加载 .sofa / .jochrtf / D1 / D2<br/>• AC-4 IMS 严格原生 Table A (32 槽平滑切房)<br/>• Near/Mid/Far + Walk / Focus / Height"]
            SPK["<b>多声道音箱渲染器</b><br/>• 内置 2.0 .. 9.1.6 / 22.2 布局<br/>• 最高 64 声道自定义音箱 .json<br/>• 真实逐声道输出 RMS[16]"]
        end

        JOC --> RENDER
        AC4 --> RENDER
    end

    ADJOC -- "C FFI" --> JOC
    ADAC4 -- "C FFI" --> AC4

    AO["<b>mpv Audio Output</b><br/>CoreAudio / WASAPI / PipeWire / ALSA ..."]
    FEISHIN["<b>Feishin (Electron 主进程 UDP↔IPC 桥)</b><br/>atmos-udp.ts → atmos.store.ts → 3D 声场界面"]
    AIRPODS["<b>airpods_joc_udp.swift</b><br/>macOS 14+ CoreMotion 头部追踪 (60Hz)"]

    RENDER -- "Float32 PCM (可选 int24)" --> AO
    RENDER -- "UDP JOCS v1+JOCX (512B) / v2+JOCX (776B)" --> FEISHIN
    FEISHIN -. "UDP JOCC v1 (116B)" .-> ADJOC
    FEISHIN -. "UDP JOCC v2 (180B) / IMSC v1 (116B)" .-> ADAC4
    AIRPODS -- "UDP JOCC (116B)" --> ADJOC
    AIRPODS -- "UDP JOCC (116B)" --> ADAC4
```

---

## 3. 核心解码与空间渲染引擎详解

### 3.1 E-AC-3 / AC-3 JOC 杜比全景声引擎（`ad_joc`）

对应源码：`audio/decode/ad_joc.c`、`audio/decode/joc_eac3.c`、`crates/joc-core`、`crates/joc-native`

- **码流分帧与同步**：`joc_eac3_audio_frame_bytes()` 在携带缓冲（carry buffer）中实时切分完整的 E-AC-3 音频帧，分离基础声床帧与 JOC（Joint Object Coding）扩展侧信息。
- **双轨协同解码**：
  - **JOC 侧**：`joc_push_eac3()` 与 `joc_flush_pending()` 提取动态对象重构矩阵、去相关参数及 3D 对象轨迹。
  - **声床侧**：当渲染路径需要底层声床 PCM 时（`needs_bed_pcm`），内置 FFmpeg `libavcodec` 上下文将 E-AC-3 声床解码为 6 声道（5.1）或 8 声道（7.1）浮点交错 PCM，并通过 `joc_push_pcm()` 送入 `joc-core` 引擎与 JOC 参数对齐重构。
- **响度、限幅与实时追踪优化**：
  - `OpenJOC` 后端采用 `DialnormMode::Analog` 禁用码流 `dialnorm` 衰减，避免杜比全景声曲目被压低 11–13 dB；HRIR 后台更新节流收紧至 `25 ms / 0.015 rad`（40 Hz），与 AC-4 保持一致。
  - `Legacy` 后端（`joc-core`）双耳路径补齐 `+5.6 dB`（`1.9054607`）参考增益与 `OpenJOC` 齐平，复用内部 `render_buf` / `payload_buf` 消除热路径每帧堆分配，并在 `lib.rs` 中补齐与 `OpenJOC` 一致的 `off` / `fixed` / `airpods` 音频时钟自动回中与一键回中逻辑。
  - 两套后端输出级均内置多声道联动软拐点限幅器（`KNEE = 0.88`，`CEIL = 0.985`）；无 JOC 元数据的普通 E-AC-3 自动回退 FFmpeg 原生 `ad_lavc`，不受 `--ad-joc-gain-db` 影响。
- **输出、内置旋转与封装**：
  - 按 `PULL_BLOCK = 512` 采样点/块从引擎拉取渲染后的 48 kHz 浮点音频（`joc_pull()`）。
  - 支持 EOF 房间尾音精确裁切（按 `frames_in * JOC_FRAME_SAMPLES` 精准对齐总采样数，避免曲目切换拖尾）。
  - 支持内置 CLI 三轴固定偏转（`--ad-joc-yaw/pitch/roll`）与 360° 自动环绕（`--ad-joc-rotate-dps`）、切歌保留 UDP 追踪模式、可选 24-bit 量化（`int24`）、自定义 `.sofa`/`.jochrtf`、自定义音箱 `.json` 以及实时 UDP 控制/3D 场景遥测。

---

### 3.2 Dolby AC-4 原生解码与空间渲染引擎（`ad_ac4` + `oxideav-ac4`）

对应源码：`audio/decode/ad_ac4.c`、`audio/decode/ad_ac4.h`、`audio/decode/ac4_native.h`、`crates/joc-native/src/ac4.rs`、`crates/oxideav-ac4/src/*`

AC-4 引擎采用**独立大栈工作线程**（`ac4-decoder`，16 MB 栈空间）与主播放线程通过通道同步通信，避免复杂多带 QMF/MDCT 滤波器状态在 `mpv` 解码线程上引发栈溢出。

#### (1) 帧封装、TOC 与容错机制（`decoder.rs`）
- **双封装自动识别**：自动识别带 `0xAC40` / `0xAC41` 同步字的流式封装（TS/RTP，且对 `0xAC41` 执行 Annex G.4.2 CRC 校验）以及 ISO BMFF MP4 容器中的裸 `raw_ac4_frame()`。
- **延迟对齐模式**：支持 `Raw`（原始直出）、`Aligned`（按 Table 188 `d_pcm` + 双 QMF 往返延迟对齐）和 `Trimmed`（切除工具链群延迟）三种延迟模式，播放器内默认使用 `Raw` 保证低延迟。
- **序列号检测与错误隐藏**：监测 `sequence_counter` 跳变（源切换/损坏帧），在启用 `concealment` 时自动清空跨帧状态并静音等待下一个 I-Frame（`b_iframe_global`），防止错帧预测产生爆音。
- **Seek 精准恢复**：`ad_ac4_reset()` 调用 `ac4_reset()` 重建解码器实例、复位双耳渲染器并**自动重新注册全部 16 路音源与头部姿态**，同时复位平滑限幅器增益，确保拉动进度条快进后立即恢复正常声音输出。

#### (2) 核心频谱前端与扩展工具链
- **ASF（Advanced Spectral Frontend，`asf_data.rs`）**：
  - 完整支持长帧与短帧分组窗切换（`num_window_groups >= 1`）、11 套频谱哈夫曼码表（含无符号符号位与码表 11 的 escape 扩展解码）、跨组连续 DPCM 比例因子（`HCB_SCALEFAC`），以及逆量化重建 `sign(q) * |q|^(4/3)`。
  - 实现 **§5.1.4 频谱噪声填充（SNF）**，基于每帧 `sequence_counter` 重置的伪随机序列向零能量频带注入平滑噪声基底。
  - MDCT / IMDCT 采用块切换 KBD 窗重叠相加（`BlockOverlap`）。
- **SSF（Speech Spectral Frontend）**：支持人声/语音颗粒（granule）级频谱合成与多块 IMDCT 拼接。
- **A-SPX 高频带宽扩展（`aspx.rs`）**：
  - 完整内置 **Annex A.2 全部 18 套哈夫曼码表**（`ENV_LEVEL/BALANCE` × `15/30 dB` × `F0/DF/DT` + `NOISE_LEVEL/BALANCE` × `F0/DF/DT`）。
  - 支持 `FIXFIX` / `FIXVAR` / `VARFIX` / `VARVAR` 四类时间网格与 `DurationDependent` 频率分辨率推导，并实现**跨帧 `var_bord_left` 继承机制**（P 帧自动继承上一帧同声道 `var_bord_right`），彻底消除变边界帧切换导致的比特流失步与杂音。
  - 实现 TNS 啁啾/协方差高频生成、基于 `aspx_balance` 的联合（和/差平衡）立体声反量化（Pseudocode 84，`PAN_OFFSET = 12`）、谐波正弦音与随机噪声注入、增益限幅器（Pseudocodes 96–101），以及单声道与跨声道几何平均同步压扩（§5.7.5 `CompandingMode`）。
- **A-CPL 参数耦合**：支持 2 声道（`ASPX_ACPL_1/2`）及 5.1/7.1 多声道（`ASPX_ACPL_1/2/3`）QMF 域参数耦合与 SAP 旋转矩阵，自动补偿 LFE 与残差声道的 QMF 群延迟。

#### (3) A-JOC 沉浸式对象音频重构（`ajoc.rs`, `ajoc_data.rs`, `ajoc_substream.rs`）
- **动态与静态下混全覆盖**：
  - **动态下混（`var_channel_element`）**：支持 SIMPLE 与 A-SPX 两种编码形态，支持任意奇偶下混路数（将 `odd_tail` 主声道组与 `pairs` 声道对按标准信号顺序正确映射，消除矩阵反相错位）。
  - **静态 5.0/5.1 下混（`b_static_dmx`）**：支持 SIMPLE 及通过 5_X 管线渲染的 ASPX / ASPX_ACPL_1~3 核心。
- **参数矩阵解码与跨帧自适应**：
  - 64 子带复数 QMF 域处理，支持全部 8 种参数带配置（23 / 15 / 12 / 9 / 7 / 5 / 3 / 1 带，`AJOC_SB_TO_PB`）。
  - 完整实现 Fine（Dry 101 级 ±5.005 / Wet 41 级 ±2.002）与 Coarse（Dry 51 级 / Wet 21 级）量化表及 `DIFF_FREQ` / `DIFF_TIME` 模运算差分解码。
  - **`AjocDiffState` 跨帧自适应转换**：在对象动态切换 `quant_select`（Fine ↔ Coarse）或 `num_bands` 时，自动对历史状态执行子带重映射与量化步长换算，防止 `DIFF_TIME` 阶跃冲顶引发音量骤增。
- **空间重构与去相关**：
  - 依据 §5.7.3.6.2 构建去相关前级预矩阵 `D = |C_wet^T| × C_dry`，通过 §5.7.3.5 循环去相关器组（`D0, D2, D1` 循环分配）生成湿信号。
  - `AjocInterpolator` 实现逐 QMF 时隙线性斜坡插值（支持跨帧多数据点 `dp >= 2` 平滑过渡，修复多步过冲问题）。
- **对话增强（Dialogue Enhancement）**：支持全解码模式（§5.8.2.3 矩阵缩放）与核心解码模式（§5.8.2.4 `H_M · H_A · x + x`）0–12 dB 对话人声增强，自动受码流 `de_max_gain` 钳位。
- **OAMD 动态元数据解析**：实时解出每个对象的 3D 空间坐标（`x: 0..62`, `y: 0..62`, `z: -15..15`，含绝对与差分更新）、活动状态（`active`）及对象增益（dB / `-∞` / 继承）。

#### (4) 沉浸式声道元素（ICE）与 22.2 支持
- 原生支持 **7.0.4 / 7.1.4 / 9.0.4 / 9.1.4**（`SCPL`、`ASPX_SCPL`、`ASPX_ACPL_1/2`、`ASPX_AJCC` 五种编码模式，支持 Full / Core 双解码模式与后置对话增强）以及 **22.2**（24 声道含双 LFE）。

#### (5) Dolby AC-4 IMS 原生 Table A 耳机渲染引擎（`ac4ims` / `ims.rs`）
- **严格遵循杜比原生 Table A**：自动探测 AC-4 IMS 码流并交由 `ac4ims` 解码器渲染；彻底移除外部 Table B 与外挂 `.sofa`/`.jochrtf` 频响覆盖路径，保持直达声完全透明并消除发空/发闷畸变。
- **编译期静态内嵌与外部房间支持**：`build.rs` 在编译期将原生 `builtin.personalized_headphone` 静态内嵌至二进制（若缺失则中断编译防止静默退化），发布包无需携带外部 `rosella/` 目录；运行时仍支持通过 `--ad-ac4-ims-profile` 或 UDP 加载自定义 Table A `.personalized_headphone` / `.npz` 房间文件。
- **低开销按需合成与无缝切换**：
  - 纯双耳（`headphones`）播放时自动关闭后台第二套 64 频带 QMF `DirectPair` 核心立体声合成以节省 CPU；切往 `core` 时自动预热 1 帧并执行 **256 采样点（~5.3 ms）平滑交叉淡化**，彻底消除 `headphones` ↔ `core` 切换爆音。
  - 热切换房间文件或调节 `decay` / `hf-damp` / `room-size` / `predelay` 等原生 FDN 参数时，通过 32 槽线性交叉淡化平滑过渡 `eff_damping_`、`eff_output_` 与延迟线。
  - 通过 UDP 调节的 IMS 房间参数、模式与 profile 在切歌时自动持久保留。

#### (6) 空间渲染、子块平滑摇像、响度隔离与内置旋转（`ac4.rs` / `ad_ac4.c`）
- **31 对象直出与子块插值**：支持最高 **31 路空间对象 + LFE**（`JOCS v2`），按 OAMD 子块执行等功率增益平滑插值，消除快速移动对象在 42 ms 帧边界产生的阶梯感。
- **双双耳后端与响度对齐**：双耳模式支持 `openjoc`（可配虚拟阵列 `5.1`..`9.1.4` + 40 Hz 后台异步 HRIR 线程，参考增益 `1.0`）与 `legacy`（虚拟 `7.1.4`，补齐 `+5.6 dB` 参考增益 `1.9054607`）；多声道模式同步计算真实逐声道输出 `speaker_rms[16]` 写入扩展遥测。
- **普通立体声 AC-4 增益隔离与软限幅保护**：输出级内置软拐点平滑限幅器（`KNEE = 0.88`，`CEIL = 0.985`）与增益斜坡；普通非空间立体声 AC-4（既非 A-JOC 也非 IMS）自动跳过 `--ad-ac4-gain-db`（保持 `0 dB`）且 EOF 不误刷双耳尾音。
- **内置 CLI 旋转与复位通知**：支持 `--ad-ac4-yaw/pitch/roll` 与 `--ad-ac4-rotate-dps`（可与 UDP 控制叠加），Seek/复位时递增 `scene_epoch` 并主动发送带 `RESET` 标志的清空场景包。

---

### 3.3 双耳 HRTF 与声学房间渲染引擎（支持 `.sofa` / `.jochrtf` / 内置 HRTF）

对应源码：`crates/joc-core/src/sofa_binaural.rs`、`crates/joc-core/src/jochrtf.rs`、`crates/joc-native/src/ac4.rs`

双耳渲染核心（`BinauralRenderer`）在混合 QMF 复数子带域完成头部相关冲激响应（HRIR）卷积与虚拟房间早期反射合成，**同时支持三种 HRTF 数据源**：

#### (1) 三种 HRTF 格式与特点对比

| 格式类型 | 扩展名 / 指定方式 | 适用场景与说明 |
| :--- | :--- | :--- |
| **AES69 SOFA 标准文件** | `.sofa` 文件路径 | 通用声学研究与个人实测 HRTF 标准格式（`SimpleFreeFieldHRIR` 规范），支持直接加载 **KEMAR、KU100、SADIE II、HUTUBS、CIPIC、IRCAM Listen、Mesh2HRTF / 个人耳廓扫描** 等公开或自测数据集；加载时自动解析球面/笛卡尔声源坐标、匹配/转换至 48 kHz 混合 QMF 滤波器核 |
| **原生预编译 HRTF 包** | `.jochrtf` 文件路径 | 面向 `joc-core` 优化的紧凑二进制 HRTF 声场格式，已预转换为渲染引擎可直接加载的频域核结构，体积小、启动解析极快 |
| **内置嵌入式 HRTF** | 留空 `""` 或传内置预设名 | 静态编译进 `libjoc_native` 二进制文件内部（`embedded_hrtf`），无需任何外部文件即可开箱启用双耳全景声渲染 |

#### (2) HRTF 极速加载与自动回退机制（`--ad-joc-hrtf` / `--ad-ac4-hrtf`）
1. **外部文件路径优先与 `.sofa` 极速解析**：当参数指向存在的本地 `.sofa` 或 `.jochrtf` 时直接加载。`openjoc-sofa` 对 HDF5 `Data.IR` 实行单次整块读取，避免逐行触发 zlib 重复解压，将 48 kHz `.sofa` 加载耗时从 ~8.6s 压降至 **~0.4s**。
2. **内置预设名称匹配**：支持 `D1` / `KU100`、`D2` / `KEMAR` 及内置编译的 `.jochrtf` 预设名称。
3. **自动安全回退与遥测上报**：若外部 `.sofa` / `.jochrtf` 缺失、损坏或不兼容，`ad_joc` 与 `ad_ac4` 均自动回退至内置 `D2`（标记 `D2 (fallback)`），在 `JOCS` 中置位 `HRTF_FALLBACK` 并在 `JOCX` 扩展区回传实际生效名称与滤波器抽头数。

#### (3) 声学房间与实时交互参数
- **虚拟 7.1.4 声场映射（AC-4 Binaural）**：AC-4 重构对象先经高精度 3D 等功率摇像映射至虚拟 `7.1.4` 空间阵列（LFE 占通道 0，其余 11 个虚拟扬声器分布在地面 7 声道与天空 4 声道），再送入 `BinauralRenderer` 进行 HRTF 卷积与房间反射渲染；E-AC-3 JOC 直接将重建后的 16 路床/对象送入双耳引擎。
- **三档房间距离预设（`--mode`）**：
  - `near`（profile `0`）：近场监听感，直达声占比高，空间紧凑清晰。
  - `mid`（profile `1`，默认）：均衡影院/混音室声场，兼顾包围感与定位精度。
  - `far`（profile `2`）：宽广厅堂感，早期反射更丰富，纵向纵深感更强。
- **实时声学交互控制**：
  - **视线聚焦（`focus` `0.0..1.0`）**：根据听者面朝方向与声源夹角，动态增强正前方声源（最高 `+6 dB`）并衰减背向声源（最低 `-15 dB`）。
  - **高度层缩放（`height` `0.0..3.0`）**：动态拉伸或压缩天空声道/对象的 Z 轴高度感。
  - **房间漫游（`walk` `x, y, z`）**：允许听者在虚拟声学房间内移动位置（自动限制在安全边界内），直达声角度与早期反射随位置实时重算。
  - **16 路独立通道增益（`gains[16]` `0.0..4.0`）**：支持对 LFE 及各对象/声道单独推拉电平或静音独奏。

---

### 3.4 多声道音箱渲染引擎与自定义音箱 JSON 布局

对应源码：`crates/joc-core/src/speaker.rs`、`crates/joc-native/src/ac4.rs`

音箱渲染器基于多层等功率（Equal-Power）摇像算法，将 3D 空间坐标 `(u, v, w)` 实时分配至物理扬声器输出通道，支持**内置标准布局名称**与**外部自定义音箱 `.json` 文件**两种配置方式：

#### (1) 内置标准音箱布局
直接向 `--ad-joc-layout` / `--ad-ac4-layout` 传入标准布局名称即可：
- 平面布局：`mono`、`2.0` / `stereo` / `fl-fr`、`3.0`、`4.0`、`5.0`、`5.1`、`7.0`、`7.1`
- 含天空高度层布局：`5.1.2`、`5.1.4`、`7.1.2`、`7.1.4`、`9.1.4`、`9.1.6` 等
- **自动折叠衰减规则**：
  - 当目标布局不含天空高度层（如 `2.0` / `5.1` / `7.1`）时，自动按空间位置施加平滑折叠衰减（立体声后方/天空层最高 `-4.5 dB`，多声道平面布局天空层 `-3.0 dB`）。
  - 当目标布局含天空高度层时，按 `cos(π/2 · w)` / `sin(π/2 · w)` 在地面层（`floor_rows`）与天空层（`height_rows`）之间做等功率垂直分配。
  - LFE 通道在含独立低音炮布局中直通 LFE 声道；在纯立体声等无 LFE 布局中自动按 `0.25` 系数混合至左右主声道。

#### (2) 自定义音箱布局 `.json` 配置
当物理听音环境存在**非标准扬声器数量（最高支持 64 声道）、非对称摆位、非常规天空/前宽（Lw/Rw）角度、或需要定制输出声道映射（`chmap`）**时，可通过 `--ad-joc-layout-file` / `--ad-ac4-layout-file`（或直接向 `--ad-joc-layout`）指定本地 `.json` 文件路径：

- **核心可配置维度**：
  - **总输出声道数与 mpv 声道映射（`chmap`）**：精确匹配功放 / 声卡 / CoreAudio / WASAPI / PipeWire 的物理声道顺序。
  - **扬声器空间坐标与分层**：支持为每个物理音箱定义名称、输出通道索引、所在层（地面层 / 天空层）以及归一化房间坐标 `(x/u, y/v, z/w)` 或方位角/仰角。
  - **LFE 路由与折叠策略**：可指定 LFE 专属通道索引（或设为无 LFE 触发自动低频混入），并控制立体声/平面折叠衰减行为。

**自定义音箱 `.json` 配置示例（以自定义 5.1.2 非对称客厅布局为例）：**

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

> **说明**：坐标约定与 Dolby Atmos / OAMD 空间网格一致——`x`（左右：`0.0` 最左 → `0.5` 正中 → `1.0` 最右），`y`（前后：`0.0` 正前屏幕墙 → `1.0` 正后墙），`z`（高度：`0.0` 地面听音层 → `1.0` 天花板层）。具体字段名请以仓库中 `crates/joc-core/src/speaker.rs`（或自带示例配置）的 JSON schema 为准。

---

### 3.5 AirPods 原生头部追踪桥接引擎（`airpods_joc_udp.swift`）

对应源码：`airpods_joc_udp.swift`（需要 **macOS 14.0+**）

- **原生传感器采集**：通过 Apple `CoreMotion` 框架的 `CMHeadphoneMotionManager` 直接读取 AirPods（AirPods Pro / AirPods Max / AirPods 3 & 4 等支持空间音频的耳机）的实时 3 轴姿态四元数，相对参考姿态计算 `yaw`、`pitch`、`roll`。
- **低延迟限频推送**：以可配置频率（默认 `60 Hz`，范围 `5–120 Hz`）打包发送标准 116 字节 `JOCC` UDP 控制包至 `127.0.0.1:17650`（端口可自定义），同时支持三轴方向单独反转（`--invert-yaw/pitch/roll`）。
- **三种头部追踪模式**：
  - **`off`（`0`）**：关闭头部旋转，声场锁定正前方。
  - **`fixed`（`1`）**：固定空间参考系，转头时声场保持在现实世界绝对方位。
  - **`airpods`（`2`）**：Apple 风格自适应缓慢回中。当头部保持静止（三轴变化均 `< 0.015 rad`）超过 `0.6s` 后，参考姿态按时间常数 `--recenter-sec`（默认 `4.0s`，可调 `0.5–30.0s`）指数平滑漂移回正前方，自然适应坐姿变化。
- **连接事件与快捷复位**：
  - AirPods 刚连接或重连时自动重置参考姿态并下发 `RECENTER` 标志。
  - 支持在终端输入 `r` / `reset` 立即回中、`q` / `quit` 退出，也支持外部进程发送 `SIGUSR1` 信号触发一键回中（便于集成到 GUI 播放器）。

---

## 4. 格式与引擎能力对照矩阵

| 特性 / 能力 | E-AC-3 / AC-3 JOC (`ad_joc`，`joc_native v4`) | Dolby AC-4 (`ad_ac4` / `oxideav-ac4` / `ac4ims`，`ac4_native v6`) |
| :--- | :--- | :--- |
| **底层解码核心** | 双引擎：`legacy` (`joc-core` + FFmpeg) / `openjoc` | 纯 Rust `oxideav-ac4` + C++20 `ac4ims` + `openjoc` / `legacy` 双耳后端 |
| **容器/封装支持** | MP4 / MKV / M2TS / HLS / EAC3 裸流 | MP4 (`raw_ac4_frame`) / `0xAC40` & `0xAC41` 同步帧 / HLS |
| **空间音频技术** | Joint Object Coding（LFE + 15 路对象） | A-JOC（LFE + 最高 31 对象）、**IMS 原生 Table A**、ICE 7.1.4/9.1.4、22.2、5.1/7.1 |
| **核心频谱工具** | FFmpeg 5.1/7.1 声床 + JOC / OpenJOC (`DialnormMode::Analog`) | ASF (长短块切换 + SNF)、SSF、A-SPX (18 码表+TNS+同步压扩)、A-CPL、IMS FDN |
| **双耳 HRTF / 房间** | 极速 **`.sofa` (AES69)** / **`.jochrtf`** / 内置 D1 & D2 + 自动回退 | A-JOC：`.sofa` / `.jochrtf` / D1 & D2；IMS：静态内嵌原生 Table A + `.personalized_headphone` / `.npz` |
| **响度与动态保护** | OpenJOC `Analog` + Legacy `+5.6 dB` 对齐 + 软限幅 (`0.88/0.985`) | A-JOC/IMS 软限幅 (`0.88/0.985`) + Legacy `+5.6 dB` 对齐；普通立体声 AC-4 跳过 `gain-db` |
| **房间距离预设** | `near` / `mid` / `far` | A-JOC：`near` / `mid` / `far`；IMS：原生 FDN 参数（`room-mix`/`size`/`decay`/`hf-damp`/`tilt`/`predelay`） |
| **音箱输出与自定义** | 内置 `2.0`..`22.2` + **自定义 `.json`（最高 64 声道）** | 内置 `2.0`..`9.1.6` + **自定义 `.json`** + 真实 `speaker_rms[16]` |
| **对话增强 (DE)** | — | 支持（`0–12 dB`，Full 与 Core 模式均支持） |
| **头部追踪与内置旋转** | `off` / `fixed` / `airpods`（双引擎全支持）+ CLI `yaw/pitch/roll/rotate-dps` | `off` / `fixed` / `airpods` + CLI `yaw/pitch/roll/rotate-dps`（A-JOC） |
| **空间交互控制** | Walk / Focus / Height / 16 路增益 / Gain dB | Walk / Focus / Height / 32 路增益 / Gain dB / IMS 实时调参与模式淡化切换 |
| **UDP 协议兼容** | `JOCC v1` (116B) / `JOCS v1 + JOCX` (512B，兼容 280B 前缀) | `JOCC v1/v2` (116B/180B) + `IMSC v1` (116B) / `JOCS v2 + JOCX` (776B，兼容 544B 前缀) |
| **24-bit 量化输出** | 支持 (`--ad-joc-int24`) | 支持 (`--ad-ac4-int24`) |

---

## 5. 实时 UDP 控制与 3D 声场遥测协议（JOCC / JOCS / JOCX）

`ad_joc` 与 `ad_ac4` 统一采用本地环回（`127.0.0.1`）小端序二进制 UDP 协议，并在 C 层实现**控制接收（`bind`）与场景发送（`connect`）双 Socket 分离**；所有场景遥测包均由 Rust 层统一打包（`joc_pack_scene` / `ac4_pack_scene`），在保持旧版基础包头完全兼容的前提下追加带版本的 **`JOCX`** 扩展区。

### 5.1 控制包 `JOCC`（外部 → mpv `--ctrl-port`，116B v1 / 180B v2）

- **序号防乱序回退**：对 `seq != 0` 的非复位包使用有符号回绕差 `(int32_t)(seq - last_seq)` 校验，自动丢弃落在 `(-1024, 0]` 区间的旧包或重复包；带 `FLAG_RESET` 的控制包始终立即生效。

| 偏移 (Bytes) | 类型 | 字段名 | 说明 |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | 固定魔数 `0x43434F4A`（ASCII `"JOCC"`） |
| `4` | `uint32` | `version` | `1`（116 字节，16 路增益）或 `2`（180 字节，AC-4 32 路增益） |
| `8` | `uint32` | `flags` | 控制位掩码（见下表） |
| `12` | `uint32` | `seq` | 单调递增包序号（`0` 不参与乱序过滤） |
| `16` | `float32` | `yaw` | 偏航角（弧度） |
| `20` | `float32` | `pitch` | 俯仰角（弧度） |
| `24` | `float32` | `roll` | 滚转角（弧度） |
| `28` | `float32` | `x` | 房间漫游 X 偏移（米） |
| `32` | `float32` | `y` | 房间漫游 Y 偏移（米） |
| `36` | `float32` | `z` | 房间漫游 Z 偏移（米） |
| `40` | `float32` | `focus` | 视线聚焦强度（`0.0` ~ `1.0`） |
| `44` | `float32` | `height` | 高度层缩放倍率（`0.0` ~ `3.0`，默认 `1.0`） |
| `48` | `float32` | `gain_db` | 总输出增益（`-60.0` ~ `12.0` dB，需置位 `FLAG_GAIN_DB`） |
| `52` | `float32[16]` / `float32[32]` | `gains` | 独立通道线性增益（`0.0` ~ `4.0`，需置位 `FLAG_GAINS`） |

**`flags` 位掩码定义：**

| 位掩码 | 常量名 | 作用 |
| :---: | :--- | :--- |
| `1 << 0` (`0x01`) | `FLAG_GAINS` | 应用数据包中的通道增益数组 |
| `1 << 1` (`0x02`) | `FLAG_GAIN_DB` | 应用数据包中的 `gain_db` 总增益 |
| `1 << 2` (`0x04`) | `FLAG_RESET` | 重置所有姿态/位置/聚焦/高度/增益至默认值并触发回中 |
| `1 << 3` (`0x08`) | `FLAG_AIRPODS` | 切换头部追踪为 `airpods`（自适应缓慢回中）模式 |
| `1 << 4` (`0x10`) | `FLAG_FIXED` | 切换头部追踪为 `fixed`（固定空间参考）模式 |
| `1 << 5` (`0x20`) | `FLAG_RECENTER` | 立即将当前头部姿态设为正前方中心 |
| `1 << 6` (`0x40`) | `FLAG_OFF` | 关闭头部追踪（`off`） |

**AC-4 IMS 专用控制包 `IMSC`（外部 → mpv `--ad-ac4-ctrl-port`，固定 116 字节）：**
- `0..15`：`magic`（`0x43534D49`，ASCII `"IMSC"`）、`version`（`1`）、`flags`（`1<<0` `TUNING`、`1<<1` `MODE`、`1<<2` `PROFILE`、`1<<3` `RESET`）、`seq`。
- `16..47`：8 个 IMS 调音字段（`float32` `room_mix`、`direct_mix`、`room_tilt`、`room_size`、`decay`、`hf_damp`、`diffusion` + `int32` `predelay`）。
- `48..115`：`uint32` `mode`（`1=headphones`、`0=core`，切换时 256 采样点平滑淡化）+ `char[64]` `profile`（原生 Table A `.personalized_headphone` / `.npz` 文件名）。

### 5.2 3D 场景遥测包 `JOCS`（mpv → 外部 `--scene-port`）

| 协议版本 | 基础区长度 | 含 `JOCX` 总长度 | 发送端 | 对象容量 |
| :--- | :---: | :---: | :--- | :--- |
| **`JOCS v1`** | `280` 字节 | `512` 字节 | `ad_joc`（E-AC-3 JOC） | LFE + 15 对象（`scene[64]`） |
| **`JOCS v2`** | `544` 字节 | `776` 字节 | `ad_ac4`（Dolby AC-4） | LFE + 最高 31 对象直出（`scene[128]`） |

**通用包头与基础区布局：**
- `0..23`：`magic`（`0x53434F4A`，`"JOCS"`）、`version`（`1` 或 `2`）、`flags`、`profile`（`0=near` / `1=mid` / `2=far`）、`pts`（`float64`，秒）。
- **`flags` 位掩码**：
  - `1 << 0`（`0x01`）：`BINAURAL` — 双耳 HRTF 模式激活。
  - `1 << 1`（`0x02`）：`CONFIRMED` — 已确认存在真实 JOC / A-JOC 空间元数据。
  - `1 << 2`（`0x04`）：`RESET` — Seek / Flush / 复位时立即下发并递增 `scene_epoch`，通知前端瞬时清场。
  - `1 << 3`（`0x08`）：`HAS_EXT` — 基础区之后紧跟 232 字节 `JOCX` v1 扩展元数据。
  - `1 << 4`（`0x10`）：`HRTF_FALLBACK` — 外部 `.sofa`/`.jochrtf` 加载失败并已自动回退至内置 HRTF。
  - `1 << 5`（`0x20`）：`NON_SPATIAL` — 普通非空间立体声 AC-4 码流（不应用 `--ad-ac4-gain-db`）。
  - `1 << 6`（`0x40`）：`IMS` — Dolby AC-4 IMS 原生 Table A 渲染激活（`scene` 承载 19 频带混响比与直达/房间 RMS）。
- **v1 基础负载（偏移 `24`，`float32[64]`）**：`scene[0..44]` 为 15 对象 `(x, y, z)`；`scene[45]` 为 LFE RMS；`scene[46..60]` 为 15 对象 RMS；`scene[61..63]` 为听者漫游偏移 `(x, y, z)`。
- **v2 基础负载（偏移 `24`）**：`object_count`（`uint32`）、`reserved`（`uint32`），偏移 `32` 起为 `float32[128]`：`scene[0..92]` 为最高 31 对象 `(x, y, z)`；`scene[93]` 为 LFE RMS；`scene[94..124]` 为 31 对象 RMS；`scene[125..127]` 为听者漫游偏移 `(x, y, z)`。

### 5.3 扩展元数据区 `JOCX`（版本 1，固定 232 字节）

当 `FLAG_HAS_EXT` 置位时追加在字节偏移 `280`（`v1`）或 `544`（`v2`）之后，旧版只读取基础区的客户端无需修改即可继续兼容：

| 相对偏移 | 类型 | 字段名 | 说明 |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `ext_magic` | 固定魔数 `0x58434F4A`（ASCII `"JOCX"`） |
| `4` | `uint16` | `ext_version` | 扩展区版本号（`1`） |
| `6` | `uint16` | `ext_size` | 扩展区字节长度（`232`） |
| `8` | `uint64` | `frame_id` | 单调递增的场景帧编号 |
| `16` | `uint32` | `scene_epoch` | 每次 Seek / Reset 递增的场景纪元号 |
| `20` | `uint32` | `control_seq` | mpv 最近实际生效的 `JOCC` 控制包 `seq` |
| `24` | `int32` | `presentation_id` | 当前生效的 AC-4 Presentation ID（E-AC-3 JOC 为 `-1`） |
| `28` | `uint32` | `substream_id` | 当前子流索引 |
| `32` | `uint32` | `sequence` | 码流帧序列号 |
| `36` | `uint32` | `source_object_count` | 解码出的原始对象数 |
| `40` | `uint32` | `visible_object_count` | 场景包中可见对象数 |
| `44` | `uint32` | `delay_samples` | 解码与双耳/QMF 算法总延迟（样本数） |
| `48` | `uint32` | `buffered_samples` | 当前内部缓冲的待输出 PCM 样本数 |
| `52` | `uint32` | `sample_rate` | 当前输出采样率（Hz） |
| `56` | `uint32` | `block_samples` | 本帧渲染块样本数 |
| `60` | `uint32` | `non_finite_samples` | 累计清理的 NaN/Inf 异常样本数 |
| `64` | `uint32` | `dropped_or_concealed` | 累计隐藏/丢弃帧数 |
| `68` | `uint32` | `head_mode` | 实际生效的头部追踪模式（`0=off`、`1=fixed`、`2=airpods`） |
| `72` | `uint32` | `recenter_seq` | 手动回中完成次数序号 |
| `76` | `uint32` | `hrtf_sample_rate` | 生效 HRTF 采样率（Hz，音箱模式为 `0`） |
| `80` | `uint32` | `hrtf_taps` | 生效 HRIR 滤波器抽头长度 |
| `84` | `uint32` | `speaker_count` | 生效扬声器声道数（上限 `16`） |
| `88` | `float32[3]` | `effective_pose` | 经头部追踪与回中计算后的真实生效 `(yaw, pitch, roll)` |
| `100` | `float32[3]` | `requested_pose` | 最近一次收到的原始请求 `(yaw, pitch, roll)` |
| `112` | `float32[3]` | `ref_pose` | 自适应回中当前的参考零点 `(ref_yaw, ref_pitch, ref_roll)` |
| `124` | `float32` | `focus` | 生效视线聚焦强度（`0.0..1.0`） |
| `128` | `float32` | `height` | 生效高度层缩放倍率（`0.0..3.0`） |
| `132` | `float32` | `gain_db` | 生效主增益（dB） |
| `136` | `float32[16]` | `speaker_rms[16]` | 真实混音/输出后的逐扬声器 RMS 电平 |
| `200` | `char[32]` | `hrtf_name` | 实际生效的 HRTF 文件名或预设名（UTF-8，零填充） |

---

## 6. Feishin 深度接入与 3D 空间声场特性

本构建作为魔改版 **Feishin** 桌面客户端的原生空间音频后端，与 Electron 主进程、预加载桥、Zustand 状态库及全屏 3D 声场界面深度协同，形成完整的播放与交互闭环：

- **启动自动探测与零配置资源扫描（`index.ts`）**：
  - 启动前通过 `--list-options` 自动探测 `mpv` 对 E-AC-3 JOC、OpenJOC、多声道输出及 AC-4（`--ad-joc-*`、`--ad-ac4-*`）的支持情况。
  - 自动扫描 `mpv` 同级及资源目录下的 `hrtf/`、`HRTF/`、`joc-hrtf/`，收集 `.sofa`、`.jochrtf` 与自定义音箱 `.json`（含 `layout_64ch.json`）并直接呈现在设置菜单中。
  - 动态探测并分配 3 个无冲突本地回环端口（`ctrlPort`、`scenePort`、`ac4CtrlPort`，默认 `17650/17651/17652`），避免多实例端口占用。
  - 统一接管 **本地/流媒体全景声曲目（含 Apple Music HLS 代理）** 与 **全景声 MV 音轨** 播放，退出 MV 时自动恢复主播放器音量与静音状态。
- **Electron 主进程 UDP↔IPC 双向桥（`atmos-udp.ts` / `atmos.ts` / `atmos.store.ts`）**：
  - 使用统一递增 `seq` 同步向 E-AC-3（`JOCC v1`）与 AC-4（`JOCC v2`，32 通道增益）发送控制指令。
  - 兼容解析纯基础包与带 `JOCX` 扩展区的 `JOCS v1/v2` 遥测，将 `RESET` 与 `sceneEpoch` 变化绕过 33 ms 节流立即广播至主窗口与独立 **Atmos 悬浮弹窗**。
  - 结合 `pts` 播放时间差与后端真实 `(delaySamples + bufferedSamples) / sampleRate` 计算实时管线延迟，取代固定块时长估算。
  - 检测到已确认的 Atmos 空间流时自动切换至全景声标签页，切回普通立体声曲目时自动恢复歌词/评论视图。
- **实时 3D 声场可视化与空间控制台（`full-screen-player-atmos.tsx`）**：
  - **双模式 3D 舞台**：双耳模式下支持实时渲染最高 **31 个动态空间对象光球 + 拖尾 + LFE 声波环**；多声道模式下渲染对应布局的 3D 物理音箱模型（支持内置 `2.0`..`22.2` 与最高 64 声道自定义 `.json`），并直接由后端真实 **`speaker_rms[16]`** 驱动音箱发光与底部电平表。
  - **实时引擎、HRTF 与头部追踪切换**：界面内置引擎（`自动 / Legacy / OpenJOC`）、输出模式（双耳 / 多声道）、虚拟双耳阵列（`2.0`..`22.2`）、`.sofa`/`.jochrtf` 切换以及头部追踪（`固定声场 / AirPods 跟随 / 关闭` + 回正速度 + 一键对齐正面）；在 OpenJOC 下切换头部追踪模式通过 UDP 实时热生效，无需重启播放。
  - **后端同步的 AirPods 正前方徽章与 Seek 即时清场**：AirPods 跟随模式下，3D 场景中的 `Master` 正前方徽章直接跟随 `JOCX` 回传的真实 `refPose[0]` 零点，与听感回正完全一致；拖动进度条或切歌收到 `RESET` / 新 `sceneEpoch` 后瞬间清空旧光球、拖尾与电平残留。
  - **HRTF 回退提示**：当外部 `.sofa`/`.jochrtf` 加载失败自动回退至内置 D2 时，右上角状态栏会在延迟数值的下方换行展示 `HRTF回退:<名称>`。
  - **丰富交互体验**：支持俯瞰 / 第一人称视角、鼠标指针锁定转头、WASD 房间漫步、可调参数自动巡游（水平速度 / 俯仰角度 / 俯仰速度）、视线聚焦与高度拉伸滑块、逐对象/音箱独奏（S）与静音（M）、3D 透视专辑封面贴合及第一人称双手应援棒互动。

---

## 7. 命令行参数完整参考

### 7.1 Dolby AC-4 解码器选项（`--ad-ac4-*`）

| 参数 | 类型 / 可选值 | 默认值 | 说明 |
| :--- | :--- | :---: | :--- |
| `--ad-ac4-output` | `auto` / `speaker` / `binaural` | `auto` | 输出模式；`auto` 时由 `--ad-ac4-binaural` 决定 |
| `--ad-ac4-engine` | `auto` / `legacy` / `openjoc` | `auto` | 双耳渲染引擎（`auto` 优先使用 `openjoc`） |
| `--ad-ac4-binaural` | `yes` / `no` | `no` | 当 `output=auto` 时快捷启用双耳 HRTF 渲染 |
| `--ad-ac4-layout` | 预设名（`2.0`/`5.1`/`7.1`/`5.1.4`/`7.1.4`/`9.1.4`/`9.1.6`）或 **`.json` 路径** | `5.1` | 音箱输出或双耳虚拟阵列布局 |
| `--ad-ac4-hrtf` | **`.sofa`** / **`.jochrtf`** 文件路径或预设名（`D1`/`D2`） | `""` | 双耳 HRTF 数据源，留空或失效时自动回退内置 HRTF |
| `--ad-ac4-mode` | `near` / `mid` / `far` | `mid` | 双耳房间距离与反射档位 |
| `--ad-ac4-head-track` | `off` / `fixed` / `airpods` | `fixed` | 头部追踪模式 |
| `--ad-ac4-recenter-sec` | `0.5` ~ `30.0` | `4.0` | `airpods` 模式下静止后自动回中的平滑时间常数（秒） |
| `--ad-ac4-dialogue-enhancement` | `0` ~ `12` | `0` | 对话增强增益（dB），自动受码流 `de_max_gain` 上限约束 |
| `--ad-ac4-presentation` | `-1` ~ `511` | `-1` | 指定 AC-4 Presentation ID（`-1` 为自动选择） |
| `--ad-ac4-drc` | `off` / `normal` / `heavy` | `off` | 动态范围控制预设 |
| `--ad-ac4-gain-db` | `-60.0` ~ `12.0` | `0.0` | 空间音频主增益（dB，仅作用于 A-JOC / IMS，普通立体声 AC-4 自动跳过） |
| `--ad-ac4-yaw` | `-180.0` ~ `180.0` | `0.0` | 水平固定偏转角（度；负值为声场逆时针偏转，正值为顺时针） |
| `--ad-ac4-pitch` | `-90.0` ~ `90.0` | `0.0` | 俯仰角（度；正值为抬头，负值为低头） |
| `--ad-ac4-roll` | `-90.0` ~ `90.0` | `0.0` | 翻滚角（度；正值为右耳向下歪头，负值为左耳向下） |
| `--ad-ac4-rotate-dps` | `-360.0` ~ `360.0` | `0.0` | 360° 自动环绕角速度（度/秒；如 `-30` 为 12 秒逆时针一圈，`0` 关闭） |
| `--ad-ac4-int24` | `yes` / `no` | `no` | 启用 24-bit 精度量化输出 |
| `--ad-ac4-ctrl-port` | `0` ~ `65535` | `0` | 本地 UDP 控制监听端口（`JOCC v1/v2` + `IMSC v1`，`0` 为关闭） |
| `--ad-ac4-scene-port` | `0` ~ `65535` | `0` | 本地 UDP 3D 场景遥测目标端口（`JOCS v2 + JOCX`，`0` 为关闭） |
| `--ad-ac4-ims-profile` | `.personalized_headphone` / `.npz` 路径或留空 | `""` | AC-4 IMS 原生 Table A 房间文件（留空使用静态内嵌默认房间） |
| `--ad-ac4-ims-mode` | `auto` / `headphones` / `core` | `auto` | AC-4 IMS 渲染模式（`headphones` 为双耳空间房间，`core` 为核心立体声） |
| `--ad-ac4-ims-room-mix` | `0.0` ~ `2.5` | `1.0` | AC-4 IMS 房间混响电平倍率 |
| `--ad-ac4-ims-direct-mix` | `0.0` ~ `2.0` | `1.0` | AC-4 IMS 直达声电平倍率 |
| `--ad-ac4-ims-room-tilt` | `-1.0` ~ `1.0` | `0.0` | AC-4 IMS 房间频响明暗倾斜 |
| `--ad-ac4-ims-room-size` | `0.5` ~ `2.5` | `1.0` | AC-4 IMS 虚拟房间尺寸缩放 |
| `--ad-ac4-ims-decay` | `0.25` ~ `2.5` | `1.0` | AC-4 IMS 混响衰减时间倍率 |
| `--ad-ac4-ims-hf-damp` | `-1.0` ~ `1.0` | `0.0` | AC-4 IMS 高频阻尼调节 |
| `--ad-ac4-ims-diffusion` | `-1.0` ~ `0.95` | `-1.0` | AC-4 IMS 扩散度覆盖（`< 0` 使用原生房间默认值） |
| `--ad-ac4-ims-predelay` | `0` ~ `63` | `0` | AC-4 IMS 预延迟槽数覆盖（`0` 使用原生房间默认值） |

> **提示**：E-AC-3 JOC 解码器（`--ad-joc-*`）提供完全对齐的空间与旋转参数（含 `--ad-joc-yaw`、`--ad-joc-pitch`、`--ad-joc-roll`、`--ad-joc-rotate-dps`；`--ad-joc-gain-db` 仅对含 JOC 元数据的全景声生效），并额外支持 `--ad-joc-output=auto|speaker|binaural|objects16`、`--ad-joc-engine=auto|legacy|openjoc` 以及 `--ad-joc-layout-file=<path.json>`（最高 64 声道自定义音箱阵列）。

### 7.2 AirPods 头部追踪桥接工具选项（`airpods-joc-udp`）

| 参数 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `--host <ip>` | `127.0.0.1` | UDP 目标主机地址 |
| `--port <port>` | `17650` | UDP 目标端口（需与 mpv `--ctrl-port` 一致） |
| `--hz <5..120>` | `60` | 姿态采样与发送频率（Hz） |
| `--mode <airpods\|fixed>` | 未指定 | 启动与重连时自动下发的头部追踪模式标志 |
| `--invert-yaw` / `--invert-pitch` / `--invert-roll` | 关闭 | 反转对应旋转轴方向 |
| `--debug` | 关闭 | 每 0.2s 在终端打印实时角度（yaw / pitch / roll） |

---

## 8. 典型使用示例

### 1) 加载外部 `.sofa`（AES69）HRTF 文件进行双耳渲染

```bash
# E-AC-3 JOC 杜比全景声加载自定义 .sofa 文件
./mpv --no-video \
  --ad-joc-hrtf="/path/to/D2_48K_24bit_256tap_FIR_SOFA.sofa" \
  --ad-joc-mode=mid \
  --audio-channels=stereo \
  "sample_eac3_atmos.m4a"

# Dolby AC-4 加载自定义 .sofa 或 .jochrtf 文件并开启 +6 dB 对话增强
./mpv --no-video \
  --ad-ac4-output=binaural \
  --ad-ac4-hrtf="/path/to/SADIE_KU100.sofa" \
  --ad-ac4-mode=near \
  --ad-ac4-dialogue-enhancement=6 \
  --audio-channels=stereo \
  "movie_ac4.mp4"
```

### 2) 使用自定义音箱布局 `.json` 输出到物理多声道系统

```bash
# E-AC-3 JOC 使用自定义音箱布局 JSON
./mpv --ad-joc-layout="/path/to/custom_speakers.json" "sample_eac3_atmos.mkv"

# Dolby AC-4 使用自定义音箱布局 JSON
./mpv --ad-ac4-output=speaker --ad-ac4-layout="/path/to/custom_speakers.json" "sample_ac4.mp4"

# 使用内置标准 7.1.4 或立体声折叠布局
./mpv --ad-ac4-output=speaker --ad-ac4-layout=7.1.4 "sample_ac4.mp4"
./mpv --ad-ac4-output=speaker --ad-ac4-layout=stereo --audio-channels=stereo "sample_ac4.mp4"
```

### 3) 开启 AirPods 头部追踪与 3D 声场可视化遥测

```bash
# 终端 1：启动 AirPods 头部追踪桥接（macOS 14+）
./airpods-joc-udp --port 17650 --hz 60 --mode airpods --debug

# 终端 2：启动 mpv 播放 AC-4 杜比全景声文件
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

### 4) 内置 CLI 360° 自动环绕与抬头/固定偏转（无需外部脚本）

```bash
# E-AC-3 JOC 声场每 12 秒逆时针环绕一圈 + 抬头 15°
./mpv --no-video \
  --ad=joc, \
  --ad-joc-output=binaural --ad-joc-engine=legacy \
  --ad-joc-hrtf="/path/to/D2.jochrtf" \
  --ad-joc-head-track=fixed --ad-joc-gain-db=6 \
  --ad-joc-rotate-dps=-30 --ad-joc-pitch=15 \
  "sample_eac3_atmos.m4a"

# Dolby AC-4 A-JOC 固定逆时针偏转 45° + 低头 10°
./mpv --no-video \
  --ad-ac4-output=binaural --ad-ac4-head-track=fixed --ad-ac4-gain-db=6 \
  --ad-ac4-yaw=-45 --ad-ac4-pitch=-10 \
  "sample_ac4_ajoc.m4a"

# Dolby AC-4 IMS 原生 Table A 房间微调
./mpv --no-video \
  --ad-ac4-output=binaural --ad-ac4-gain-db=6 \
  --ad-ac4-ims-mode=headphones --ad-ac4-ims-room-mix=1.15 --ad-ac4-ims-room-size=1.1 \
  "sample_ac4_ims.m4a"
```

### 5) 在 `mpv.conf` 中持久化配置

```ini
# E-AC-3 JOC 默认配置
ad-joc-hrtf=/path/to/my_hrtf.sofa
ad-joc-mode=mid
ad-joc-head-track=airpods
ad-joc-ctrl-port=17650
ad-joc-scene-port=17651

# Dolby AC-4 默认配置
ad-ac4-output=binaural
ad-ac4-hrtf=/path/to/my_hrtf.jochrtf
ad-ac4-mode=mid
ad-ac4-head-track=airpods
ad-ac4-recenter-sec=4.0
ad-ac4-ctrl-port=17650
ad-ac4-scene-port=17651
```

---

## 9. 编译与构建指南

### 环境要求

- **Rust 工具链**（`rustc` / `cargo`，用于编译 `crates/joc-native`）
- **Meson >= 1.3.0** 与 **Ninja**
- **C11 / C++20 编译器**（Clang / GCC；Windows 静态构建使用 MSYS2 `UCRT64` 及 `mingw-w64-ucrt-x86_64-rust`）
- **AC-4 IMS 内置房间文件**：编译 `crates/joc-native` 前需存在 `builtin.personalized_headphone`（置于 `crates/joc-native/ac4ims/rosella/`、`crates/joc-native/rosella/` 或 `hrtf/`），`build.rs` 会在编译期强制静态内嵌进二进制，最终发布包无需分发 `rosella/` 目录
- **核心媒体依赖**：
  - FFmpeg：`libavcodec >= 60.31.102`、`libavformat >= 60.16.100`、`libavfilter >= 9.12.100`、`libavutil >= 58.29.100`、`libswresample >= 4.12.100`、`libswscale >= 7.5.100`
  - `libplacebo >= 7.360.1`、`libass >= 0.12.2`
- **macOS 可选**：Xcode Command Line Tools（Swift >= 4.1，macOS SDK >= 10.15；编译 `airpods_joc_udp.swift` 需 macOS 14.0+ SDK）

### 第一步：运行测试并编译 Rust 原生空间音频库 (`libjoc_native`)

```bash
cargo test --manifest-path crates/joc-native/Cargo.toml
RUSTFLAGS="-C target-cpu=native" cargo build --release --manifest-path crates/joc-native/Cargo.toml
```

编译产物位于 `crates/joc-native/target/release/`（macOS/Linux 为 `libjoc_native.a` / `.dylib`，Windows 为 `joc_native.lib`）。

### 第二步：通过 Meson & Ninja 编译 `mpv` / `libmpv`

通过 `-Djoc-core-dir` 指向第一步的产物目录，`meson.build` 将自动启用 `HAVE_JOC=1` 与 `HAVE_AC4=1`，编入 `ad_joc.c`、`joc_eac3.c`、`ad_ac4.c` 并链接 `joc_native`（Windows 平台还会自动链接 `synchronization`、`ws2_32`、`userenv`、`ntdll`、`bcrypt` 及静态 `stdc++`）：

```bash
meson setup build \
  -Dbuildtype=release \
  -Djoc-core-dir="$(pwd)/crates/joc-native/target/release" \
  -Dcplayer=true \
  -Dlibmpv=true

ninja -C build
```

如需构建 macOS `.app` 包：

```bash
ninja -C build macos-bundle
```

### 第三步：编译 AirPods 头部追踪伴侣工具（仅 macOS 14.0+）

```bash
swiftc -O airpods_joc_udp.swift -o airpods-joc-udp
```

---

## 10. 已知特性与排错建议

- **验证解码器是否生效**：运行时附加 `--msg-level=ad=v`，在日志中看到 `ac4_native v6`（`Selected decoder: ac4 - Dolby AC-4 decoder (ac4_native)`）或 `joc_native v4`（`ad_joc`）即表示新版原生空间引擎已接管解码。
- **增益参数作用域**：`--ad-joc-gain-db` 与 `--ad-ac4-gain-db` 仅影响空间音频（E-AC-3 JOC、AC-4 A-JOC、AC-4 IMS），普通立体声音源（FLAC / ALAC / AAC / 普通 AC-3 / 普通非空间立体声 AC-4）均不受这两个参数影响。
- **`.sofa` 文件兼容性与自动回退**：推荐使用符合 **AES69 `SimpleFreeFieldHRIR`** 规范且采样率为 **48 kHz** 的 `.sofa` 文件以获得 ~0.4s 极速加载；若文件损坏、路径不存在或规范不匹配，引擎会自动回退至内置 `D2` 并通过 `JOCS` 上报 `HRTF_FALLBACK`，Feishin 状态栏会在延迟行下方显示回退提示。
- **自定义音箱 `.json` 校验**：确保 JSON 中定义的声道总数与 `chmap` 一致且不超过 `mpv` 音频后端及声卡支持的物理声道上限；Windows WASAPI / macOS CoreAudio 多声道直通时建议在系统音频 MIDI 设置中预先匹配目标声道数。
- **快进 / 拖拽进度条短暂静音**：AC-4 流通常每约 24 帧出现一个 I-Frame；快进落点在 P 帧时，容错机制会等待下一个 I-Frame 同步后恢复，通常延迟不超过 0.5 秒且不会爆音。
- **端口冲突排查**：若 `mpv` 提示 `ac4 udp bind 127.0.0.1:<port> failed`，请检查是否有残留实例或另一解码器正在占用相同 `--ctrl-port`。
- **AirPods 无法读取姿态**：请确认系统版本 ≥ macOS 14.0，且在「系统设置 → 隐私与安全性」中允许终端/应用访问运动与健身传感器权限。
