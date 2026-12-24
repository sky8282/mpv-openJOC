# mpv-spatial (E-AC-3 JOC & Dolby AC-4 Native Spatial Audio Build)

> 面向 **Dolby Atmos (E-AC-3 JOC)** 与 **Dolby AC-4 (A-JOC / Immersive)** 的深度定制版 `mpv` / `libmpv`，集成原生 Rust 空间音频解码与渲染核心（`joc-core` + `oxideav-ac4` + `joc-native`），完整支持 **`.sofa` / `.jochrtf` 双耳 HRTF 房间声学渲染**、**内置与自定义 `.json` 多声道音箱布局**、**AirPods 原生头部追踪桥接**，以及统一的二进制 UDP 实时控制与 3D 声场遥测协议。

[中文文档](#中文文档) | [English Documentation](#english-documentation)

---

# 中文文档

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
- [5. 实时 UDP 控制与 3D 声场遥测协议（JOCC / JOCS）](#5-实时-udp-控制与-3d-声场遥测协议jocc--jocs)
- [6. 命令行参数完整参考](#6-命令行参数完整参考)
- [7. 典型使用示例](#7-典型使用示例)
- [8. 编译与构建指南](#8-编译与构建指南)
- [9. 已知特性与排错建议](#9-已知特性与排错建议)

---

## 1. 项目简介与核心特性

标准版 `mpv`（依赖 FFmpeg）在播放 **Dolby Digital Plus with Dolby Atmos (E-AC-3 JOC)** 时通常只能解码底层 5.1/7.1 声床而丢弃对象空间元数据，且对 **Dolby AC-4** 沉浸式对象音频（A-JOC / Immersive Channel Element）缺乏原生空间渲染能力。

本项目通过 Meson 构建选项 `-Djoc-core-dir=...` 将统一原生库 **`libjoc_native`** 链接进 `mpv` / `libmpv`，一次性打通从**码流解析 → 核心频谱/带宽扩展/参数耦合解码 → 对象级空间重构 → 自定义多声道音箱或 `.sofa`/`.jochrtf` 双耳 HRTF 房间渲染 → 实时头部追踪与 3D 声场可视化**的完整链路：

- **原生 E-AC-3 / AC-3 JOC 解码渲染（`ad_joc`）**：结合 FFmpeg 声床解码与 `joc-core`（JustOneCacophony）对象重构核心，完整还原高达 16 路空间声道/对象（LFE + 15 路空间对象）。
- **原生 Dolby AC-4 全工具链解码（`ad_ac4` + `oxideav-ac4`）**：基于纯 Rust 实现 ETSI TS 103 190-1 / TS 103 190-2 标准，原生支持 **A-JOC 对象流**、**7.0.4 / 7.1.4 / 9.0.4 / 9.1.4 沉浸式声道元素**、**22.2** 以及传统 Mono / Stereo / 5.1 / 7.1 声道编码。
- **全面支持 `.sofa` 与 `.jochrtf` 双耳 HRTF 引擎**：原生兼容国际标准 **AES69 `.sofa`（Spatially Oriented Format for Acoustics）** 测量头相关传输函数文件（如 KEMAR、KU100、SADIE II、HUTUBS、个人实测 HRTF）以及轻量预编译 **`.jochrtf`** 文件，同时内置嵌入式 HRTF 数据集做到开箱即用；提供 `near` / `mid` / `far` 三档声学房间距离预设、早期反射建模、视线聚焦（Focus）、高度层缩放（Height）与房间漫游（Walk）。
- **内置预设 + 自定义音箱布局 `.json` 支持**：除标准 `2.0 / 5.1 / 7.1 / 5.1.4 / 7.1.4` 等音箱布局外，支持加载用户自定义音箱布局 `.json` 文件，灵活适配非对称房间摆位、非常规天空/环绕/宽声道阵列与自定义声道映射。
- **原生 AirPods 头部追踪（macOS 14+）**：附带 `airpods_joc_udp.swift`，直接调用 Apple `CoreMotion`（`CMHeadphoneMotionManager`）以最高 120 Hz 频率向 `mpv` 推送头部姿态，支持 **固定声场（Fixed）** 与 **Apple 风格自适应缓慢回中（AirPods）** 模式。
- **统一 UDP 双向接口（`JOCC` / `JOCS`）**：E-AC-3 JOC 与 AC-4 共用完全一致的二进制 UDP 控制包（116 字节）与 3D 场景遥测包（280 字节，含 15 对象实时 3D 坐标与 RMS 电平 + LFE 电平 + 听者位置），可直接驱动外部 3D 声场可视化器与空间混音控制台。
- **跨平台完整构建体系**：继承 `mpv` 全套音频/视频/硬件加速后端（macOS CoreAudio / VideoToolbox / Cocoa / Vulkan / libplacebo；Windows WASAPI / D3D11 / SMTC；Linux PipeWire / PulseAudio / ALSA / Wayland / VAAPI / Vulkan）。

---

## 2. 系统架构总览

```mermaid
flowchart TB
    MPV["<b>mpv / libmpv</b><br/>Demuxer (MP4 / MKV / M2TS / HLS ...)"]

    ADJOC["<b>audio/decode/ad_joc.c + joc_eac3.c</b><br/>FFmpeg 声床解码 + JOC 分帧解析<br/>UDP Hub (JOCC / JOCS)"]
    ADAC4["<b>audio/decode/ad_ac4.c + ac4_native.h</b><br/>AC-4 解码器封装 (ac4_open_v2 / push / pull)<br/>UDP Hub (JOCC / JOCS)"]

    MPV -- "E-AC-3 / AC-3 JOC" --> ADJOC
    MPV -- "Dolby AC-4 (syncframe / raw MP4)" --> ADAC4

    subgraph NATIVE["libjoc_native (Rust)"]
        direction TB
        JOC["<b>joc-core (E-AC-3 JOC)</b><br/>• JOC 参数解析与 16 路对象重构<br/>• 5.1 / 7.1 声床 PCM 融合<br/>• 逐块空间元数据与电平统计"]
        AC4["<b>oxideav-ac4 + ac4.rs (Dolby AC-4)</b><br/>• 16MB 独立栈工作线程 (ac4-decoder)<br/>• ASF / SSF / A-SPX / A-CPL / S-CPL<br/>• A-JOC 64带 QMF 重构 + OAMD 元数据<br/>• 虚拟 7.1.4 投影 + 逐样本平滑限幅"]

        subgraph RENDER["共享空间渲染后端 (joc-core)"]
            direction LR
            BIN["<b>BinauralRenderer (双耳 HRTF)</b><br/>• 支持 .sofa (AES69) / .jochrtf / 内置 HRTF<br/>• 房间声学反射 (near / mid / far)<br/>• 头部姿态旋转 / Walk / Focus / Height"]
            SPK["<b>SpeakerLayout (多声道音箱)</b><br/>• 内置 2.0 / 5.1 / 7.1 / 5.1.4 / 7.1.4<br/>• 支持自定义音箱 .json 布局<br/>• 顶部高度层等功率摇像 + 16路增益"]
        end

        JOC --> RENDER
        AC4 --> RENDER
    end

    ADJOC -- "C FFI" --> JOC
    ADAC4 -- "C FFI" --> AC4

    AO["<b>mpv Audio Output</b><br/>CoreAudio / WASAPI / PipeWire / ALSA ..."]
    VIS["<b>外部 3D 声场可视化器 / 混音控制台</b>"]
    AIRPODS["<b>airpods_joc_udp.swift</b><br/>macOS 14+ CoreMotion 头部追踪 (60Hz)"]

    RENDER -- "Float32 PCM (可选 int24)" --> AO
    RENDER -- "UDP 280B (JOCS)" --> VIS
    VIS -. "UDP 116B (JOCC)" .-> ADJOC
    VIS -. "UDP 116B (JOCC)" .-> ADAC4
    AIRPODS -- "UDP 116B (JOCC)" --> ADJOC
    AIRPODS -- "UDP 116B (JOCC)" --> ADAC4
```

---

## 3. 核心解码与空间渲染引擎详解

### 3.1 E-AC-3 / AC-3 JOC 杜比全景声引擎（`ad_joc`）

对应源码：`audio/decode/ad_joc.c`、`audio/decode/joc_eac3.c`、`crates/joc-core`、`crates/joc-native`

- **码流分帧与同步**：`joc_eac3_audio_frame_bytes()` 在携带缓冲（carry buffer）中实时切分完整的 E-AC-3 音频帧，分离基础声床帧与 JOC（Joint Object Coding）扩展侧信息。
- **双轨协同解码**：
  - **JOC 侧**：`joc_push_eac3()` 与 `joc_flush_pending()` 提取动态对象重构矩阵、去相关参数及 3D 对象轨迹。
  - **声床侧**：当渲染路径需要底层声床 PCM 时（`needs_bed_pcm`），内置 FFmpeg `libavcodec` 上下文将 E-AC-3 声床解码为 6 声道（5.1）或 8 声道（7.1）浮点交错 PCM，并通过 `joc_push_pcm()` 送入 `joc-core` 引擎与 JOC 参数对齐重构。
- **输出与封装**：
  - 按 `PULL_BLOCK = 512` 采样点/块从引擎拉取渲染后的 48 kHz 浮点音频（`joc_pull()`）。
  - 支持 EOF 房间尾音精确裁切（按 `frames_in * JOC_FRAME_SAMPLES` 精准对齐总采样数，避免曲目切换拖尾）。
  - 支持可选 24-bit 量化（`int24`）、自定义 `.sofa`/`.jochrtf`、自定义音箱 `.json` 以及实时 UDP 控制/3D 场景遥测。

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

#### (5) 空间渲染与动态保护（`ac4.rs`）
- **对象平滑摇像**：每帧对所有活动对象执行 256 采样点线性增益斜坡（`prev_gains → target`），消除对象快速移动时的拉链噪声。
- **逐样本平滑峰值限幅器**：在最终输出端内置阈值 `0.98`、平滑释放系数 `0.0005` 的逐样本峰值限幅器，正常动态范围（峰值 ≤ `0.98`）完全透明直通（增益 `1.0`），仅在极端瞬态过载时无感压限防止削波。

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

#### (2) HRTF 加载与回退优先级（`--ad-joc-hrtf` / `--ad-ac4-hrtf`）
1. **外部文件路径优先**：当参数指向一个存在的本地 `.sofa` 或 `.jochrtf` 文件时，按文件格式（SOFA / HDF5 魔数或 `.jochrtf` 头）直接解析并构建 HRTF 声场；
2. **内置预设名称匹配**：若非文件路径而是名称字符串，则从内置嵌入式 HRTF 表中按名称查找；
3. **自动安全回退**：若参数留空或外部文件解析失败，自动回退至默认内置 `.jochrtf`，保证播放不会因 HRTF 路径错误而中断。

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
当物理听音环境存在**非标准扬声器数量、非对称摆位、非常规天空/前宽（Lw/Rw）角度、或需要定制输出声道映射（`chmap`）**时，可将 `--ad-joc-layout` / `--ad-ac4-layout` 指定为一个本地 `.json` 文件路径：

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

| 特性 / 能力 | E-AC-3 / AC-3 JOC (`ad_joc`) | Dolby AC-4 (`ad_ac4` / `oxideav-ac4`) |
| :--- | :--- | :--- |
| **底层解码核心** | `joc-core` (JustOneCacophony) + FFmpeg Bed | 纯 Rust `oxideav-ac4` (TS 103 190-1 / -2) |
| **容器/封装支持** | MP4 / MKV / M2TS / EAC3 裸流 | MP4 (`raw_ac4_frame`) / `0xAC40` & `0xAC41` 同步帧 |
| **空间音频技术** | Joint Object Coding (JOC) 最多 16 路 | A-JOC 动态/静态对象、ICE 7.1.4/9.1.4、22.2、传统多声道 |
| **核心频谱工具** | FFmpeg E-AC-3 5.1/7.1 声床 + JOC 矩阵重构 | ASF (长短块切换 + SNF)、SSF、A-SPX (18 码表+TNS+同步压扩)、A-CPL |
| **双耳 HRTF 支持** | **`.sofa` (AES69)** / **`.jochrtf`** / 内置嵌入式 HRTF | **`.sofa` (AES69)** / **`.jochrtf`** / 内置嵌入式 HRTF（经虚拟 7.1.4 投影） |
| **房间距离预设** | `near` / `mid` / `far` | `near` / `mid` / `far` |
| **音箱输出与自定义** | 内置多声道布局 + **自定义音箱 `.json`** | 内置多声道布局 + **自定义音箱 `.json`** |
| **对话增强 (DE)** | — | 支持（`0–12 dB`，Full 与 Core 模式均支持） |
| **头部追踪** | 支持（`off` / `fixed` / `airpods` + 自动回中） | 支持（`off` / `fixed` / `airpods` + 自动回中） |
| **空间交互控制** | Walk / Focus / Height / 16 路增益 / Gain dB | Walk / Focus / Height / 16 路增益 / Gain dB |
| **UDP 协议兼容** | `JOCC` (116B) / `JOCS` (280B) | 与 `ad_joc` 100% 二进制兼容 |
| **24-bit 量化输出** | 支持 (`--ad-joc-int24`) | 支持 (`--ad-ac4-int24`) |

---

## 5. 实时 UDP 控制与 3D 声场遥测协议（JOCC / JOCS）

`ad_joc` 与 `ad_ac4` 共用完全相同的本地环回（`127.0.0.1`）二进制小端序（Little-Endian）UDP 协议，版本均为 `1`。

### 5.1 控制包 `JOCC`（外部 → mpv `--ctrl-port`，固定 116 字节）

| 偏移 (Bytes) | 类型 | 字段名 | 说明 |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | 固定魔数 `0x43434F4A`（ASCII `"JOCC"`） |
| `4` | `uint32` | `version` | 协议版本号，固定 `1` |
| `8` | `uint32` | `flags` | 控制位掩码（见下表） |
| `12` | `uint32` | `seq` | 递增包序号 |
| `16` | `float32` | `yaw` | 偏航角（弧度） |
| `20` | `float32` | `pitch` | 俯仰角（弧度） |
| `24` | `float32` | `roll` | 滚转角（弧度） |
| `28` | `float32` | `x` | 房间漫游 X 偏移（米） |
| `32` | `float32` | `y` | 房间漫游 Y 偏移（米） |
| `36` | `float32` | `z` | 房间漫游 Z 偏移（米） |
| `40` | `float32` | `focus` | 视线聚焦强度（`0.0` ~ `1.0`） |
| `44` | `float32` | `height` | 高度层缩放倍率（`0.0` ~ `3.0`，默认 `1.0`） |
| `48` | `float32` | `gain_db` | 总输出增益（`-60.0` ~ `12.0` dB，需置位 `FLAG_GAIN_DB`） |
| `52` | `float32[16]` | `gains[16]` | 16 路独立线性增益（`0.0` ~ `4.0`，需置位 `FLAG_GAINS`） |

**`flags` 位掩码定义：**

| 位掩码 | 常量名 | 作用 |
| :---: | :--- | :--- |
| `1 << 0` (`0x01`) | `FLAG_GAINS` | 应用数据包中的 `gains[16]` 通道增益数组 |
| `1 << 1` (`0x02`) | `FLAG_GAIN_DB` | 应用数据包中的 `gain_db` 总增益 |
| `1 << 2` (`0x04`) | `FLAG_RESET` | 重置所有姿态/位置/聚焦/高度/增益至默认值并触发回中 |
| `1 << 3` (`0x08`) | `FLAG_AIRPODS` | 切换头部追踪为 `airpods`（自适应缓慢回中）模式 |
| `1 << 4` (`0x10`) | `FLAG_FIXED` | 切换头部追踪为 `fixed`（固定空间参考）模式 |
| `1 << 5` (`0x20`) | `FLAG_RECENTER` | 立即将当前头部姿态设为正前方中心 |
| `1 << 6` (`0x40`) | `FLAG_OFF` | 关闭头部追踪（`off`） |

### 5.2 3D 场景遥测包 `JOCS`（mpv → 外部 `--scene-port`，固定 280 字节）

| 偏移 (Bytes) | 类型 | 字段名 | 说明 |
| :---: | :--- | :--- | :--- |
| `0` | `uint32` | `magic` | 固定魔数 `0x53434F4A`（ASCII `"JOCS"`） |
| `4` | `uint32` | `version` | 协议版本号，固定 `1` |
| `8` | `uint32` | `flags` | `1<<0`: 双耳模式激活 (`BINAURAL`)；`1<<1`: 流已确认 (`CONFIRMED`) |
| `12` | `uint32` | `profile` | 房间距离档位：`0`=`near`，`1`=`mid`，`2`=`far` |
| `16` | `float64` | `pts` | 当前音频帧时间戳（秒） |
| `24` | `float32[64]` | `scene[64]` | 64 个浮点数组成的实时 3D 声场快照（见下表） |

**`scene[64]` 数组布局：**
- `scene[0 .. 44]`：15 个空间对象的 3D 归一化坐标，第 `i` 个对象（`0 ≤ i < 15`）为 `(x = scene[3i], y = scene[3i+1], z = scene[3i+2])`，范围 `[-1.0, 1.0]`。
- `scene[45]`：LFE 低频通道实时 RMS 能量。
- `scene[46 .. 60]`：对应 15 个空间对象的实时 RMS 能量（`scene[46 + i]`）。
- `scene[61 .. 63]`：当前听者在房间内的漫游偏移坐标 `(walk_x, walk_y, walk_z)`。

---

## 6. 命令行参数完整参考

### 6.1 Dolby AC-4 解码器选项（`--ad-ac4-*`）

| 参数 | 类型 / 可选值 | 默认值 | 说明 |
| :--- | :--- | :---: | :--- |
| `--ad-ac4-output` | `auto` / `speaker` / `binaural` | `auto` | 输出模式；`auto` 时由 `--ad-ac4-binaural` 决定 |
| `--ad-ac4-binaural` | `yes` / `no` | `no` | 当 `output=auto` 时快捷启用双耳 HRTF 渲染 |
| `--ad-ac4-layout` | 预设名（`stereo`/`5.1`/`7.1`/`5.1.4`/`7.1.4`）或 **`.json` 路径** | `5.1` | 音箱输出模式下的目标声道布局，支持自定义音箱 JSON 文件 |
| `--ad-ac4-hrtf` | **`.sofa`** / **`.jochrtf`** 文件路径或内置预设名 | `""` | 双耳 HRTF 数据源，留空自动使用内置嵌入式 HRTF |
| `--ad-ac4-mode` | `near` / `mid` / `far` | `mid` | 双耳房间距离与反射档位 |
| `--ad-ac4-head-track` | `off` / `fixed` / `airpods` | `fixed` | 头部追踪模式 |
| `--ad-ac4-recenter-sec` | `0.5` ~ `30.0` | `4.0` | `airpods` 模式下静止后自动回中的平滑时间常数（秒） |
| `--ad-ac4-dialogue-enhancement` | `0` ~ `12` | `0` | 对话增强增益（dB），自动受码流 `de_max_gain` 上限约束 |
| `--ad-ac4-presentation` | `-1` ~ `511` | `-1` | 指定 AC-4 Presentation ID（`-1` 为自动选择） |
| `--ad-ac4-drc` | `off` / `normal` / `heavy` | `off` | 动态范围控制预设 |
| `--ad-ac4-gain-db` | `-60.0` ~ `12.0` | `0.0` | 输出主增益（dB） |
| `--ad-ac4-int24` | `yes` / `no` | `no` | 启用 24-bit 精度量化输出 |
| `--ad-ac4-ctrl-port` | `0` ~ `65535` | `0` | 本地 UDP 控制监听端口（`JOCC`，`0` 为关闭） |
| `--ad-ac4-scene-port` | `0` ~ `65535` | `0` | 本地 UDP 3D 场景遥测目标端口（`JOCS`，`0` 为关闭） |

> **提示**：E-AC-3 JOC 解码器（`--ad-joc-*`）提供完全对齐的选项命名，包括 `--ad-joc-hrtf`（支持 `.sofa` / `.jochrtf` / 内置预设）、`--ad-joc-layout`（支持内置布局名与自定义音箱 `.json`）、`--ad-joc-mode`、`--ad-joc-head-track`、`--ad-joc-recenter-sec`、`--ad-joc-gain-db`、`--ad-joc-int24`、`--ad-joc-ctrl-port` 与 `--ad-joc-scene-port`。

### 6.2 AirPods 头部追踪桥接工具选项（`airpods-joc-udp`）

| 参数 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `--host <ip>` | `127.0.0.1` | UDP 目标主机地址 |
| `--port <port>` | `17650` | UDP 目标端口（需与 mpv `--ctrl-port` 一致） |
| `--hz <5..120>` | `60` | 姿态采样与发送频率（Hz） |
| `--mode <airpods\|fixed>` | 未指定 | 启动与重连时自动下发的头部追踪模式标志 |
| `--invert-yaw` / `--invert-pitch` / `--invert-roll` | 关闭 | 反转对应旋转轴方向 |
| `--debug` | 关闭 | 每 0.2s 在终端打印实时角度（yaw / pitch / roll） |

---

## 7. 典型使用示例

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

### 4) 在 `mpv.conf` 中持久化配置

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

## 8. 编译与构建指南

### 环境要求

- **Rust 工具链**（`rustc` / `cargo`，用于编译 `crates/joc-native`）
- **Meson >= 1.3.0** 与 **Ninja**
- **C11 / C++20 编译器**（Clang / GCC / MinGW）
- **核心媒体依赖**：
  - FFmpeg：`libavcodec >= 60.31.102`、`libavformat >= 60.16.100`、`libavfilter >= 9.12.100`、`libavutil >= 58.29.100`、`libswresample >= 4.12.100`、`libswscale >= 7.5.100`
  - `libplacebo >= 7.360.1`、`libass >= 0.12.2`
- **macOS 可选**：Xcode Command Line Tools（Swift >= 4.1，macOS SDK >= 10.15；编译 `airpods_joc_udp.swift` 需 macOS 14.0+ SDK）

### 第一步：编译 Rust 原生空间音频库 (`libjoc_native`)

```bash
cargo build --release --manifest-path crates/joc-native/Cargo.toml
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

## 9. 已知特性与排错建议

- **验证解码器是否生效**：运行时附加 `--msg-level=ad=v`，在日志中看到 `Selected decoder: ac4 - Dolby AC-4 decoder (ac4_native)` 或 `ad_joc` 字样即表示原生空间引擎已接管解码。
- **`.sofa` 文件兼容性建议**：推荐使用符合 **AES69 `SimpleFreeFieldHRIR`** 规范且采样率为 **48 kHz** 的 `.sofa` 文件；若文件头损坏、路径不存在或规范不匹配，引擎会自动回退至内置默认 HRTF 并在 verbose 日志中给出提示。
- **自定义音箱 `.json` 校验**：确保 JSON 中定义的声道总数与 `chmap` 一致且不超过 `mpv` 音频后端及声卡支持的物理声道上限；Windows WASAPI / macOS CoreAudio 多声道直通时建议在系统音频 MIDI 设置中预先匹配目标声道数。
- **快进 / 拖拽进度条短暂静音**：AC-4 流通常每约 24 帧出现一个 I-Frame；快进落点在 P 帧时，容错机制会等待下一个 I-Frame 同步后恢复，通常延迟不超过 0.5 秒且不会爆音。
- **端口冲突排查**：若 `mpv` 提示 `ac4 udp bind 127.0.0.1:<port> failed`，请检查是否有残留实例或另一解码器正在占用相同 `--ctrl-port`。
- **AirPods 无法读取姿态**：请确认系统版本 ≥ macOS 14.0，且在「系统设置 → 隐私与安全性」中允许终端/应用访问运动与健身传感器权限。
