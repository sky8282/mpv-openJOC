#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Ac4Stream Ac4Stream;

#ifndef JOC_SCENE_META_DEFINED
#define JOC_SCENE_META_DEFINED
typedef struct JocSceneMeta {
    uint64_t frame_id;
    uint32_t scene_epoch;
    uint32_t confirmed;
    int32_t presentation_id;
    uint32_t substream_id;
    uint32_t sequence;
    uint32_t source_object_count;
    uint32_t visible_object_count;
    uint32_t delay_samples;
    uint32_t buffered_samples;
    uint32_t sample_rate;
    uint32_t block_samples;
    uint32_t non_finite_samples;
    uint32_t dropped_or_concealed;
    uint32_t hrtf_fallback;
    uint32_t speaker_count;
} JocSceneMeta;
#endif

typedef struct Ac4SceneInfo {
    uint64_t frame_id;
    uint32_t confirmed;
    int32_t presentation_id;
    uint32_t substream_id;
    uint32_t sequence;
    uint32_t source_object_count;
    uint32_t visible_group_count;
    uint32_t delay_samples;
    uint32_t buffered_samples;
    uint32_t non_finite_samples;
    uint32_t dropped_or_concealed;
} Ac4SceneInfo;

#define AC4_SCENE_FLOATS       64
#define AC4_MAX_CHANNELS       32
#define AC4_MAX_OBJECTS        31
#define AC4_SCENE_V3_FLOATS    128
#define AC4_SCENE_V2_EXT_BYTES 776
#define AC4_MODE_AUTO          0u
#define AC4_MODE_SPEAKER  1u
#define AC4_MODE_BINAURAL 2u

#define AC4_DRC_OFF       0u
#define AC4_DRC_NORMAL    1u
#define AC4_DRC_HEAVY     2u

#define AC4_HEAD_TRACK_OFF     0u
#define AC4_HEAD_TRACK_FIXED   1u
#define AC4_HEAD_TRACK_AIRPODS 2u

#define AC4_ENGINE_AUTO    0u
#define AC4_ENGINE_LEGACY  1u
#define AC4_ENGINE_OPENJOC 2u

#define AC4_SCENE_FLAG_IMS (1u << 6)

Ac4Stream *ac4_open(const uint8_t *extradata,
                    size_t extradata_size,
                    int32_t presentation_id,
                    int32_t dialogue_enhancement_db,
                    uint32_t drc_mode,
                    uint32_t output_mode,
                    const char *layout,
                    double gain_db);

Ac4Stream *ac4_open_v2(const uint8_t *extradata,
                       size_t extradata_size,
                       int32_t presentation_id,
                       int32_t dialogue_enhancement_db,
                       uint32_t drc_mode,
                       uint32_t output_mode,
                       const char *layout,
                       const char *hrtf_path,
                       uint32_t profile,
                       uint32_t head_track_mode,
                       double recenter_sec,
                       double gain_db);

Ac4Stream *ac4_open_v3(const uint8_t *extradata,
                       size_t extradata_size,
                       int32_t presentation_id,
                       int32_t dialogue_enhancement_db,
                       uint32_t drc_mode,
                       uint32_t output_mode,
                       uint32_t engine,
                       const char *layout,
                       const char *hrtf_path,
                       uint32_t profile,
                       uint32_t head_track_mode,
                       double recenter_sec,
                       double gain_db);

void ac4_close(Ac4Stream *stream);
int32_t ac4_reset(Ac4Stream *stream);
int32_t ac4_push(Ac4Stream *stream, const uint8_t *data, size_t len);
int32_t ac4_flush(Ac4Stream *stream);
int32_t ac4_pull(Ac4Stream *stream, float *out, uint32_t max_samples);
int32_t ac4_set_gain(Ac4Stream *stream, double gain_db);
int32_t ac4_set_controls(Ac4Stream *stream,
                         double yaw,
                         double pitch,
                         double roll,
                         double x,
                         double y,
                         double z,
                         double focus,
                         double height,
                         const float *gains);
int32_t ac4_set_controls_v2(Ac4Stream *stream,
                            double yaw,
                            double pitch,
                            double roll,
                            double x,
                            double y,
                            double z,
                            double focus,
                            double height,
                            const float *gains,
                            uint32_t gains_len);
int32_t ac4_set_head_tracking(Ac4Stream *stream,
                              uint32_t mode,
                              double recenter_sec,
                              uint32_t recenter_now);
uint32_t ac4_is_ims(const Ac4Stream *stream);
int32_t ac4_set_ims_profile(Ac4Stream *stream, const char *profile_path);
int32_t ac4_set_ims_mode(Ac4Stream *stream, uint32_t binaural);
int32_t ac4_set_ims_tuning(Ac4Stream *stream,
                           float room_mix,
                           float direct_mix,
                           float room_tilt,
                           float room_size,
                           float decay,
                           float hf_damp,
                           float diffusion,
                           int32_t predelay);
int32_t ac4_scene(Ac4Stream *stream, float *out);
int32_t ac4_scene_v2(Ac4Stream *stream, float *out, Ac4SceneInfo *info);
int32_t ac4_scene_v3(Ac4Stream *stream, float *out, Ac4SceneInfo *info);
int32_t ac4_pack_scene(Ac4Stream *stream,
                       double pts,
                       uint32_t profile,
                       uint32_t binaural,
                       uint32_t control_seq,
                       uint8_t *out_buf,
                       size_t out_cap,
                       JocSceneMeta *out_meta);
int32_t ac4_pack_reset_scene(Ac4Stream *stream,
                             double pts,
                             uint32_t profile,
                             uint32_t binaural,
                             uint32_t control_seq,
                             uint8_t *out_buf,
                             size_t out_cap,
                             JocSceneMeta *out_meta);
int32_t ac4_buffered(Ac4Stream *stream);
uint32_t ac4_sample_rate(Ac4Stream *stream);
uint32_t ac4_output_channels(Ac4Stream *stream);
const char *ac4_chmap_cstr(Ac4Stream *stream);
const char *ac4_last_error_cstr(void);
uint32_t ac4_version(void);

#ifdef __cplusplus
}
#endif