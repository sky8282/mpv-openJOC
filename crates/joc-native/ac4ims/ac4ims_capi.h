#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Ac4ImsHandle Ac4ImsHandle;

typedef struct Ac4ImsTuning {
    float room_mix;
    float direct_mix;
    float room_tilt;
    float room_size;
    float decay;
    float hf_damp;
    float diffusion;
    int32_t predelay;
} Ac4ImsTuning;

typedef struct Ac4ImsTelemetry {
    float direct_rms;
    float room_rms;
    float band_ratios[19];
    int32_t active_room;
} Ac4ImsTelemetry;

int32_t ac4ims_probe_packet(const uint8_t* data, size_t len);

void ac4ims_set_reference_room_memory(
    const uint8_t* room_data,
    size_t room_len);

Ac4ImsHandle* ac4ims_create_from_memory(
    const uint8_t* room_data,
    size_t room_len,
    int32_t use_binaural,
    int32_t bands);

Ac4ImsHandle* ac4ims_create_from_file(
    const char* room_path,
    int32_t use_binaural,
    int32_t bands);

void ac4ims_destroy(Ac4ImsHandle* handle);

int32_t ac4ims_reset(Ac4ImsHandle* handle);

int32_t ac4ims_delay_samples(const Ac4ImsHandle* handle);

int32_t ac4ims_set_room_memory(
    Ac4ImsHandle* handle,
    const uint8_t* room_data,
    size_t room_len);

int32_t ac4ims_set_room_file(
    Ac4ImsHandle* handle,
    const char* room_path);

void ac4ims_set_binaural(Ac4ImsHandle* handle, int32_t use_binaural);

void ac4ims_set_tuning(Ac4ImsHandle* handle, const Ac4ImsTuning* tuning);

int32_t ac4ims_set_hrtf_override(
    Ac4ImsHandle* handle,
    const double* room_output_re,
    const double* room_output_im,
    int32_t has_room_output,
    const double* direct_eq);

void ac4ims_clear_hrtf_override(Ac4ImsHandle* handle);

const char* ac4ims_last_error_cstr(void);

int32_t ac4ims_get_telemetry(const Ac4ImsHandle* handle, Ac4ImsTelemetry* out);

int32_t ac4ims_decode_frame(
    Ac4ImsHandle* handle,
    const uint8_t* pkt,
    size_t pkt_len,
    float* out_pcm,
    size_t max_frames);

int32_t ac4ims_drain(
    Ac4ImsHandle* handle,
    float* out_pcm,
    size_t max_frames);

#ifdef __cplusplus
}
#endif