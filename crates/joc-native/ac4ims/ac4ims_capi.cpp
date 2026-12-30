#include "ac4ims_capi.h"
#include "bits.h"
#include <ac4ims/decoder.h>
#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

#include "renderer.h"

struct Ac4ImsHandle {
    std::unique_ptr<ac4ims::Decoder> decoder;
    ac4ims::Tuning tuning{};
    int32_t bands = 64;
    bool has_room = false;
    bool use_binaural = true;
    bool direct_active = false;
    int direct_warmup = 0;
    double binaural_mix = 1.0;
};

namespace {

thread_local std::string g_last_error;

void clear_last_error() {
    g_last_error.clear();
}

void set_last_error(const char* msg) {
    g_last_error = (msg && *msg) ? msg : "unknown ac4ims error";
}

std::filesystem::path make_path(const char* s) {
    if (!s || !*s) return {};
    auto sv = std::string_view(s);
    return std::filesystem::path(
        std::u8string_view(reinterpret_cast<const char8_t*>(sv.data()), sv.size()));
}

ac4ims::Tuning to_cpp_tuning(const Ac4ImsTuning& src) {
    ac4ims::Tuning t;
    t.room_mix = src.room_mix;
    t.direct_mix = src.direct_mix;
    t.room_tilt = src.room_tilt;
    t.room_size = src.room_size;
    t.decay = src.decay;
    t.hf_damp = src.hf_damp;
    t.diffusion = src.diffusion;
    t.predelay = src.predelay;
    return t;
}

int32_t copy_view(Ac4ImsHandle* handle, ac4ims::PcmView view, float* out_pcm, size_t max_frames) {
    if (handle->direct_warmup > 0) {
        --handle->direct_warmup;
        auto src = !view.binaural.empty() ? view.binaural : view.stereo;
        size_t count = std::min(src.size(), max_frames);
        if (out_pcm && count > 0) {
            for (size_t i = 0; i < count; ++i) {
                double l = src[i][0];
                double r = src[i][1];
                out_pcm[2 * i] = std::isfinite(l) ? static_cast<float>(l) : 0.0f;
                out_pcm[2 * i + 1] = std::isfinite(r) ? static_cast<float>(r) : 0.0f;
            }
        }
        return static_cast<int32_t>(count);
    }

    double target = handle->use_binaural ? 1.0 : 0.0;
    bool has_both = !view.binaural.empty() && !view.stereo.empty();
    if (!has_both) {
        handle->binaural_mix = target;
        auto src = (handle->use_binaural && !view.binaural.empty())
            ? view.binaural
            : (!view.stereo.empty() ? view.stereo : view.binaural);
        size_t count = std::min(src.size(), max_frames);
        if (out_pcm && count > 0) {
            for (size_t i = 0; i < count; ++i) {
                double l = src[i][0];
                double r = src[i][1];
                out_pcm[2 * i] = std::isfinite(l) ? static_cast<float>(l) : 0.0f;
                out_pcm[2 * i + 1] = std::isfinite(r) ? static_cast<float>(r) : 0.0f;
            }
        }
        return static_cast<int32_t>(count);
    }

    size_t count = std::min(std::min(view.binaural.size(), view.stereo.size()), max_frames);
    if (std::abs(handle->binaural_mix - target) < 1e-6) {
        handle->binaural_mix = target;
        if (handle->use_binaural && handle->direct_active) {
            handle->decoder->set_direct_enabled(false);
            handle->direct_active = false;
        }
        auto src = handle->use_binaural ? view.binaural : view.stereo;
        if (out_pcm && count > 0) {
            for (size_t i = 0; i < count; ++i) {
                double l = src[i][0];
                double r = src[i][1];
                out_pcm[2 * i] = std::isfinite(l) ? static_cast<float>(l) : 0.0f;
                out_pcm[2 * i + 1] = std::isfinite(r) ? static_cast<float>(r) : 0.0f;
            }
        }
        return static_cast<int32_t>(count);
    }

    constexpr double kFadeStep = 1.0 / 256.0;
    double mix = handle->binaural_mix;
    if (out_pcm && count > 0) {
        for (size_t i = 0; i < count; ++i) {
            if (mix < target) {
                mix = std::min(target, mix + kFadeStep);
            } else if (mix > target) {
                mix = std::max(target, mix - kFadeStep);
            }
            double w = mix * mix * (3.0 - 2.0 * mix);
            double l = view.stereo[i][0] * (1.0 - w) + view.binaural[i][0] * w;
            double r = view.stereo[i][1] * (1.0 - w) + view.binaural[i][1] * w;
            out_pcm[2 * i] = std::isfinite(l) ? static_cast<float>(l) : 0.0f;
            out_pcm[2 * i + 1] = std::isfinite(r) ? static_cast<float>(r) : 0.0f;
        }
    } else {
        double delta = kFadeStep * static_cast<double>(count);
        mix = mix < target ? std::min(target, mix + delta) : std::max(target, mix - delta);
    }
    handle->binaural_mix = mix;
    if (handle->use_binaural && handle->binaural_mix >= 1.0 - 1e-6 && handle->direct_active) {
        handle->decoder->set_direct_enabled(false);
        handle->direct_active = false;
    }
    return static_cast<int32_t>(count);
}

}

extern "C" {

int32_t ac4ims_probe_packet(const uint8_t* data, size_t len) {
    if (!data || len < 8) return 0;
    try {
        ac4ims::detail::Bytes raw(data, len);
        (void)ac4ims::detail::parse_frame(ac4ims::detail::unwrap(raw));
        return 1;
    } catch (...) {
        return 0;
    }
}

void ac4ims_set_reference_room_memory(
    const uint8_t* room_data,
    size_t room_len) {
    (void)room_data;
    (void)room_len;
}

Ac4ImsHandle* ac4ims_create_from_memory(
    const uint8_t* room_data,
    size_t room_len,
    int32_t use_binaural,
    int32_t bands) {
    clear_last_error();
    try {
        auto h = std::make_unique<Ac4ImsHandle>();
        h->bands = (bands >= 1 && bands <= 64) ? bands : 64;
        h->use_binaural = use_binaural != 0;
        h->binaural_mix = h->use_binaural ? 1.0 : 0.0;
        ac4ims::Options opts;
        opts.bands = h->bands;
        if (room_data && room_len > 0) {
            opts.room_data.assign(reinterpret_cast<const char*>(room_data), room_len);
            h->has_room = true;
        }
        auto mode = h->has_room ? ac4ims::Output::paired : ac4ims::Output::single;
        h->decoder = std::make_unique<ac4ims::Decoder>(opts, mode);
        h->direct_active = h->has_room && !h->use_binaural;
        h->decoder->set_direct_enabled(h->direct_active);
        return h.release();
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return nullptr;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return nullptr;
    }
}

Ac4ImsHandle* ac4ims_create_from_file(
    const char* room_path,
    int32_t use_binaural,
    int32_t bands) {
    clear_last_error();
    try {
        auto h = std::make_unique<Ac4ImsHandle>();
        h->bands = (bands >= 1 && bands <= 64) ? bands : 64;
        h->use_binaural = use_binaural != 0;
        h->binaural_mix = h->use_binaural ? 1.0 : 0.0;
        ac4ims::Options opts;
        opts.bands = h->bands;
        auto p = make_path(room_path);
        if (!p.empty()) {
            opts.headphones = std::move(p);
            h->has_room = true;
        }
        auto mode = h->has_room ? ac4ims::Output::paired : ac4ims::Output::single;
        h->decoder = std::make_unique<ac4ims::Decoder>(opts, mode);
        h->direct_active = h->has_room && !h->use_binaural;
        h->decoder->set_direct_enabled(h->direct_active);
        return h.release();
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return nullptr;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return nullptr;
    }
}

void ac4ims_destroy(Ac4ImsHandle* handle) {
    delete handle;
}

int32_t ac4ims_reset(Ac4ImsHandle* handle) {
    if (!handle || !handle->decoder) {
        set_last_error("null ac4ims handle");
        return -1;
    }
    clear_last_error();
    try {
        handle->decoder->reset();
        handle->binaural_mix = handle->use_binaural ? 1.0 : 0.0;
        handle->direct_warmup = 0;
        handle->direct_active = handle->has_room && !handle->use_binaural;
        handle->decoder->set_direct_enabled(handle->direct_active);
        return 0;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

int32_t ac4ims_delay_samples(const Ac4ImsHandle* handle) {
    if (!handle || !handle->decoder) return 0;
    try {
        return static_cast<int32_t>(handle->decoder->delay_samples());
    } catch (...) {
        return 0;
    }
}

int32_t ac4ims_set_room_memory(
    Ac4ImsHandle* handle,
    const uint8_t* room_data,
    size_t room_len) {
    if (!handle || !handle->decoder || !room_data || room_len == 0) {
        set_last_error("invalid ac4ims room memory arguments");
        return -1;
    }
    clear_last_error();
    try {
        std::string_view sv(reinterpret_cast<const char*>(room_data), room_len);
        if (!handle->has_room) {
            ac4ims::Options opts;
            opts.bands = handle->bands;
            opts.room_data.assign(sv.data(), sv.size());
            auto dec = std::make_unique<ac4ims::Decoder>(opts, ac4ims::Output::paired);
            dec->set_tuning(handle->tuning);
            handle->direct_active = !handle->use_binaural;
            handle->direct_warmup = 0;
            dec->set_direct_enabled(handle->direct_active);
            handle->decoder = std::move(dec);
            handle->has_room = true;
        } else {
            handle->decoder->set_room_memory(sv);
        }
        return 0;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

int32_t ac4ims_set_room_file(
    Ac4ImsHandle* handle,
    const char* room_path) {
    if (!handle || !handle->decoder) {
        set_last_error("null ac4ims handle");
        return -1;
    }
    clear_last_error();
    try {
        auto p = make_path(room_path);
        if (p.empty()) {
            set_last_error("empty room profile path");
            return -1;
        }
        if (!handle->has_room) {
            ac4ims::Options opts;
            opts.bands = handle->bands;
            opts.headphones = std::move(p);
            auto dec = std::make_unique<ac4ims::Decoder>(opts, ac4ims::Output::paired);
            dec->set_tuning(handle->tuning);
            handle->direct_active = !handle->use_binaural;
            handle->direct_warmup = 0;
            dec->set_direct_enabled(handle->direct_active);
            handle->decoder = std::move(dec);
            handle->has_room = true;
        } else {
            handle->decoder->set_room_file(p);
        }
        return 0;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

void ac4ims_set_binaural(Ac4ImsHandle* handle, int32_t use_binaural) {
    if (!handle) return;
    bool next = use_binaural != 0;
    if (next == handle->use_binaural) return;
    handle->use_binaural = next;
    if (!handle->decoder || !handle->has_room) return;
    if (!next) {
        if (!handle->direct_active) {
            handle->decoder->set_direct_enabled(true);
            handle->direct_active = true;
            handle->direct_warmup = 1;
        }
    } else {
        handle->direct_warmup = 0;
        if (handle->binaural_mix >= 1.0 - 1e-6 && handle->direct_active) {
            handle->decoder->set_direct_enabled(false);
            handle->direct_active = false;
        }
    }
}

void ac4ims_set_tuning(Ac4ImsHandle* handle, const Ac4ImsTuning* tuning) {
    if (!handle || !handle->decoder || !tuning) return;
    clear_last_error();
    try {
        handle->tuning = to_cpp_tuning(*tuning);
        handle->decoder->set_tuning(handle->tuning);
    } catch (const std::exception& e) {
        set_last_error(e.what());
    } catch (...) {
        set_last_error("unknown ac4ims error");
    }
}

int32_t ac4ims_set_hrtf_override(
    Ac4ImsHandle* handle,
    const double* room_output_re,
    const double* room_output_im,
    int32_t has_room_output,
    const double* direct_eq) {
    (void)room_output_re;
    (void)room_output_im;
    (void)has_room_output;
    (void)direct_eq;
    if (!handle || !handle->decoder) {
        set_last_error("null ac4ims handle");
        return -1;
    }
    clear_last_error();
    try {
        handle->decoder->clear_hrtf_override();
        return 0;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

void ac4ims_clear_hrtf_override(Ac4ImsHandle* handle) {
    if (!handle || !handle->decoder) return;
    clear_last_error();
    try {
        handle->decoder->clear_hrtf_override();
    } catch (...) {
    }
}

const char* ac4ims_last_error_cstr(void) {
    return g_last_error.c_str();
}

int32_t ac4ims_get_telemetry(const Ac4ImsHandle* handle, Ac4ImsTelemetry* out) {
    if (!handle || !handle->decoder || !out) {
        set_last_error("null ac4ims handle or telemetry buffer");
        return -1;
    }
    try {
        auto t = handle->decoder->telemetry();
        out->direct_rms = t.direct_rms;
        out->room_rms = t.room_rms;
        std::copy_n(t.band_ratios, 19, out->band_ratios);
        out->active_room = t.active_room;
        return 0;
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

int32_t ac4ims_decode_frame(
    Ac4ImsHandle* handle,
    const uint8_t* pkt,
    size_t pkt_len,
    float* out_pcm,
    size_t max_frames) {
    if (!handle || !handle->decoder || !pkt || pkt_len == 0) {
        set_last_error("invalid ac4ims decode arguments");
        return -1;
    }
    clear_last_error();
    try {
        auto view = handle->decoder->decode_view({pkt, pkt_len});
        return copy_view(handle, view, out_pcm, max_frames);
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

int32_t ac4ims_drain(
    Ac4ImsHandle* handle,
    float* out_pcm,
    size_t max_frames) {
    if (!handle || !handle->decoder) {
        set_last_error("null ac4ims handle");
        return -1;
    }
    clear_last_error();
    try {
        auto view = handle->decoder->drain_view();
        return copy_view(handle, view, out_pcm, max_frames);
    } catch (const std::exception& e) {
        set_last_error(e.what());
        return -1;
    } catch (...) {
        set_last_error("unknown ac4ims error");
        return -1;
    }
}

}