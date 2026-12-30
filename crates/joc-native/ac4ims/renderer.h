#pragma once
#include "dsp.h"
#include <string_view>

namespace ac4ims::detail {

struct Room {
    int predelay = 7;
    double allpass[3]{0.75, 0.75, 0.75};
    Slot damping[4]{};
    Slot output[2][4]{};
    bool has_table_b = false;
    double table_b_mag[2][77]{};
    Slot table_b_room_output[2][4]{};
};

struct ImsTuning {
    float room_mix = 1.0f;
    float direct_mix = 1.0f;
    float room_tilt = 0.0f;
    float room_size = 1.0f;
    float decay = 1.0f;
    float hf_damp = 0.0f;
    float diffusion = -1.0f;
    int predelay = 0;
};

struct ImsHrtfOverride {
    bool active = false;
    bool has_room_output = false;
    Slot room_output[2][4]{};
    double direct_eq[2][77]{};
};

struct ImsTelemetry {
    float direct_rms = 0.0f;
    float room_rms = 0.0f;
    float band_ratios[19]{};
    int active_room = 0;
};

Room load_room(const std::filesystem::path& path);
Room load_room_memory(std::string_view data);
Room npz_room(std::string_view data);
void set_reference_room_memory(std::string_view data);
const Room* reference_room();
void set_filters(Room& room, std::span<const int> weights, std::span<const int> damping,
                 std::span<const int> gains);

class Renderer {
    struct Plane {
        int grid = -1, scale = 0;
        int q[4][32]{};
    };
    struct Coefficients {
        Complex values[19][2][3][2]{};  // band, input, output, tap
    };
    struct Update {
        Coefficients target;
        int span;
    };
    static constexpr int kFeedbackRing = 64;

    Room room_;
    ImsTuning tuning_{};
    ImsHrtfOverride hrtf_override_{};
    ImsTelemetry telemetry_{};
    double cur_room_mix_ = 1.0;
    double cur_direct_mix_ = 1.0;
    double cur_allpass_[3]{0.75, 0.75, 0.75};
    double tilt_gain_[64]{};
    Slot eff_damping_[4]{};
    Slot eff_output_[2][4]{};
    double eff_direct_eq_[2][77]{};
    bool has_direct_eq_ = false;
    int cur_delays_[4]{25, 23, 17, 8};
    int prev_delays_[4]{25, 23, 17, 8};
    int cur_predelay_ = 7;
    int prev_predelay_ = 7;
    int xfade_rem_ = 0;
    bool params_dirty_ = true;
    Plane prior_[3]{};
    int covered_ = 0, remaining_ = 0;
    Coefficients current_{}, step_{};
    std::optional<Update> pending_;
    Complex previous_[2][3]{};
    Slot history_[13][3]{};
    Slot diffusion_[3][3]{};
    Slot feedback_[kFeedbackRing][4]{};
    std::uint64_t time_ = 0;

    void refresh_params();
    Update parse(Bits payload);
    void mix(const Slot& left, const Slot& right);
    void render(Slot& left, Slot& right);

public:
    explicit Renderer(const Room& room);
    const Room& room() const { return room_; }
    void set_room(const Room& room);
    void set_tuning(const ImsTuning& tuning);
    const ImsTuning& tuning() const { return tuning_; }
    void set_hrtf_override(const ImsHrtfOverride& hrtf);
    const ImsHrtfOverride& hrtf_override() const { return hrtf_override_; }
    const ImsTelemetry& telemetry() const { return telemetry_; }
    void process(Stereo& q, const Frame* frame);
};
}  // namespace ac4ims::detail
