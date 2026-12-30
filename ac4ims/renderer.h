#pragma once
#include "dsp.h"
#include <string_view>

namespace ac4ims::detail {

struct Room {
    int predelay = 7;
    double allpass[3]{0.75, 0.75, 0.75};
    Slot damping[4]{};
    Slot output[2][4]{};
};

Room load_room(const std::filesystem::path& path);
Room npz_room(std::string_view data);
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
    Room room_;
    Plane prior_[3]{};
    int covered_ = 0, remaining_ = 0;
    Coefficients current_{}, step_{};
    std::optional<Update> pending_;
    Complex previous_[2][3]{};
    Slot history_[13][3]{};
    Slot diffusion_[3][3]{};
    Slot feedback_[26][4]{};
    std::uint64_t time_ = 0;

    Update parse(Bits payload);
    void mix(const Slot& left, const Slot& right);
    void render(Slot& left, Slot& right);

public:
    explicit Renderer(const Room& room);
    const Room& room() const { return room_; }
    void process(Stereo& q, const Frame* frame);
};
}  // namespace ac4ims::detail
