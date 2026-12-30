#pragma once
#include "dsp.h"
#include <bitset>

namespace ac4ims::detail::aspx {

struct Config {
    int quant = 0, start = 0, stop = 0, scale = 0, interpolate = 0;
    int limiter = 0, noise = 0, env_bits = 0, resolution = 0;
};

struct Patch {
    int dest, source, count;
    Complex phase;
};
using Borders = std::vector<int>;
struct Grid {
    int sba = 0, sbx = 0, sbz = 0, offset = 0;
    Borders low, high, noise, limiter;
    std::vector<Patch> patches;
    const Borders& signal(bool fine) const { return fine ? high : low; }
};

struct Companding {
    bool sync = false, on[2]{}, average = false;
};

struct Timing {
    int count = 0, pointer = -1, quant = 0, noise_mid = 0;
    std::array<int, 6> border{};  // QMF slots, including lookahead
    bool fine[5]{};
    int start() const { return border[0]; }
    int end() const { return border[count]; }
    int noise_count() const { return count > 1 ? 2 : 1; }
};

using Modes = std::array<int, 5>;
using Flags = std::bitset<22>;
struct Control {
    Timing time;
    bool prior_attack = false;
    Modes mode{}, previous{};
    Flags harmonic, fic, tic;
    double signal[5][22]{}, noise[2][5]{};
};
struct FrameControl {
    std::shared_ptr<const Grid> grid;  // null for SIMPLE
    Companding compand;
    bool reset = false, limiter = false, interpolate = false;
    Control channels[2];
};

using Row = std::array<int, 22>;
struct History {
    int stop = 32, count = 0, pointer = 0;
    Modes mode{};
    bool fine = true;
    Row signal{}, noise{};
};

class Parser {
    Config config_;
    bool configured_ = false, changed_ = false;
    std::shared_ptr<const Grid> grid_;
    History history_[2];

public:
    void header(Bits& r, bool iframe, FrameControl& frame);
    void envelopes(Bits& r, bool iframe, FrameControl& frame);
};

using Extended = std::array<Slot, 38>;
struct State {
    int sine = 0, noise = 0;
    Flags tones;
    std::array<double, 5> chirp{};
    std::array<Slot, 4> low{};
    struct Tail {
        int count = 0, begin = 0, end = 0;
        std::array<Slot, 6> values{};
        std::array<std::bitset<64>, 6> add{};
        void finish(Subbands& out, int rows) const;
    } tail;
};

struct TimelineState {
    std::optional<FrameControl> delayed_;
    bool started_ = false, active_ = false;
    State state_[2];
};

class Timeline : private TimelineState {
    Extended extended_[2]{};

public:
    // Only the six lookahead slots carry over to the next frame.
    struct Snapshot {
        TimelineState state;
        std::array<Slot, 6> lookahead[2];
    };
    void save(Snapshot& dst) const;
    void restore(const Snapshot& src);
    void process(Stereo& q, FrameControl&& next);
};
}  // namespace ac4ims::detail::aspx
