#pragma once
#include "bits.h"
#include <ac4ims/decoder.h>

namespace ac4ims::detail {
using Slot = std::array<Complex, 64>;
using Subbands = std::array<Slot, 32>;
using Stereo = std::array<Subbands, 2>;

struct Spectrum {
    std::array<double, frame_size> values{};
    std::vector<int> windows;
    int lines = 0;  // max coded frequency on the 2048-line grid
};

void decode_stereo(Bits& r, int sequence, Spectrum (&channels)[2]);

// Only these fields survive a frame. The FFT and transform workspaces
// below are overwritten before use and must not be copied into seek points.
struct AnalysisHistory {
    int bands_ = 0, pending_ = 0, elapsed_ = 0, previous_ = 0;
    double left_last_ = 0;
    std::vector<double> overlap_, history_;
};

class Analysis : public AnalysisHistory {
    std::vector<double> work_;
    std::array<double, 4096> block_;
    std::array<Complex, 1024> fft_;
    void select_rate(int lines);
    void transform(const double* input, int length, double* output);

public:
    void process(const Spectrum* input, int crossover, Subbands& out);
};

class Synthesis {
    std::array<std::array<double, 128>, 10> history_{};
    int next_ = 0;

public:
    void process(const Subbands& q, int ch, std::span<Sample, frame_size> out);
};

}  // namespace ac4ims::detail
