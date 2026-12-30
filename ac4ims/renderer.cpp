#include "renderer.h"
#include "bitstream/ims_huffman_tables.h"
#include "ims_tables.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <numbers>

namespace ac4ims::detail {
namespace {
using Kernel = std::array<std::array<Complex, 13>, 16>;
Kernel hybrid_kernel() {
    Kernel result;
    for (int h = 0; h < 16; ++h) {
        auto* half = tables::source[h] ? tables::hybrid4 : tables::hybrid8;
        for (int n = 0; n < 13; ++n) {
            double a = std::numbers::pi / 8 * tables::hybrid_bin[h] * (n - 6);
            result[h][n] = half[6 - std::abs(n - 6)] * std::polar(1.0, a);
        }
    }
    return result;
}
}  // namespace

namespace {
std::mutex g_ims_dump_mutex;
std::unique_ptr<std::ofstream> g_ims_dump_stream;
}

Renderer::Renderer(const Room& room) : room_(room) {
    for (auto& band : current_.values) band[0][0][0] = band[1][1][0] = 1;
}

Renderer::Update Renderer::parse(Bits r) {
    require(r.read(2) == 0, "expected mode 0 IMS update");
    int span = r.read(3) + 1;
    require(span <= 2, "expected one- or two-frame IMS update");
    bool independent = r.bit();
    require(independent || prior_[0].grid != -1, "missing independent IMS start");
    require(!r.bit(), "unsupported IMS extra gain");
    Plane next[3];
    next[0].grid = r.read(2);
    next[0].scale = r.bit();
    bool room = r.bit();
    if (room) {
        next[1].grid = next[2].grid = r.read(2);
        next[1].scale = r.bit();
        next[2].scale = r.bit();
    }
    if (r.bit()) {
        require(r.read(2) == 2, "unsupported alternate IMS matrix");
        r.skip(1);
    }
    Complex expanded[3][4][19][2]{};
    for (int g = 0; g < (room ? 3 : 1); ++g) {
        auto& p = next[g];
        require(p.grid < 3, "reserved IMS grid");
        bool time = !independent && r.bit();
        const auto& prev = prior_[g];
        require(!time || (p.grid == prev.grid && p.scale == prev.scale),
                "incompatible previous IMS grid or scale");
        int limit = g == 2 ? (p.scale ? 20 : 30) : (p.scale ? 100 : 200);
        int base = (g == 2 ? 6 : 0) + 3 * p.scale;
        for (int row = 0; row < (4 >> g); ++row) {
            int last = -1, cursor = 0, band = 0;
            int prior[4]{};
            for (int j = 0; j < tables::counts[p.grid]; ++j) {
                // Bit 1 selects two taps, bit 0 selects real-only coefficients.
                int kind = tables::layouts[3 * g + p.grid][j];
                int coding = time ? 2 : int(last == kind);
                auto scalar = [&](int component) {
                    int q = r.symbol(tables::spatial[base + coding]);
                    if (time)
                        q += prev.q[row][cursor];
                    else if (coding == 1)
                        q += prior[component];
                    require(q >= 0 && q <= limit, "IMS index out of range");
                    p.q[row][cursor++] = prior[component] = q;
                    if (g == 2) return std::exp2(double(q) / (3 - p.scale) - 5);
                    int w = p.scale ? 5 : 10;
                    double x = double(q - 10 * w) / w;
                    return x * std::sqrt(std::sqrt(std::abs(x)));
                };
                Complex taps[2]{};
                for (int i = 0; i < 1 + (kind >> 1); ++i) {
                    double re = scalar(2 * i);
                    double im = (kind & 1) ? 0 : scalar(2 * i + 1);
                    taps[i] = {re, im};
                }
                while (band < 19 && tables::ends[0][band] <= tables::ends[p.grid][j]) {
                    std::copy_n(taps, 2, expanded[g][row][band]);
                    ++band;
                }
                last = kind;
            }
        }
    }
    require(r.left() <= 7, "unexpected trailing IMS parameter data");
    std::copy_n(next, 3, prior_);
    Coefficients target;
    for (int b = 0; b < 19; ++b) {
        double ratio = expanded[2][0][b][0].real();
        double norm = 1 / std::sqrt(1 + 0.013389338739216328 * ratio * ratio);
        for (int i = 0; i < 2; ++i)
            for (int tap = 0; tap < 2; ++tap) {
                for (int e = 0; e < 2; ++e)
                    target.values[b][i][e][tap] = expanded[0][2 * i + e][b][tap] * norm;
                target.values[b][i][2][tap] = expanded[1][i][b][tap].real() * (std::max(1.0, ratio) * norm);
            }
    }
    {
        std::lock_guard lock(g_ims_dump_mutex);
        if (g_ims_dump_stream) {
            auto& os = *g_ims_dump_stream;
            os << "{\"time\":" << time_
               << ",\"span\":" << span
               << ",\"independent\":" << (independent ? "true" : "false")
               << ",\"room\":" << (room ? "true" : "false")
               << ",\"planes\":[";
            for (int g = 0; g < (room ? 3 : 1); ++g) {
                if (g) os << ',';
                os << "{\"grid\":" << next[g].grid
                   << ",\"scale\":" << next[g].scale
                   << ",\"q\":[";
                for (int row = 0; row < (4 >> g); ++row) {
                    if (row) os << ',';
                    os << '[';
                    for (int c = 0; c < tables::counts[next[g].grid]; ++c) {
                        if (c) os << ',';
                        os << next[g].q[row][c];
                    }
                    os << ']';
                }
                os << "]}";
            }
            os << "],\"bands\":[";
            for (int b = 0; b < 19; ++b) {
                double ratio = expanded[2][0][b][0].real();
                double norm = 1.0 / std::sqrt(1.0 + 0.013389338739216328 * ratio * ratio);
                if (b) os << ',';
                os << "{\"b\":" << b
                   << ",\"room_ratio\":" << ratio
                   << ",\"norm\":" << norm
                   << ",\"direct\":[";
                for (int i = 0; i < 2; ++i) {
                    if (i) os << ',';
                    os << '[';
                    for (int e = 0; e < 2; ++e) {
                        if (e) os << ',';
                        const auto& c0 = target.values[b][i][e][0];
                        const auto& c1 = target.values[b][i][e][1];
                        os << "[[" << c0.real() << ',' << c0.imag() << "],"
                           << "[" << c1.real() << ',' << c1.imag() << "]]";
                    }
                    os << ']';
                }
                os << "],\"room_send\":[";
                for (int i = 0; i < 2; ++i) {
                    if (i) os << ',';
                    const auto& c0 = target.values[b][i][2][0];
                    const auto& c1 = target.values[b][i][2][1];
                    os << "[[" << c0.real() << ',' << c0.imag() << "],"
                       << "[" << c1.real() << ',' << c1.imag() << "]]";
                }
                os << "]}";
            }
            os << "]}\n";
        }
    }
    return {target, span};
}

void Renderer::mix(const Slot& left, const Slot& right) {
    auto& dest = history_[time_ % 13];
    int k = 0;
    for (int b = 0; b < 19; ++b) {
        auto& weights = current_.values[b];
        if (remaining_)
            for (int i = 0; i < 2; ++i)
                for (int e = 0; e < 3; ++e)
                    for (int tap = 0; tap < 2; ++tap) weights[i][e][tap] += step_.values[b][i][e][tap];
        for (; k <= tables::ends[0][b]; ++k) {
            for (int e = 0; e < 3; ++e) {
                auto v = weights[0][e][0] * left[k] + weights[1][e][0] * right[k];
                if (k < 3) v += weights[0][e][1] * previous_[0][k] + weights[1][e][1] * previous_[1][k];
                dest[e][k] = v;
            }
        }
    }
    std::copy_n(left.begin(), 3, previous_[0]);
    std::copy_n(right.begin(), 3, previous_[1]);
    if (remaining_) --remaining_;
}

void Renderer::render(Slot& left, Slot& right) {
    static const auto kernel = hybrid_kernel();
    const auto& delayed = history_[(time_ + 13 - 6) % 13];
    // Bins 64..76 have no feedback filters. Their six-slot delayed direct
    // signal can go straight to the corresponding QMF output.
    left = delayed[0];
    right = delayed[1];
    std::fill_n(left.begin(), 3, Complex{});
    std::fill_n(right.begin(), 3, Complex{});
    auto& written = feedback_[time_ % 26];
    const auto& read = feedback_[(time_ + 26 - room_.predelay) % 26];
    const Slot* lines[4];
    for (int j = 0; j < 4; ++j) lines[j] = &feedback_[(time_ + 26 - tables::feedback_delays[j]) % 26][j];
    const Slot* history[13];
    for (int n = 0; n < 13; ++n) history[n] = history_[(time_ + 13 - n) % 13];

    for (int h = 0; h < 64; ++h) {
        Complex y[3]{};
        bool negative = h < 16 && tables::conjugate[h];
        int k = h < 16 ? tables::source[h] : h - 13;
        if (h < 16) {
            for (int n = 0; n < 13; ++n)
                for (int ch = 0; ch < 3; ++ch) {
                    auto v = history[n][ch][k];
                    y[ch] += (negative ? std::conj(v) : v) * kernel[h][n];
                }
        } else {
            for (int ch = 0; ch < 3; ++ch) y[ch] = delayed[ch][k];
        }
        Complex input = y[2] / std::numbers::sqrt2;
        for (int j = 0; j < 3; ++j) {
            auto& z = diffusion_[j][time_ % (j + 1)][h];
            double a = room_.allpass[j];
            auto v = input - a * z;
            input = z + a * v;
            z = v;
        }
        auto a = (*lines[0])[h], b = (*lines[1])[h], c = (*lines[2])[h], d = (*lines[3])[h];
        Complex filtered[]{a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d};
        Complex response[2]{};
        for (int j = 0; j < 4; ++j) {
            written[j][h] = room_.damping[j][h] * (input + 0.5 * filtered[j]);
            for (int e = 0; e < 2; ++e) response[e] += room_.output[e][j][h] * read[j][h];
        }
        y[0] += response[0];
        y[1] += response[1];
        if (h < 16) {
            left[k] += negative ? std::conj(y[0]) : y[0];
            right[k] += negative ? std::conj(y[1]) : y[1];
        } else {
            left[k] = y[0];
            right[k] = y[1];
        }
    }
    ++time_;
}

void Renderer::process(Stereo& q, const Frame* frame) {
    std::optional<Update> next;
    if (frame) {
        if (auto payload = ims_payload(frame->metadata)) {
            next = parse(*payload);
            covered_ = next->span;
        }
        require(covered_ > 0, "missing IMS headphone parameter update");
        --covered_;
    }
    if (pending_) {
        remaining_ = pending_->span * 32;
        for (int b = 0; b < 19; ++b)
            for (int i = 0; i < 2; ++i)
                for (int e = 0; e < 3; ++e)
                    for (int tap = 0; tap < 2; ++tap) {
                        auto target = pending_->target.values[b][i][e][tap];
                        step_.values[b][i][e][tap] =
                            (target - current_.values[b][i][e][tap]) / double(remaining_);
                    }
    }
    pending_ = next;
    for (int t = 0; t < 32; ++t) {
        mix(q[0][t], q[1][t]);
        render(q[0][t], q[1][t]);
    }
}
}  // namespace ac4ims::detail

namespace ac4ims {
void set_ims_dump_path(const std::filesystem::path& path) {
    std::lock_guard lock(detail::g_ims_dump_mutex);
    if (path.empty()) {
        detail::g_ims_dump_stream.reset();
        return;
    }
    auto out = std::make_unique<std::ofstream>(path, std::ios::out | std::ios::trunc);
    if (!out->is_open()) throw std::runtime_error("cannot open --dump-ims output file");
    detail::g_ims_dump_stream = std::move(out);
}
}
