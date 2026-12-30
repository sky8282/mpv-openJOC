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
    cur_predelay_ = prev_predelay_ = std::clamp(room_.predelay, 1, kFeedbackRing - 1);
    for (int j = 0; j < 3; ++j) cur_allpass_[j] = room_.allpass[j];
    for (int j = 0; j < 4; ++j) cur_delays_[j] = prev_delays_[j] = tables::feedback_delays[j];
    refresh_params();
}

void Renderer::set_room(const Room& room) {
    room_ = room;
    params_dirty_ = true;
}

void Renderer::set_tuning(const ImsTuning& tuning) {
    tuning_ = tuning;
    params_dirty_ = true;
}

void Renderer::set_hrtf_override(const ImsHrtfOverride& hrtf) {
    hrtf_override_ = hrtf;
    params_dirty_ = true;
}

void Renderer::refresh_params() {
    double size = std::clamp<double>(tuning_.room_size, 0.5, 2.5);
    double decay = std::clamp<double>(tuning_.decay, 0.25, 2.5);
    double hf_damp = std::clamp<double>(tuning_.hf_damp, -1.0, 1.0);
    double tilt = std::clamp<double>(tuning_.room_tilt, -1.0, 1.0);

    int next_delays[4];
    for (int j = 0; j < 4; ++j) {
        next_delays[j] = std::abs(size - 1.0) < 1e-4
            ? tables::feedback_delays[j]
            : std::clamp(int(std::lround(tables::feedback_delays[j] * size)), 2, kFeedbackRing - 1);
    }
    int next_predelay = tuning_.predelay > 0
        ? std::clamp(tuning_.predelay, 1, kFeedbackRing - 1)
        : (std::abs(size - 1.0) < 1e-4
            ? std::clamp(room_.predelay, 1, kFeedbackRing - 1)
            : std::clamp(int(std::lround(room_.predelay * size)), 1, kFeedbackRing - 1));

    Slot next_damping[4]{};
    bool exact_damp = std::abs(decay - 1.0) < 1e-4 && std::abs(hf_damp) < 1e-4;
    for (int j = 0; j < 4; ++j) {
        for (int h = 0; h < 64; ++h) {
            Complex d = room_.damping[j][h];
            if (exact_damp) {
                next_damping[j][h] = d;
            } else {
                double mag = std::abs(d);
                if (mag > 1e-9) {
                    double freq_frac = h < 16 ? 0.0 : double(h - 15) / 48.0;
                    double exp_scale = std::clamp((1.0 + 0.75 * hf_damp * freq_frac) / decay, 0.2, 6.0);
                    double new_mag = std::min(0.992, std::pow(mag, exp_scale));
                    next_damping[j][h] = d * (new_mag / mag);
                } else {
                    next_damping[j][h] = d;
                }
            }
        }
    }

    bool delay_changed = next_predelay != cur_predelay_;
    for (int j = 0; j < 4; ++j) {
        if (next_delays[j] != cur_delays_[j]) delay_changed = true;
    }
    bool filter_changed = false;
    for (int j = 0; j < 4 && !filter_changed; ++j) {
        for (int h = 0; h < 64; ++h) {
            if (std::norm(next_damping[j][h] - eff_damping_[j][h]) > 1e-12 ||
                std::norm(room_.output[0][j][h] - eff_output_[0][j][h]) > 1e-12 ||
                std::norm(room_.output[1][j][h] - eff_output_[1][j][h]) > 1e-12) {
                filter_changed = true;
                break;
            }
        }
    }

    if (time_ == 0) {
        prev_predelay_ = cur_predelay_ = next_predelay;
        for (int j = 0; j < 4; ++j) {
            prev_delays_[j] = cur_delays_[j] = next_delays[j];
            for (int h = 0; h < 64; ++h) {
                prev_damping_[j][h] = eff_damping_[j][h] = next_damping[j][h];
                prev_output_[0][j][h] = eff_output_[0][j][h] = room_.output[0][j][h];
                prev_output_[1][j][h] = eff_output_[1][j][h] = room_.output[1][j][h];
            }
        }
        xfade_rem_ = 0;
    } else if (delay_changed || filter_changed) {
        double old_prev = xfade_rem_ > 0 ? double(xfade_rem_) / 32.0 : 0.0;
        double old_cur = 1.0 - old_prev;
        prev_predelay_ = cur_predelay_;
        cur_predelay_ = next_predelay;
        for (int j = 0; j < 4; ++j) {
            prev_delays_[j] = cur_delays_[j];
            cur_delays_[j] = next_delays[j];
            for (int h = 0; h < 64; ++h) {
                prev_damping_[j][h] = xfade_rem_ > 0
                    ? eff_damping_[j][h] * old_cur + prev_damping_[j][h] * old_prev
                    : eff_damping_[j][h];
                eff_damping_[j][h] = next_damping[j][h];
                for (int e = 0; e < 2; ++e) {
                    prev_output_[e][j][h] = xfade_rem_ > 0
                        ? eff_output_[e][j][h] * old_cur + prev_output_[e][j][h] * old_prev
                        : eff_output_[e][j][h];
                    eff_output_[e][j][h] = room_.output[e][j][h];
                }
            }
        }
        xfade_rem_ = 32;
    }

    bool exact_tilt = std::abs(tilt) < 1e-4;
    for (int h = 0; h < 64; ++h) {
        if (exact_tilt) {
            tilt_gain_[h] = 1.0;
        } else {
            double pos = (h < 16 ? 0.0 : double(h - 16) / 47.0) * 2.0 - 1.0;
            tilt_gain_[h] = std::exp2(tilt * pos);
        }
    }

    if (time_ == 0) {
        cur_room_mix_ = std::clamp<double>(tuning_.room_mix, 0.0, 2.5);
        cur_direct_mix_ = std::clamp<double>(tuning_.direct_mix, 0.0, 2.0);
        for (int j = 0; j < 3; ++j) {
            cur_allpass_[j] = tuning_.diffusion >= 0.0f
                ? std::clamp<double>(tuning_.diffusion, 0.0, 0.95)
                : room_.allpass[j];
        }
    }
    params_dirty_ = false;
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
    telemetry_.active_room = room ? 1 : 0;
    Coefficients target;
    for (int b = 0; b < 19; ++b) {
        double ratio = expanded[2][0][b][0].real();
        telemetry_.band_ratios[b] = static_cast<float>(ratio);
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
    if (params_dirty_) refresh_params();

    double target_room = std::clamp<double>(tuning_.room_mix, 0.0, 2.5);
    double target_direct = std::clamp<double>(tuning_.direct_mix, 0.0, 2.0);
    cur_room_mix_ = std::abs(target_room - cur_room_mix_) < 1e-5
        ? target_room
        : cur_room_mix_ + 0.125 * (target_room - cur_room_mix_);
    cur_direct_mix_ = std::abs(target_direct - cur_direct_mix_) < 1e-5
        ? target_direct
        : cur_direct_mix_ + 0.125 * (target_direct - cur_direct_mix_);
    for (int j = 0; j < 3; ++j) {
        double target_ap = tuning_.diffusion >= 0.0f
            ? std::clamp<double>(tuning_.diffusion, 0.0, 0.95)
            : room_.allpass[j];
        cur_allpass_[j] = std::abs(target_ap - cur_allpass_[j]) < 1e-5
            ? target_ap
            : cur_allpass_[j] + 0.125 * (target_ap - cur_allpass_[j]);
    }

    const auto& delayed = history_[(time_ + 13 - 6) % 13];
    left = delayed[0];
    right = delayed[1];
    std::fill_n(left.begin(), 3, Complex{});
    std::fill_n(right.begin(), 3, Complex{});
    if (cur_direct_mix_ != 1.0) {
        for (int k = 51; k < 64; ++k) {
            left[k] *= cur_direct_mix_;
            right[k] *= cur_direct_mix_;
        }
    }
    auto& written = feedback_[time_ % kFeedbackRing];
    const auto& read_cur = feedback_[(time_ + kFeedbackRing - cur_predelay_) % kFeedbackRing];
    const auto& read_prev = feedback_[(time_ + kFeedbackRing - prev_predelay_) % kFeedbackRing];
    const Slot* lines_cur[4];
    const Slot* lines_prev[4];
    for (int j = 0; j < 4; ++j) {
        lines_cur[j] = &feedback_[(time_ + kFeedbackRing - cur_delays_[j]) % kFeedbackRing][j];
        lines_prev[j] = &feedback_[(time_ + kFeedbackRing - prev_delays_[j]) % kFeedbackRing][j];
    }
    const Slot* history[13];
    for (int n = 0; n < 13; ++n) history[n] = history_[(time_ + 13 - n) % 13];

    bool xfade = xfade_rem_ > 0;
    double x_prev = xfade ? double(xfade_rem_) / 32.0 : 0.0;
    double x_cur = 1.0 - x_prev;
    double direct_e = 0.0;
    double room_e = 0.0;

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
            double a = cur_allpass_[j];
            auto v = input - a * z;
            input = z + a * v;
            z = v;
        }
        Complex a = (*lines_cur[0])[h], b = (*lines_cur[1])[h], c = (*lines_cur[2])[h], d = (*lines_cur[3])[h];
        if (xfade) {
            a = a * x_cur + (*lines_prev[0])[h] * x_prev;
            b = b * x_cur + (*lines_prev[1])[h] * x_prev;
            c = c * x_cur + (*lines_prev[2])[h] * x_prev;
            d = d * x_cur + (*lines_prev[3])[h] * x_prev;
        }
        Complex filtered[]{a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d};
        Complex response[2]{};
        for (int j = 0; j < 4; ++j) {
            Complex damp = xfade
                ? eff_damping_[j][h] * x_cur + prev_damping_[j][h] * x_prev
                : eff_damping_[j][h];
            written[j][h] = damp * (input + 0.5 * filtered[j]);
            Complex rval = xfade ? read_cur[j][h] * x_cur + read_prev[j][h] * x_prev : read_cur[j][h];
            for (int e = 0; e < 2; ++e) {
                Complex out_w = xfade
                    ? eff_output_[e][j][h] * x_cur + prev_output_[e][j][h] * x_prev
                    : eff_output_[e][j][h];
                response[e] += out_w * rval;
            }
        }
        double r_gain = cur_room_mix_ * tilt_gain_[h];
        Complex d0 = y[0] * cur_direct_mix_;
        Complex d1 = y[1] * cur_direct_mix_;
        Complex r0 = response[0] * r_gain;
        Complex r1 = response[1] * r_gain;
        direct_e += std::norm(d0) + std::norm(d1);
        room_e += std::norm(r0) + std::norm(r1);
        y[0] = d0 + r0;
        y[1] = d1 + r1;
        if (h < 16) {
            left[k] += negative ? std::conj(y[0]) : y[0];
            right[k] += negative ? std::conj(y[1]) : y[1];
        } else {
            left[k] = y[0];
            right[k] = y[1];
        }
    }
    for (int k = 51; k < 64; ++k) {
        direct_e += std::norm(left[k]) + std::norm(right[k]);
    }
    float d_rms = static_cast<float>(std::sqrt(direct_e / 8192.0));
    float r_rms = static_cast<float>(std::sqrt(room_e / 8192.0));
    telemetry_.direct_rms += 0.15f * (d_rms - telemetry_.direct_rms);
    telemetry_.room_rms += 0.15f * (r_rms - telemetry_.room_rms);
    if (xfade) --xfade_rem_;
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
