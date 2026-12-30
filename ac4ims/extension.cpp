#include "aspx.h"
#include "aspx_tables.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace ac4ims::detail::aspx {
namespace {
using Levels = std::array<double, 64>;

void compand(Extended (&x)[2], const FrameControl& f) {
    auto& flags = f.compand;
    if (!flags.on[0] && !flags.on[1] && !flags.average) return;
    int sbx = f.grid->sbx;
    Levels level[2]{};
    auto power = [](double v) { return std::pow(v, 7.0 / 13); };
    auto mean = [](const Levels& values, int start, int end) {
        return std::accumulate(values.begin() + start, values.begin() + end, 0.0) / (end - start);
    };
    for (int ch = 0; ch < 2; ++ch) {
        const auto& time = f.channels[ch].time;
        for (int t = time.start(); t < time.end(); ++t) {
            double sum = 0;
            for (int k = 0; k < sbx; ++k) {
                auto z = x[ch][t][k] * std::conj(tables::phase[k]);
                double a = std::abs(z.real()), b = std::abs(z.imag());
                sum += std::max(a, b) + 0.5 * std::min(a, b);
            }
            level[ch][t] = 0.9105 * (sum / sbx);
        }
    }
    if (flags.sync) {
        const auto& a = f.channels[0].time;
        const auto& b = f.channels[1].time;
        require(a.start() == b.start() && a.end() == b.end(),
                "synchronous companding needs common borders");
        for (int t = a.start(); t < a.end(); ++t)
            level[0][t] = 0.5 * (power(level[0][t]) + power(level[1][t]));
        if (!flags.on[0]) level[0].fill(mean(level[0], a.start(), a.end()));
        level[1] = level[0];
    }
    const double scale = std::pow(2.0, 20.0 / 13);
    for (int ch = 0; ch < 2; ++ch) {
        if (!flags.on[ch] && !flags.average) continue;
        const auto& time = f.channels[ch].time;
        if (!flags.sync && !flags.on[ch]) level[ch].fill(mean(level[ch], time.start(), time.end()));
        for (int t = time.start(); t < time.end(); ++t) {
            auto v = level[ch][t];
            double gain = scale * (flags.sync ? v : power(v));
            for (int k = 0; k < sbx; ++k) x[ch][t][k] *= gain;
        }
    }
}

struct Predictor {
    Complex a0{}, a1{};
};

// Project onto the first lag before estimating the second. Subtracting
// covariance determinants directly would lose precision on tonal signals.
Predictor predict(const Complex* x) {
    double c11 = 0, c22 = 0;
    Complex c01{}, c12{};
    for (int i = 4; i < 42; i += 2) {
        c11 += std::norm(x[i - 2]);
        c22 += std::norm(x[i - 4]);
        c01 += x[i] * std::conj(x[i - 2]);
        c12 += x[i - 2] * std::conj(x[i - 4]);
    }
    Complex p = c11 ? c01 / c11 : Complex{};
    Complex q = c11 ? std::conj(c12) / c11 : Complex{};
    double energy = 0;
    Complex cross{};
    for (int i = 4; i < 42; i += 2) {
        auto u = x[i] - x[i - 2] * p;
        auto v = x[i - 4] - x[i - 2] * q;
        energy += std::norm(v);
        cross += u * std::conj(v);
    }
    constexpr double tol = 19 * std::numeric_limits<double>::epsilon();
    Predictor result;
    if (energy > tol * tol * std::max(c11, c22)) result.a1 = -cross / energy;
    if (c11) result.a0 = (-c01 - result.a1 * std::conj(c12)) / c11;
    if (std::abs(result.a0) >= 4 || std::abs(result.a1) >= 4) return {};
    return result;
}

void generate(State& state, const Grid& g, const Control& c, const Extended& x, Extended& high) {
    int count = int(g.noise.size()) - 1;
    for (int j = 0; j < 5; ++j) {
        double a = tables::chirp[c.mode[j]][c.previous[j]], b = state.chirp[j];
        double v = a < b ? 0.75 * a + 0.25 * b : 0.90625 * a + 0.09375 * b;
        state.chirp[j] = j < count && v >= 0.015625 ? v : 0;
    }

    // History is taken at slot 32, before the six slots of lookahead.
    std::array<std::array<Complex, 42>, 64> low;
    std::array<Predictor, 64> alpha;
    for (int k = 0; k < g.sba; ++k) {
        auto& v = low[k];
        for (int i = 0; i < 4; ++i) v[i] = state.low[i][k];
        for (int t = 0; t < 38; ++t) v[t + 4] = x[t][k] * 32768.0;
        alpha[k] = predict(v.data());
    }
    for (int i = 0; i < 4; ++i)
        for (int k = 0; k < 64; ++k) state.low[i][k] = k < g.sbx ? x[28 + i][k] * 32768.0 : Complex{};
    int group = 0;
    for (const auto& p : g.patches) {
        for (int j = 0; j < p.count; ++j) {
            int k = p.dest + j, src = p.source + j;
            if (group + 1 < count && g.noise[group + 1] == k) ++group;
            double chirp = state.chirp[group];
            auto a0 = chirp * alpha[src].a0, a1 = (chirp * chirp) * alpha[src].a1;
            const auto& v = low[src];
            for (int t = c.time.start(); t < c.time.end(); ++t) {
                auto value = v[t + 4] + a0 * v[t + 2] + a1 * v[t];
                high[t][k] = value * p.phase * 0.25;
            }
        }
    }
}

struct Gains {
    Levels signal{}, noise{}, sine{};
};

Gains adjust(const Extended& high, const FrameControl& f, const Control& c, int env,
             const std::array<int, 64>& onset) {
    auto& g = *f.grid;
    auto& time = c.time;
    int start = time.border[env], end = time.border[env + 1];
    bool attack = env == time.pointer || (env == 0 && c.prior_attack);
    Levels est{}, signal{}, ratio{};
    std::bitset<64> tones, area;
    for (int j = 0; j + 1 < int(g.high.size()); ++j)
        if (env >= onset[g.high[j]]) tones[(g.high[j] + g.high[j + 1]) / 2] = true;
    for (int t = start; t < end; ++t)
        for (int k = g.sbx; k < g.sbz; ++k) est[k] += std::norm(high[t][k]);
    const auto& edges = g.signal(time.fine[env]);
    for (int j = 0; j + 1 < int(edges.size()); ++j) {
        int lo = edges[j], hi = edges[j + 1];
        bool has_tone = false;
        double sum = 0;
        for (int k = lo; k < hi; ++k) {
            sum += est[k];
            has_tone |= tones[k];
        }
        for (int k = lo; k < hi; ++k) {
            signal[k] = c.signal[env][j];
            area[k] = has_tone;
            est[k] = (f.interpolate ? est[k] : sum / (hi - lo)) / (end - start);
        }
    }
    int row = time.count > 1 && env >= time.noise_mid;
    for (int j = 0; j + 1 < int(g.noise.size()); ++j)
        for (int k = g.noise[j]; k < g.noise[j + 1]; ++k) ratio[k] = c.noise[row][j];

    Gains gain;
    double multiplier = 1.41254 * 1.41254 * (f.limiter ? 1 : 32768);
    for (int j = 0; j + 1 < int(g.limiter.size()); ++j) {
        int lo = g.limiter[j], hi = g.limiter[j + 1];
        double budget = 0, power = 0;
        for (int k = lo; k < hi; ++k) {
            power += est[k];
            budget += signal[k];
        }
        constexpr double cap = 0x1p33;
        double ceiling = power > 0 ? std::min(cap, budget * multiplier / power) : cap;
        double used = 0;
        for (int k = lo; k < hi; ++k) {
            double tonal = signal[k] / (1 + ratio[k]);
            double noise = tonal * ratio[k];
            double raw = (area[k] ? noise : attack ? signal[k] : tonal) / (1 + est[k]);
            gain.signal[k] = std::min(raw, ceiling);
            gain.noise[k] = attack || tones[k] ? 0 : noise * (raw > ceiling ? ceiling / raw : 1);
            gain.sine[k] = tones[k] ? tonal : 0;
            used += est[k] * gain.signal[k] + gain.sine[k] + gain.noise[k];
        }
        double boost = std::min(budget / (0.5 + used), 1.584893192 * 1.584893192);
        for (int k = lo; k < hi; ++k) {
            gain.signal[k] = std::sqrt(gain.signal[k] * boost);
            gain.noise[k] = std::sqrt(gain.noise[k] * boost);
            gain.sine[k] = std::sqrt(gain.sine[k] * boost);
        }
    }
    return gain;
}

void extend(State& state, const Extended& base, Subbands& out, const FrameControl& f, const Control& c) {
    const auto& g = *f.grid;
    Extended high{};
    generate(state, g, c, base, high);
    auto& time = c.time;
    std::array<int, 64> onset{}, stop{};
    Flags tones;
    for (int j = 0; j + 1 < int(g.high.size()); ++j) {
        int group = g.offset + j;
        int begin = time.count;
        if (c.harmonic[j]) {
            begin = state.tones[group] ? 0 : std::max(0, time.pointer);
            if (begin < 5) tones[group] = true;
        }
        onset[g.high[j]] = begin;
        for (int k = g.high[j]; k < g.high[j + 1]; ++k)
            stop[k] = c.fic[j] ? time.border[begin] : time.start();
    }
    state.tones = tones;
    if (f.reset) state.noise = 0;
    state.tail.finish(out, time.start());
    auto& tail = state.tail;
    tail.count = time.end() - 32;
    tail.begin = g.sbx;
    tail.end = g.sbz;
    for (int i = 0; i < time.count; ++i) {
        const Gains gain = adjust(high, f, c, i, onset);
        for (int t = time.border[i]; t < time.border[i + 1]; ++t) {
            Complex phase = tables::sine[state.sine];
            state.sine = (state.sine + 1) & 3;
            for (int k = g.sbx; k < g.sbz; ++k) {
                state.noise = (state.noise + 1) & 511;
                auto noise = gain.noise[k] * tables::noise[state.noise];
                auto tone = gain.sine[k] * ((k & 1) ? std::conj(phase) : phase);
                auto value = (gain.signal[k] * high[t][k] + (tone + noise) * tables::phase[k]) / 32768.0;
                bool add = t < stop[k];
                if (t < 32)
                    out[t][k] = value + (add ? base[t][k] : Complex{});
                else {
                    tail.values[t - 32][k] = value;
                    tail.add[t - 32][k] = add;
                }
            }
        }
    }
    for (int t = 0; t < 32; ++t)
        if (c.tic[t / 2]) out[t] = base[t];
}
}  // namespace

void State::Tail::finish(Subbands& out, int rows) const {
    for (int t = 0; t < std::min(count, rows); ++t)
        for (int k = begin; k < end; ++k) out[t][k] = values[t][k] + (add[t][k] ? out[t][k] : Complex{});
}

void Timeline::save(Snapshot& dst) const {
    dst.state = *this;
    for (int ch = 0; ch < 2; ++ch)
        std::copy_n(extended_[ch].begin(), dst.lookahead[ch].size(), dst.lookahead[ch].begin());
}

void Timeline::restore(const Snapshot& src) {
    static_cast<TimelineState&>(*this) = src.state;
    for (int ch = 0; ch < 2; ++ch)
        std::copy(src.lookahead[ch].begin(), src.lookahead[ch].end(), extended_[ch].begin());
}

void Timeline::process(Stereo& q, FrameControl&& next) {
    for (int ch = 0; ch < 2; ++ch) std::copy(q[ch].begin(), q[ch].end(), extended_[ch].begin() + 6);
    bool active = delayed_ && delayed_->grid;
    if (active) compand(extended_, *delayed_);
    for (int ch = 0; ch < 2; ++ch) {
        auto& x = extended_[ch];
        auto& s = state_[ch];
        std::copy_n(x.begin(), 32, q[ch].begin());
        if (active) {
            auto& c = delayed_->channels[ch];
            if (!active_) c.previous = {};
            if (!started_) c.prior_attack = false;
            extend(s, x, q[ch], *delayed_, c);
        } else if (active_) {
            s.tail.finish(q[ch], 32);
            s.low = {};
            s.tail.count = 0;
            s.chirp = {};
        }
        // These slots may already have been companded by a variable envelope.
        std::copy_n(x.begin() + 32, 6, x.begin());
    }
    active_ = active;
    started_ = delayed_.has_value();
    delayed_ = std::move(next);
}
}  // namespace ac4ims::detail::aspx
