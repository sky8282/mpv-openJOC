#include "dsp.h"
#include "qmf_tables.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <numbers>

namespace ac4ims::detail {
namespace {
using std::numbers::pi;
using RealVector = std::vector<double>;
using ComplexVector = std::vector<Complex>;

// Unnormalized positive-sign DFT. The 48-band path has one radix-3
// stage. All remaining butterflies are radix-2, including the QMF banks.
class InverseFFT {
    int n_, first_;
    std::vector<int> index_;
    ComplexVector roots_;

public:
    explicit InverseFFT(int n) : n_(n), first_(n % 3 ? 1 : 3), index_(n), roots_(n) {
        int m = n / first_;
        require(std::has_single_bit(unsigned(m)), "invalid transform length");
        for (int j = 0; j < m; ++j) {
            int reverse = 0;
            for (int mask = 1; mask < m; mask *= 2) reverse = 2 * reverse + int((j & mask) != 0);
            for (int a = 0; a < first_; ++a) index_[j + a * m] = reverse * first_ + a;
        }
        for (int size = 2 * first_; size <= n; size *= 2)
            for (int j = 0; j < size / 2; ++j) roots_[size / 2 + j] = std::polar(1.0, 2 * pi * j / size);
    }

    template <class Input> void run(Complex* z, Input sample) const {
        for (int j = 0; j < n_; ++j) z[index_[j]] = sample(j);
        if (first_ == 3) {
            for (int p = 0; p < n_; p += 3) {
                auto sum = z[p + 1] + z[p + 2];
                auto diff = (z[p + 1] - z[p + 2]) * Complex(0, std::sqrt(0.75));
                auto mid = z[p] - 0.5 * sum;
                z[p] += sum;
                z[p + 1] = mid + diff;
                z[p + 2] = mid - diff;
            }
        }
        for (int h = first_; h < n_; h *= 2)
            for (int p = 0; p < n_; p += 2 * h)
                for (int j = 0; j < h; ++j) {
                    auto v = z[p + h + j] * roots_[h + j];
                    auto u = z[p + j];
                    z[p + j] = u + v;
                    z[p + h + j] = u - v;
                }
    }
};

RealVector resample(std::span<const double> v, int n, std::optional<double> left = {},
                    std::optional<double> right = {}) {
    RealVector out(n);
    int last = int(v.size()) - 1;
    for (int i = 0; i < n; ++i) {
        double pos = (i + 0.5) * v.size() / n - 0.5;
        int j = int(pos);
        // np.interp clamps all out-of-range centres. The adjacent block
        // contributes only to the outermost sample, even at 4x upsampling.
        if (pos < 0)
            out[i] = v[0];
        else if (j >= last)
            out[i] = v[last];
        else
            out[i] = v[j] + (pos - j) * (v[j + 1] - v[j]);
        if (i == 0 && left && pos < 0) out[i] -= pos * (*left - v[0]);
        if (i == n - 1 && right && pos > last) out[i] += (pos - last) * (*right - v[last]);
    }
    return out;
}

double bessel_i0(double x) {
    double y = 0.25 * x * x, sum = 1, term = 1;
    for (int k = 1; k < 64; ++k) {
        term *= y / (k * k);
        sum += term;
        if (term < 1e-22 * sum) break;
    }
    return sum;
}

RealVector kbd(int code, int bands) {
    int n = 128 << code;
    double pa = pi * tables::alpha[code], denom = bessel_i0(pa);
    RealVector v(n);
    double sum = 0;
    for (int i = 0; i <= n; ++i) {
        double t = 2.0 * i / n - 1.0;
        sum += bessel_i0(pa * std::sqrt(std::max(0.0, 1.0 - t * t))) / denom;
        if (i < n) v[i] = sum;
    }
    for (auto& x : v) x = std::sqrt(x / sum);
    if (bands == 64) return v;
    double top = v.back();
    for (auto& x : v) x /= top;
    return resample(v, n * bands / 64);
}

struct Transform {
    InverseFFT fft;
    ComplexVector rotation;
    RealVector window;
    Transform(int code, int bands, int n) : fft(n / 2), rotation(n / 2), window(kbd(code, bands)) {
        for (int i = 0; i < n / 2; ++i) rotation[i] = -std::polar(1.0, 2 * pi * (8.0 * i + 1) / (16 * n));
    }
};

struct Bank {
    InverseFFT fft;
    ComplexVector pre, post;
    RealVector window;
    std::vector<Transform> transforms;
    explicit Bank(int m) : fft(2 * m), pre(2 * m), post(m), window(10 * m) {
        for (int i = 0; i < 2 * m; ++i) pre[i] = std::polar(1.0, pi * i / (2 * m));
        for (int k = 0; k < m; ++k) post[k] = std::polar(64.0 / m, pi * (0.5 / m - 1.0 / 64) * (k + 0.5));
        for (int i = 0; i < 10 * m; ++i) {
            double pos = i * (64.0 / m);
            int j = int(pos);
            double a = tables::window[j], b = j == 639 ? 0 : tables::window[j + 1];
            window[i] = a + (pos - j) * (b - a);
        }
        for (int c = 0; c < 5; ++c) transforms.emplace_back(c, m, (2 * m) << c);
    }
};

const Bank& bank(int bands) {
    static const Bank banks[]{Bank(16), Bank(32), Bank(48), Bank(64)};
    return banks[bands / 16 - 1];
}

struct SynthPlan {
    InverseFFT fft{128};
    std::array<Complex, 64> demod;
    std::array<Complex, 128> post;
    SynthPlan() {
        for (int k = 0; k < 64; ++k) demod[k] = std::polar(1.0 / 64, -((2 * k + 1) * pi / 128) * 127.5);
        for (int i = 0; i < 128; ++i) post[i] = std::polar(1.0, pi * i / 128);
    }
};
}  // namespace

void Analysis::select_rate(int lines) {
    int fastest = 64, slowest = 64;
    for (int down : tables::rate_thresholds[0])
        if (lines <= down) fastest -= 16;
    for (int up : tables::rate_thresholds[1])
        if (lines < up) slowest -= 16;
    int old = bands_;
    if (!bands_ || bands_ < slowest) {
        pending_ = fastest;
        bands_ = !bands_ ? fastest : slowest;
        elapsed_ = 0;
    } else {
        int target = std::min(bands_, fastest);
        if (target != pending_ || target == bands_) {
            pending_ = target;
            elapsed_ = 0;
        } else if ((elapsed_ += frame_size) > 2976) {
            bands_ = pending_;
            elapsed_ = 0;
        }
    }
    if (old == bands_) return;
    RealVector next(32 * bands_);
    if (previous_) {
        int n = previous_, m = n * bands_ / old;
        int start = (32 * old - n) / 2, dest = (32 * bands_ - m) / 2;
        if (dest) {
            auto prefix =
                resample(std::span(overlap_).first(start), dest, history_.back() * 32768, overlap_[start]);
            std::copy(prefix.begin(), prefix.end(), next.begin());
        }
        auto mid = std::span(overlap_).subspan(start, n / 2);
        std::reverse(mid.begin(), mid.end());
        auto half = resample(mid, m / 2, {}, left_last_);
        std::reverse_copy(half.begin(), half.end(), next.begin() + dest);
        std::copy(half.begin(), half.end(), next.begin() + dest + m / 2);
        previous_ = m;
    }
    overlap_ = std::move(next);
}

void Analysis::transform(const double* input, int length, double* output) {
    int n = length * bands_ / 64;
    int prev = previous_ ? previous_ : n;
    int h = n / 2, q = n / 4;
    const auto& transforms = bank(bands_).transforms;
    const auto& plan = transforms[std::countr_zero(unsigned(length)) - 7];
    if (input) {
        require(std::all_of(input + n, input + length, [](double x) { return x == 0; }),
                "nonzero spectrum above selected core rate");
        double scale = bands_ / 64.0;
        plan.fft.run(fft_.data(), [&](int i) {
            return Complex(input[n - 1 - 2 * i] * scale, input[2 * i] * scale) * plan.rotation[i];
        });
        for (int i = 0; i < h; ++i) fft_[i] = fft_[i] * plan.rotation[i] / double(n);
        for (int i = 0; i < q; ++i) {
            block_[2 * i] = fft_[q + i].imag();
            block_[2 * i + 1] = -fft_[q - i - 1].real();
            block_[h + 2 * i] = fft_[i].real();
            block_[h + 2 * i + 1] = -fft_[h - i - 1].imag();
            block_[n + 2 * i] = fft_[q + i].real();
            block_[n + 2 * i + 1] = -fft_[q - i - 1].imag();
            block_[n + h + 2 * i] = -fft_[i].imag();
            block_[n + h + 2 * i + 1] = fft_[h - i - 1].real();
        }
    } else
        std::fill_n(block_.data(), 2 * n, 0.0);

    // Both slopes meet at the same centre even across unequal block sizes.
    int total = 32 * bands_, width = std::min(prev, n);
    int centre = (total - width) / 2, start = (total - n) / 2;
    const auto& w = transforms[std::countr_zero(unsigned(width / (2 * bands_)))].window;
    for (int j = 0; j < width; ++j) {
        overlap_[centre + j] *= w[width - 1 - j];
        overlap_[centre + j] += block_[centre - start + j] * w[j];
    }
    if (prev > width) std::fill(overlap_.begin() + centre + width, overlap_.end(), 0.0);
    for (int j = centre + width; j < start + n; ++j) overlap_[j] += block_[j - start];
    for (int j = 0; j < n; ++j) output[j] = overlap_[j] / 32768;
    std::move(overlap_.begin() + n, overlap_.begin() + n + start, overlap_.begin());
    std::copy_n(block_.data() + n, n, overlap_.data() + start);
    std::fill(overlap_.begin() + start + n, overlap_.end(), 0.0);
    previous_ = n;
    left_last_ = block_[n - 1];
}

void Analysis::process(const Spectrum* input, int crossover, Subbands& out) {
    if (input) select_rate(std::max(input->lines, 32 * crossover));
    if (!bands_) {
        out = {};
        return;
    }
    int m = bands_, delay = 352 * m / 64, size = 9 * m + delay;
    work_.resize(size + 32 * m);
    double* pcm = work_.data() + size;
    if (input) {
        int offset = 0;
        for (int length : input->windows) {
            transform(input->values.data() + offset, length, pcm + offset * m / 64);
            offset += length;
        }
    } else
        transform(nullptr, frame_size, pcm);

    if (history_.empty()) history_.resize(size);
    if (int(history_.size()) != size) {
        int split = 9 * int(history_.size()) * 64 / (9 * 64 + 352);
        auto qmf = resample(std::span(history_).first(split), 9 * m, {}, history_[split]);
        auto fifo = resample(std::span(history_).subspan(split), delay, history_[split - 1], pcm[0]);
        std::copy(qmf.begin(), qmf.end(), work_.begin());
        std::copy(fifo.begin(), fifo.end(), work_.begin() + 9 * m);
    } else
        std::copy(history_.begin(), history_.end(), work_.begin());
    history_.assign(work_.end() - size, work_.end());

    const auto& b = bank(m);
    for (int t = 0; t < 32; ++t) {
        const double* end = work_.data() + (10 + t) * m - 1;
        b.fft.run(fft_.data(), [&](int i) {
            double v = 0;
            for (int j = i; j < 10 * m; j += 2 * m) v += b.window[j] * end[-j];
            return v * b.pre[i];
        });
        for (int k = 0; k < m; ++k) out[t][k] = fft_[k] * b.post[k];
        std::fill(out[t].begin() + m, out[t].end(), Complex{});
    }
}

void Synthesis::process(const Subbands& q, int ch, std::span<Sample, frame_size> out) {
    static const SynthPlan plan;
    std::array<Complex, 128> fft;
    std::array<double, 64> sum;
    for (int t = 0; t < 32; ++t) {
        plan.fft.run(fft.data(), [&](int i) { return i < 64 ? q[t][i] * plan.demod[i] : Complex{}; });
        for (int j = 0; j < 128; ++j) history_[next_][j] = (fft[j] * plan.post[j]).real();
        sum.fill(0);
        for (int a = 0; a < 10; ++a) {
            auto* row = history_[(next_ + 10 - a) % 10].data() + (a % 2) * 64;
            for (int j = 0; j < 64; ++j) sum[j] += tables::window[64 * a + j] * row[j];
        }
        for (int j = 0; j < 64; ++j) out[64 * t + j][ch] = sum[j];
        next_ = (next_ + 1) % 10;
    }
}
}  // namespace ac4ims::detail
