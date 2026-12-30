#include "dsp.h"
#include "asf_tables.h"
#include "bitstream/asf_huffman_tables.h"
#include <algorithm>
#include <cmath>

namespace ac4ims::detail {
namespace {
struct Group {
    int length, start, count;
    std::span<const int> offsets;
    int bands() const { return int(offsets.size()) - 1; }
};
using Layout = std::vector<Group>;

Layout layout(Bits& r, Spectrum& out) {
    bool full = r.bit();
    int a = full ? 4 : r.read(2);
    int b = full ? 4 : r.read(2);
    auto read_grid = [&](int code) {
        auto offsets = tables::offsets[code];
        auto n = r.read(std::min(6, code + 4));
        return offsets.first(std::min(offsets.size(), std::size_t(n + 1)));
    };
    auto first = read_grid(a);
    auto second = a == b ? first : read_grid(b);
    Layout groups;
    for (int pos = 0; pos < frame_size;) {
        int length = 128 << (pos < 1024 ? a : b);
        auto grid = pos < 1024 ? first : second;
        if (pos == 0 || (pos == 1024 && a != b) || !r.bit())
            groups.push_back({length, pos, 1, grid});
        else
            ++groups.back().count;
        out.lines = std::max(out.lines, grid.back() * (frame_size / length));
        out.windows.push_back(length);
        pos += length;
    }
    return groups;
}

struct Mixing {
    bool used = false;
    int alpha = 0;
};

using Matrix = std::vector<std::vector<Mixing>>;

Matrix parse_matrix(Bits& r, const Layout& groups) {
    int mode = r.read(2);
    bool all = mode == 3 && r.bit();
    Matrix matrix;
    for (const auto& g : groups) {
        auto& row = matrix.emplace_back(g.bands());
        for (int j = 0; j < g.bands(); ++j) {
            if (mode == 1) row[j].used = r.bit();
            if (mode == 2) row[j].used = true;
            if (mode == 3) row[j].used = all || ((j & 1) ? row[j - 1].used : r.bit());
        }
    }
    if (mode == 3) {
        bool time = groups.size() > 1 && r.bit();
        for (std::size_t i = 0; i < groups.size(); ++i) {
            auto& row = matrix[i];
            bool prev = time && i && row.size() == matrix[i - 1].size();
            for (std::size_t j = 0; j < row.size(); j += 2) {
                if (!row[j].used) continue;
                int base = prev ? matrix[i - 1][j].alpha : j ? row[j - 2].alpha : 0;
                row[j].alpha = base + r.symbol(tables::spectral[11]) - 60;
                if (j + 1 < row.size()) row[j + 1].alpha = row[j].alpha;
            }
        }
    }
    return matrix;
}

// Pseudocode 24. Both channels advance the same generator, in coded order.
struct Noise {
    int a = 0, b, state, current;
    explicit Noise(int seq) : b(seq & 255) {
        state = (1 + b + 255 * b * (255 + b) / 2) & 255;
        current = (b * 32386) & 255;
    }
    double next() {
        double v = tables::snf[current] + tables::snf[state];
        if (++a == 255) {
            a = 0;
            b = (b + 1) & 255;
        }
        current = (current + a) & 255;
        state = (state + b + a) & 255;
        return v;
    }
};

struct Section {
    int code, begin, end;
};
struct Band {
    int begin, end;
    double energy = 0;
};

void unpack(Bits& r, const Section& s, int* quant) {
    if (!s.code) return;
    int mod = tables::radix[s.code];
    int dim = tables::dimensions[s.code];
    int bias = tables::bias[s.code];
    for (int k = s.begin; k < s.end; k += dim) {
        int index = r.symbol(tables::spectral[s.code - 1]);
        int q[4]{};
        for (int j = dim - 1; j >= 0; --j) {
            q[j] = index % mod - bias;
            index /= mod;
        }
        if (!bias)
            for (int j = 0; j < dim; ++j)
                if (q[j] && r.bit()) q[j] = -q[j];
        if (s.code == 11) {
            for (int j = 0; j < dim; ++j) {
                if (std::abs(q[j]) != 16) continue;
                int n = 4;
                while (r.bit()) require(++n <= 24, "ASF escape prefix too long");
                q[j] = (q[j] < 0 ? -1 : 1) * ((1 << n) + r.read(n));
            }
        }
        std::copy_n(q, std::min(s.end - k, dim), quant + k);
    }
}

double inverse_quant(int q) {
    int j = std::abs(q);
    double x = j < int(std::size(tables::inverse_quant)) ? tables::inverse_quant[j] : std::pow(j, 4.0 / 3);
    return q < 0 ? -x : x;
}

void decode_channel(Bits& r, const Layout& groups, Noise& noise, Spectrum& out) {
    std::array<int, frame_size> quant{};
    std::array<double, frame_size> coded{};
    std::vector<Section> sections;
    std::vector<Band> bands;
    sections.reserve(32);
    bands.reserve(128);
    int pos = 0;
    for (const auto& g : groups) {
        int width = g.length <= 512 ? 3 : 5;
        auto at = [&](int j) { return pos + g.offsets[j] * g.count; };
        for (int j = 0; j < g.bands();) {
            int code = r.read(4);
            require(code <= 11, "invalid ASF codebook");
            int end = j + 1, incr;
            do {
                incr = r.read(width);
                end = std::min(g.bands(), end + incr);
            } while (incr == (1 << width) - 1);
            sections.push_back({code, at(j), at(end)});
            j = end;
        }
        for (int j = 0; j < g.bands(); ++j) bands.push_back({at(j), at(j + 1)});
        pos = at(g.bands());
    }
    for (auto section : sections) unpack(r, section, quant.data());

    int scale = r.read(8);
    bool first = true;
    double previous = -1000;
    for (auto& band : bands) {
        auto start = quant.begin() + band.begin;
        auto stop = quant.begin() + band.end;
        if (std::all_of(start, stop, [](int q) { return q == 0; })) continue;
        if (!first) scale += r.symbol(tables::spectral[11]) - 60;
        require(scale >= 0 && scale <= 255, "invalid ASF scale factor");
        double gain = tables::scale_gain[scale];
        for (int j = band.begin; j < band.end; ++j) {
            double v = gain * inverse_quant(quant[j]);
            coded[j] = v;
            band.energy += v * v;
        }
        band.energy /= band.end - band.begin;
        if (first) previous = 1.44269504 * std::log(band.energy);
        first = false;
    }
    if (r.bit()) {
        for (auto& band : bands) {
            if (band.energy > 0) {
                previous = 1.44269504 * std::log(band.energy);
                continue;
            }
            int idx = r.symbol(tables::spectral[12]);
            if (!idx) continue;
            previous += idx - 17;
            double amplitude = std::pow(2.0, 0.5 * previous);
            for (int j = band.begin; j < band.end; ++j) coded[j] = noise.next() * amplitude;
        }
    }
    pos = 0;
    for (const auto& g : groups)
        for (int j = 0; j < g.bands(); ++j) {
            int n = g.offsets[j + 1] - g.offsets[j];
            for (int w = 0; w < g.count; ++w) {
                int base = g.start + w * g.length + g.offsets[j];
                std::copy_n(coded.data() + pos, n, out.values.data() + base);
                pos += n;
            }
        }
}
}  // namespace

void decode_stereo(Bits& r, int sequence, Spectrum (&channels)[2]) {
    Noise rng(sequence);
    if (!r.bit()) {
        Layout grids[2];
        for (int ch = 0; ch < 2; ++ch) {
            require(!r.bit(), "unsupported SSF stereo frontend");
            grids[ch] = layout(r, channels[ch]);
        }
        for (int ch = 0; ch < 2; ++ch) decode_channel(r, grids[ch], rng, channels[ch]);
        return;
    }
    auto groups = layout(r, channels[0]);
    channels[1].lines = channels[0].lines;
    channels[1].windows = channels[0].windows;
    auto matrix = parse_matrix(r, groups);
    for (auto& ch : channels) decode_channel(r, groups, rng, ch);
    for (std::size_t i = 0; i < groups.size(); ++i) {
        const auto& g = groups[i];
        for (int j = 0; j < g.bands(); ++j) {
            if (!matrix[i][j].used) continue;
            double a = 0.1 * matrix[i][j].alpha;
            for (int w = 0; w < g.count; ++w) {
                int base = g.start + w * g.length;
                for (int k = base + g.offsets[j]; k < base + g.offsets[j + 1]; ++k) {
                    double u = channels[0].values[k], v = channels[1].values[k];
                    channels[0].values[k] = (1 + a) * u + v;
                    channels[1].values[k] = (1 - a) * u - v;
                }
            }
        }
    }
}
}  // namespace ac4ims::detail
