#include "aspx.h"
#include "aspx_tables.h"
#include "bitstream/aspx_huffman_tables.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <tuple>

namespace ac4ims::detail::aspx {
namespace {

Grid frequency_grid(const Config& cfg, int xover) {
    int n = (cfg.scale ? 22 : 20) - 2 * (cfg.start + cfg.stop);
    require(n > 0 && xover <= n, "invalid A-SPX frequency table");
    const int* master = (cfg.scale ? tables::master_high : tables::master_low) + 2 * cfg.start;
    Grid g;
    g.sba = master[0];
    g.sbx = master[xover];
    g.sbz = master[n];
    g.offset = 2 * cfg.start + xover;
    g.high.assign(master + xover, master + n + 1);
    g.low.push_back(g.sbx);
    for (int i = xover + 2 - ((n - xover) & 1); i <= n; i += 2) g.low.push_back(master[i]);
    int count = std::max(1, int(std::floor(cfg.noise * std::log2(double(g.sbz) / g.sbx) + 0.5)));
    require(count <= 5, "too many A-SPX noise groups");
    g.noise.push_back(g.sbx);
    int j = 0;
    for (int s = 0; s < count; ++s) {
        j += (int(g.low.size()) - 1 - j) / (count - s);
        g.noise.push_back(g.low[j]);
    }

    int target = g.sbz > 43 ? int(std::lower_bound(master, master + n + 1, 43) - master) : n;
    int msb = g.sba, usb = g.sbx;
    for (int iter = 0;; ++iter) {
        require(iter < 128, "non-convergent A-SPX patch grid");
        int k = target;
        auto odd = [&](int sb) { return (sb - 2 + g.sba) % 2; };
        while (k && master[k] > g.sba - (cfg.scale ? 4 : 2) + msb - odd(master[k])) --k;
        int sb = master[k];
        if (sb > usb) {
            int src = g.sba - odd(sb) - (sb - usb);
            require(src >= 0, "invalid A-SPX source band");
            g.patches.push_back({usb, src, sb - usb, tables::phase[usb] / tables::phase[src]});
            msb = usb = sb;
        } else
            msb = g.sbx;
        if (master[target] - sb < 3) target = n;
        if (sb == g.sbz || !k) break;
    }
    if (g.patches.size() > 1 && g.patches.back().count < 3) g.patches.pop_back();
    require(g.patches.size() <= 6, "too many A-SPX patches");
    std::bitset<64> fixed;
    fixed[g.sbx] = fixed[g.sbz] = true;
    for (const auto& p : g.patches) fixed[p.dest] = true;
    for (int edge = g.sbx; edge <= g.sbz; ++edge) {
        if (!fixed[edge] && !std::binary_search(g.low.begin(), g.low.end(), edge)) continue;
        if (g.limiter.empty() || std::log2(double(edge) / g.limiter.back()) >= 0.245)
            g.limiter.push_back(edge);
        else if (fixed[edge]) {
            if (fixed[g.limiter.back()])
                g.limiter.push_back(edge);
            else
                g.limiter.back() = edge;
        }
    }
    return g;
}

Timing framing(Bits& r, const Config& cfg, int last, bool iframe) {
    Timing t;
    int kind = 0;
    while (kind < 3 && r.bit()) ++kind;
    if (!kind) {
        t.count = 1 << r.read(cfg.env_bits + 1);
        require(t.count <= 4, "invalid FIXFIX envelope count");
        for (int i = 0; i <= t.count; ++i) t.border[i] = 32 * i / t.count;
        t.noise_mid = t.count / 2;
    } else {
        // 1 = FIXVAR, 2 = VARFIX, 3 = VARVAR. Times in QMF slots.
        int first = 0, end = 32, nl = 0, nr = 0;
        int left[3]{}, right[3]{};
        if (kind & 2) {
            first = iframe ? 2 * r.read(2) : last - 32;
            nl = r.read(2);
            for (int i = 0; i < nl; ++i) left[i] = 4 * (1 + r.read(2));
        }
        if (kind & 1) {
            end += 2 * r.read(2);
            nr = r.read(2);
            for (int i = 0; i < nr; ++i) right[i] = 4 * (1 + r.read(2));
        }
        int n = t.count = 1 + nl + nr;
        require(n <= 5 && first >= 0, "invalid variable envelope count or start");
        t.border[0] = first;
        t.border[n] = end;
        for (int i = 0; i < nl; ++i) t.border[i + 1] = t.border[i] + left[i];
        for (int i = 0; i < nr; ++i) t.border[n - i - 1] = t.border[n - i] - right[i];
        t.pointer = r.read(std::bit_width(unsigned(n + 1))) - 1;
        require(t.pointer <= n, "A-SPX pointer outside envelope");
        if (n > 1) {
            if (kind == 2)
                t.noise_mid = t.pointer < 0 ? 1 : n - 1;
            else
                t.noise_mid = t.pointer < 0 ? n - 1 : std::clamp(t.pointer, 1, n - 1);
        }
    }
    t.quant = (!kind && t.count == 1) ? 0 : cfg.quant;
    for (int i = 0; i < t.count; ++i) {
        int length = t.border[i + 1] - t.border[i];
        require(length > 0, "non-monotonic A-SPX borders");
        if (!kind && i)
            t.fine[i] = t.fine[0];
        else if (!cfg.resolution)
            t.fine[i] = r.bit();
        else
            t.fine[i] = cfg.resolution == 3 || (cfg.resolution == 2 && (i < t.pointer || length >= 12));
    }
    return t;
}

void flags(Bits& r, Flags& dest, int n) {
    for (int i = 0; i < n; ++i) dest[i] = r.bit();
}

struct Deltas {
    bool dir[2][5]{};
    Row signal[5]{}, noise[2]{};
};

// Keep quantized history separate from power values, including the exceptional
// zero first index. Temporal prediction must see the unmodified coded row.
void decode_rows(Bits& r, bool noise, bool pan, const Grid& g, const Timing& t, Deltas& d, History& h) {
    int base = (noise ? 12 : t.quant * 6) + 3 * int(pan);
    auto& prior = noise ? h.noise : h.signal;
    for (int i = 0; i < (noise ? t.noise_count() : t.count); ++i) {
        auto& row = noise ? d.noise[i] : d.signal[i];
        bool time = d.dir[noise][i];
        const auto& edges = noise ? g.noise : g.signal(t.fine[i]);
        int count = int(edges.size()) - 1;
        int acc = 0;
        for (int j = 0; j < count; ++j) {
            if (time) {
                int ref = j;
                if (!noise && t.fine[i] != h.fine) {
                    const auto& other = g.signal(h.fine);
                    ref = int(std::upper_bound(other.begin(), other.end(), edges[j]) - other.begin()) - 1;
                }
                acc = prior[ref];
            }
            int delta = r.symbol(tables::extension[base + (time ? 2 : int(j != 0))]);
            acc += delta * (pan ? 2 : 1);
            require(std::abs(acc) < 65536, "A-SPX index overflow");
            row[j] = acc;
        }
        prior = row;
        if (!noise) {
            h.fine = t.fine[i];
            if (count > 1 && !time && !row[0] && row[1] < 0) row[0] = row[1];
        }
    }
}

void dequantize(FrameControl& f, const Deltas (&d)[2], bool balance) {
    const Grid& g = *f.grid;
    for (int ch = 0; ch < 2; ++ch) {
        Control& c = f.channels[ch];
        double step = c.time.quant ? 1 : 0.5;
        const auto& level = d[balance ? 0 : ch];
        auto power = [&](double exponent, double pan) {
            double v = std::exp2(exponent + int(balance));
            if (balance) v /= 1.0 + std::exp2(ch ? pan - 12 : 12 - pan);
            require(std::isfinite(v), "non-finite A-SPX envelope");
            return v;
        };
        for (int i = 0; i < c.time.count; ++i) {
            const auto& edges = g.signal(c.time.fine[i]);
            for (int j = 0; j + 1 < int(edges.size()); ++j)
                c.signal[i][j] = power(6 + level.signal[i][j] * step, d[1].signal[i][j] * step);
        }
        for (int i = 0; i < c.time.noise_count(); ++i)
            for (int j = 0; j + 1 < int(g.noise.size()); ++j)
                c.noise[i][j] = power(6 - level.noise[i][j], d[1].noise[i][j]);
    }
}
}  // namespace

void Parser::header(Bits& r, bool iframe, FrameControl& frame) {
    if (iframe) {
        Config cfg;
        cfg.quant = r.bit();
        cfg.start = r.read(3);
        cfg.stop = r.read(2);
        cfg.scale = r.bit();
        cfg.interpolate = r.bit();
        r.skip(1);  // preflat is disabled on the IMS analytic path
        cfg.limiter = r.bit();
        cfg.noise = r.read(2);
        cfg.env_bits = r.bit();
        cfg.resolution = r.read(2);
        changed_ = std::tie(cfg.start, cfg.stop, cfg.scale) !=
                   std::tie(config_.start, config_.stop, config_.scale);
        config_ = cfg;
        configured_ = true;
    }
    require(configured_, "A-SPX needs a preceding I-frame configuration");
    auto& c = frame.compand;
    c.sync = r.bit();
    c.on[0] = r.bit();
    c.on[1] = c.sync ? c.on[0] : r.bit();
    if (!c.on[0] || !c.on[1]) c.average = r.bit();
}

void Parser::envelopes(Bits& r, bool iframe, FrameControl& f) {
    if (iframe) grid_ = std::make_shared<Grid>(frequency_grid(config_, r.read(3)));
    require(bool(grid_), "missing A-SPX crossover");
    f.grid = grid_;
    f.reset = iframe && changed_;
    f.limiter = config_.limiter;
    f.interpolate = config_.interpolate;
    auto& l = f.channels[0];
    auto& b = f.channels[1];
    l.time = framing(r, config_, history_[0].stop, iframe);
    bool balance = r.bit();
    b.time = balance ? l.time : framing(r, config_, history_[1].stop, iframe);

    Deltas d[2];
    int n = int(grid_->high.size()) - 1;
    for (int ch = 0; ch < 2; ++ch) {
        const auto& t = f.channels[ch].time;
        for (int i = 0; i < t.count; ++i) d[ch].dir[0][i] = r.bit();
        for (int i = 0; i < t.noise_count(); ++i) d[ch].dir[1][i] = r.bit();
    }
    for (int ch = 0; ch < 2; ++ch) {
        auto& c = f.channels[ch];
        auto& h = history_[ch];
        c.previous = h.mode;
        c.prior_attack = h.count && h.pointer == h.count;
        for (int j = 0; j + 1 < int(grid_->noise.size()); ++j)
            c.mode[j] = ch && balance ? l.mode[j] : r.read(2);
        h.stop = c.time.end();
        h.pointer = c.time.pointer;
        h.count = c.time.count;
        h.mode = c.mode;
    }
    for (auto& c : f.channels)
        if (r.bit()) flags(r, c.harmonic, n);
    if (r.bit())
        for (auto& c : f.channels)
            if (r.bit()) flags(r, c.fic, n);
    if (r.bit()) {
        bool copy = r.bit();
        bool left = copy || r.bit();
        bool right = !copy && r.bit();
        if (left) flags(r, l.tic, 16);
        if (right) flags(r, b.tic, 16);
        if (copy) b.tic = l.tic;
    }
    for (int noise = 0; noise < 2; ++noise)
        for (int ch = 0; ch < 2; ++ch)
            decode_rows(r, noise != 0, ch && balance, *grid_, f.channels[ch].time, d[ch], history_[ch]);
    dequantize(f, d, balance);
}
}  // namespace ac4ims::detail::aspx
