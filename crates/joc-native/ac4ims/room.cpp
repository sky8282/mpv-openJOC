#include "renderer.h"
#include "ims_tables.h"
#include "foundation/mini_json.h"
#include <algorithm>
#include <bit>
#include <charconv>
#include <cmath>
#include <fstream>
#include <mutex>
#include <optional>

namespace ac4ims::detail {
namespace {

std::mutex g_ref_room_mutex;
std::optional<Room> g_ref_room;

std::vector<int> coefficients(std::string text) {
    if (text.starts_with("\xef\xbb\xbf")) text.erase(0, 3);
    for (const char* name : {"personalized_hrtf", "virtualizer_parameters", "rosella_coefficients"}) {
        std::vector<json::Member> members;
        require(json::parse_object(text, &members, nullptr), "invalid Rosella JSON");
        auto field = json::find(members, name);
        require(field && !field->is_string, "missing Rosella model data");
        text = field->raw;
    }
    require(text.size() >= 2 && text.front() == '[' && text.back() == ']',
            "expected Rosella coefficient array");
    const char* p = text.data() + 1;
    const char* end = text.data() + text.size() - 1;
    auto skip = [&] {
        while (p != end && (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t')) ++p;
    };
    std::vector<int> lanes;
    lanes.reserve(15691);
    while (true) {
        skip();
        int value;
        auto [last, ec] = std::from_chars(p, end, value);
        require(ec == std::errc{}, "expected signed 32-bit Rosella lanes");
        lanes.push_back(value);
        p = last;
        skip();
        if (p == end) break;
        require(*p++ == ',', "invalid Rosella lane separator");
    }
    return lanes;
}

Room rosella(const std::vector<int>& a) {
    auto word = [&](std::size_t i) { return a[i] & 0xffff; };
    require(a.size() >= 13 && word(0) == 0x7072 && word(2) == 1 && word(3) == 1 && word(4) == 0,
            "expected Rosella rp tables A and B");
    require(word(5) == 64 && word(6) == 3 && word(10) == 20 && word(12) == 36,
            "unsupported Rosella dimensions");
    int extra = word(7), b = 1834 + extra * 171;
    require(a.size() == std::size_t(b + 20 + 380 * 36 + word(11) + 79 + 67),
            "truncated or padded Rosella model");
    int checksum = 0xa569;
    for (std::size_t i = 2; i < a.size(); ++i) checksum ^= word(i);
    require(checksum == word(1), "invalid Rosella checksum");
    require(word(b) == 24000, "expected 48 kHz room");
    for (int j = 1834; j < 1834 + extra; ++j) require(word(j) <= 25, "invalid extra room delay");
    for (int j = 1834 + extra; j < b; ++j) require(a[j] == 0, "unsupported nonzero extra room taps");
    Room room;
    room.predelay = word(1049);
    require(a[20] == 0 && room.predelay >= 1 && room.predelay <= 25, "unsupported room topology");
    for (int j = 0; j < 3; ++j) {
        room.allpass[j] = a[17 + j] / 32768.0;
        require(word(14 + j) == j + 1 && std::abs(room.allpass[j]) < 1, "invalid all-pass parameters");
    }
    for (int j = 0; j < 4; ++j) {
        require(word(1045 + j) == tables::feedback_delays[j], "unsupported feedback delay");
        for (int i = 0; i < 4; ++i) {
            int value = std::popcount(unsigned(i & j)) % 2 ? -16384 : 16384;
            require(a[1562 + 4 * j + i] == value, "unsupported feedback matrix");
        }
    }
    auto lanes = std::span(a);
    set_filters(room, lanes.subspan(21, 1024), lanes.subspan(1050, 512), lanes.subspan(1578, 256));
    const std::size_t tb_base = std::size_t(b + 20);
    constexpr std::size_t kBandStride = 36 * 2;
    constexpr std::size_t kEar0Off = 1323 * 2;
    constexpr std::size_t kEar1Off = 4095 * 2;
    constexpr std::size_t kEarSpan = 77 * kBandStride;
    if (tb_base + kEar1Off + kEarSpan <= a.size()) {
        const std::size_t ear_offs[2] = {tb_base + kEar0Off, tb_base + kEar1Off};
        for (int e = 0; e < 2; ++e) {
            for (int band = 0; band < 77; ++band) {
                std::size_t row = ear_offs[e] + std::size_t(band) * kBandStride;
                double sum_sq = 0.0;
                Complex taps[4]{};
                for (int ch = 0; ch < 36; ++ch) {
                    double re = a[row + std::size_t(ch) * 2] / 16384.0;
                    double im = a[row + std::size_t(ch) * 2 + 1] / 16384.0;
                    sum_sq += re * re + im * im;
                    if (band < 64) {
                        double sign = ((ch / 4) & 1) ? -1.0 : 1.0;
                        taps[ch & 3] += Complex(re, im) * sign;
                    }
                }
                room.table_b_mag[e][band] = std::sqrt(sum_sq / 36.0);
                if (band < 64) {
                    for (int j = 0; j < 4; ++j) {
                        room.table_b_room_output[e][j][band] = taps[j] / 9.0;
                    }
                }
            }
        }
        room.has_table_b = true;
    }
    return room;
}
}

void set_filters(Room& room, std::span<const int> weights, std::span<const int> damping,
                 std::span<const int> gains) {
    require(weights.size() == 1024 && damping.size() == 512 && gains.size() == 256,
            "invalid room filter dimensions");
    auto q15 = [](int v) {
        require(v >= -32768 && v <= 32767, "room coefficient outside signed Q15");
        return v / 32768.0;
    };
    for (int j = 0; j < 4; ++j) {
        for (int k = 0; k < 64; ++k) {
            int ix = 4 * k + j, d = 2 * ix;
            room.damping[j][k] = {q15(damping[d]), q15(damping[d + 1])};
            require(std::abs(room.damping[j][k]) < 1, "feedback must be contractive");
            for (int e = 0; e < 2; ++e) {
                int h = 4 * ix + 2 * e;
                room.output[e][j][k] = Complex(q15(weights[h]), q15(weights[h + 1])) * q15(gains[ix]);
            }
        }
    }
}

void set_reference_room_memory(std::string_view data) {
    if (data.empty()) return;
    {
        std::lock_guard lock(g_ref_room_mutex);
        if (g_ref_room.has_value()) return;
    }
    try {
        Room parsed = load_room_memory(data);
        if (parsed.has_table_b) {
            std::lock_guard lock(g_ref_room_mutex);
            if (!g_ref_room.has_value()) {
                g_ref_room = std::move(parsed);
            }
        }
    } catch (...) {
    }
}

const Room* reference_room() {
    std::lock_guard lock(g_ref_room_mutex);
    return g_ref_room.has_value() ? &(*g_ref_room) : nullptr;
}

Room load_room_memory(std::string_view data) {
    require(!data.empty() && data.size() <= 64 * 1024 * 1024, "invalid headphone profile size");
    if (data.starts_with("PK")) return npz_room(data);
    return rosella(coefficients(std::string(data)));
}

Room load_room(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    require(bool(input), "cannot open headphone profile");
    auto size = input.tellg();
    require(size > 0 && size <= 64 * 1024 * 1024, "invalid headphone profile size");
    std::string data(std::size_t(size), '\0');
    input.seekg(0);
    require(bool(input.read(data.data(), size)), "truncated headphone profile");
    if (data.starts_with("PK")) return npz_room(data);
    return rosella(coefficients(std::move(data)));
}
}  // namespace ac4ims::detail
