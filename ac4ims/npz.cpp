// Read just the four data-only NumPy arrays used by the IMS room model.
// Never extract files from the archive or interpret Python objects.
#include "renderer.h"
#include <algorithm>
#include <array>
#include <bit>
#include <string_view>
#ifdef AC4IMS_ZLIB
#include <zlib.h>
#endif

namespace ac4ims::detail {
namespace {
using View = std::string_view;

View slice(View s, std::size_t pos, std::size_t n) {
    require(pos <= s.size() && n <= s.size() - pos, "truncated NPZ profile");
    return s.substr(pos, n);
}

unsigned number(View s, std::size_t pos, int n = 2) {
    unsigned result = 0;
    for (int i = n - 1; i >= 0; --i) result = (result << 8) | std::uint8_t(slice(s, pos + i, 1)[0]);
    return result;
}

std::string unpack(View packed, unsigned method, unsigned size, unsigned checksum) {
    require(size <= 65536, "oversized NPZ array");
    std::string data;
    if (method == 0) {
        require(packed.size() == size, "bad stored array length");
        data = packed;
    } else {
        require(method == 8, "unsupported NPZ compression");
#ifdef AC4IMS_ZLIB
        data.resize(size);
        z_stream z{};
        z.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(packed.data()));
        z.avail_in = static_cast<unsigned>(packed.size());
        z.next_out = reinterpret_cast<Bytef*>(data.data());
        z.avail_out = size;
        require(inflateInit2(&z, -MAX_WBITS) == Z_OK, "cannot initialize zlib");
        int status = inflate(&z, Z_FINISH);
        inflateEnd(&z);
        require(status == Z_STREAM_END && z.total_out == size && z.total_in == packed.size(),
                "invalid compressed NPZ array");
#else
        throw std::runtime_error("compressed NPZ requires a build with zlib");
#endif
    }
    unsigned crc = 0xffffffff;
    for (unsigned char c : data) {
        crc ^= c;
        for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ (crc & 1 ? 0xedb88320 : 0);
    }
    require(~crc == checksum, "invalid NPZ array checksum");
    return data;
}

std::array<std::string, 4> arrays(View s) {
    auto end = s.rfind("PK\x05\x06");
    require(end != View::npos && s.size() - end >= 22, "missing NPZ directory");
    std::size_t pos = number(s, end + 16, 4);
    auto count = number(s, end + 10);
    constexpr View names[]{"profile.npy", "weights.npy", "damping.npy", "gain.npy"};
    std::array<std::string, 4> result;
    for (unsigned i = 0; i < count; ++i) {
        auto header = slice(s, pos, 46);
        require(header.starts_with("PK\x01\x02"), "invalid NPZ directory");
        auto name = slice(s, pos + 46, number(header, 28));
        pos += 46 + name.size() + number(header, 30) + number(header, 32);
        auto entry = std::find(std::begin(names), std::end(names), name);
        if (entry == std::end(names)) continue;
        auto& dest = result[entry - names];
        require(dest.empty() && !(number(header, 8) & 1), "duplicate or encrypted NPZ array");
        std::size_t offset = number(header, 42, 4);
        auto local = slice(s, offset, 30);
        require(local.starts_with("PK\x03\x04"), "invalid NPZ local header");
        offset += 30 + number(local, 26) + number(local, 28);
        dest = unpack(slice(s, offset, number(header, 20, 4)), number(header, 10), number(header, 24, 4),
                      number(header, 16, 4));
    }
    return result;
}

View npy(View data, const std::string& dtype, const std::string& shape, bool& column_major) {
    require(data.size() >= 10 && data.starts_with("\x93NUMPY") && data[6] >= 1 && data[6] <= 3,
            "missing or invalid NPY array");
    int width = data[6] == 1 ? 2 : 4;
    auto len = number(data, 8, width);
    std::string header(slice(data, 8 + width, len));
    std::erase_if(header, [](char c) { return c == ' ' || c == '\n'; });
    auto matches = [&](std::string order) {
        return header == "{'descr':'" + dtype + "','fortran_order':" + order + ",'shape':" + shape + ",}";
    };
    column_major = matches("True");
    require(column_major || matches("False"), "invalid IMS array type or shape");
    return data.substr(8 + width + len);
}

std::vector<int> q15(View data, std::initializer_list<int> dims) {
    std::string shape = "(";
    int n = 1;
    for (int d : dims) {
        if (n != 1) shape += ',';
        shape += std::to_string(d);
        n *= d;
    }
    bool column_major;
    auto raw = npy(data, "<i2", shape + ")", column_major);
    require(raw.size() == 2u * n, "wrong IMS array length");
    std::vector<int> values(n);
    for (int i = 0; i < n; ++i) {
        int offset = i;
        if (column_major) {
            int step = n, stride = 1;
            offset = 0;
            for (int d : dims) {
                step /= d;
                offset += ((i / step) % d) * stride;
                stride *= d;
            }
        }
        values[i] = std::bit_cast<std::int16_t>(std::uint16_t(number(raw, 2 * offset)));
    }
    return values;
}
}  // namespace

Room npz_room(std::string_view data) {
    auto a = arrays(data);
    constexpr View name = "ims-room-48000-2048-v1";
    bool order;
    auto profile = npy(a[0], "<U" + std::to_string(name.size()), "()", order);
    require(profile.size() == 4 * name.size(), "invalid room profile ID");
    for (std::size_t i = 0; i < name.size(); ++i)
        require(number(profile, 4 * i, 4) == unsigned(name[i]), "unknown room profile ID");
    auto weights = q15(a[1], {64, 4, 2, 2});
    auto damping = q15(a[2], {64, 4, 2});
    auto gain = q15(a[3], {64, 4});
    Room result;
    set_filters(result, weights, damping, gain);
    return result;
}
}  // namespace ac4ims::detail
