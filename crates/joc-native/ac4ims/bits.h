#pragma once
#include "table_types.h"
#include <optional>
#include <stdexcept>

namespace ac4ims::detail {

using Bytes = std::span<const std::uint8_t>;

inline void require(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}

// All sub-readers retain the absolute bit offset (EMDF may be unaligned).
class Bits {
    Bytes data_;
    std::size_t pos_ = 0, end_;

public:
    explicit Bits(Bytes data) : data_(data) {
        require(data.size() <= SIZE_MAX / 8, "bitstream too large");
        end_ = 8 * data.size();
    }
    std::size_t left() const { return end_ - pos_; }

    void skip(std::size_t n) {
        require(n <= left(), "truncated bitstream");
        pos_ += n;
    }
    void align() { skip((8 - (pos_ & 7)) & 7); }
    Bits take(std::size_t n) {
        Bits child = *this;
        skip(n);
        child.end_ = pos_;
        return child;
    }
    Bits take_bytes(std::uint64_t n) {
        require(n <= left() / 8, "truncated bitstream");
        return take(static_cast<std::size_t>(n) * 8);
    }
    int bit() {
        require(pos_ < end_, "unexpected end of bitstream");
        auto p = pos_++;
        return (data_[p >> 3] >> (7 - (p & 7))) & 1;
    }
    int read(int n) {
        require(n >= 0 && n <= 30 && std::size_t(n) <= left(), "truncated field");
        int value = 0;
        while (n) {
            int avail = 8 - int(pos_ & 7);
            int take = n < avail ? n : avail;
            value = (value << take) | ((data_[pos_ >> 3] >> (avail - take)) & ((1 << take) - 1));
            pos_ += take;
            n -= take;
        }
        return value;
    }
    std::size_t variable(int n) {
        std::size_t value = 0;
        for (;;) {
            require(value <= (0x7fffffffu >> n), "variable field overflow");
            value = (value << n) + read(n);
            if (!bit()) return value;
            ++value;
        }
    }
    std::size_t escaped(int width, int more) {
        auto v = read(width);
        return v == (1 << width) - 1 ? v + variable(more) : v;
    }
    int symbol(Book b) {
        int edge = 0;
        do {
            edge = b.edges[edge][bit()];
            require(edge != 0, "invalid prefix code");
        } while (edge > 0);
        return ~edge - b.bias;
    }
};

struct Frame {
    int sequence;
    bool iframe;
    Bits audio, metadata;
};
Frame parse_frame(Bytes raw);
std::optional<Bits> ims_payload(Bits metadata);
std::size_t sync_size(Bytes header);
Bytes unwrap(Bytes packet);

}  // namespace ac4ims::detail
