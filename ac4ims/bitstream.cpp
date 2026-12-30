#include "bits.h"
#include "bitstream/ac4_tables.h"
#include <algorithm>

namespace ac4ims::detail {
namespace {
void emdf_info(Bits& r, std::size_t& highest) {
    r.escaped(2, 2);
    r.escaped(3, 3);
    if (r.bit()) highest = std::max(highest, r.escaped(2, 2));
    int first = r.read(2);
    int second = r.read(2);
    r.skip(8 * (tables::emdf_skip[first] + tables::emdf_skip[second]));
}

int channel_mode(Bits& r) {
    if (!r.bit()) return 0;
    if (!r.bit()) return 1;
    if (!r.bit()) return 2 + r.bit();
    if (!r.bit()) return 4;
    int v = r.read(3);
    if (v < 6) return 5 + v;
    if (v == 6) return 11 + r.bit();
    v = r.read(2);
    require(v != 3, "reserved channel mode");
    return 13 + v;
}

void content_type(Bits& r) {
    if (!r.bit()) return;
    r.skip(3);
    if (r.bit()) {
        if (r.bit())
            r.skip(17);
        else
            r.skip(8 * r.read(6));
    }
}
}  // namespace

std::size_t sync_size(Bytes h) {
    require(h.size() >= 4 && h[0] == 0xac && (h[1] == 0x40 || h[1] == 0x41),
            "expected a contiguous AC40/AC41 sync stream");
    int n = h[2] * 256 + h[3];
    bool extended = n == 0xffff;
    if (extended) {
        require(h.size() >= 7, "truncated 24-bit frame size");
        n = (h[4] << 16) + (h[5] << 8) + h[6];
    }
    require(n > 0, "empty AC-4 sync frame");
    return n + (extended ? 7 : 4) + 2 * (h[1] & 1);
}

Bytes unwrap(Bytes packet) {
    if (packet.size() < 2 || packet[0] != 0xac || (packet[1] & 0xfe) != 0x40) return packet;
    require(packet.size() == sync_size(packet), "invalid sync frame size");
    if (packet[1] == 0x41) {
        unsigned crc = 0;
        for (auto b : packet.subspan(2)) crc = ((crc << 8) & 0xffff) ^ tables::crc16[(crc >> 8) ^ b];
        require(crc == 0, "AC-4 CRC-16 mismatch");
        packet = packet.first(packet.size() - 2);
    }
    return packet.subspan(packet[2] == 255 && packet[3] == 255 ? 7 : 4);
}

Frame parse_frame(Bytes raw) {
    Bits r(raw);
    require(r.read(2) == 2, "expected AC-4 bitstream version 2");
    int sequence = r.read(10);
    if (r.bit() && r.read(3)) r.skip(2);
    require(r.read(5) == 0x1d, "expected 48 kHz, frame rate index 13");
    r.skip(1);  // global I-frame flag, distinct from audio_ndot
    require(r.bit(), "expected one IMS presentation");
    std::size_t base = r.bit() ? 1 + r.escaped(5, 3) : 0;
    if (r.bit()) {
        r.skip(16);
        if (r.bit()) r.skip(128);
    }

    require(r.read(4) == 0b1110, "expected one group, presentation version 2");
    r.skip(3);
    if (r.bit()) r.variable(2);
    std::size_t highest = 0;
    emdf_info(r, highest);
    if (r.bit()) r.skip(1);
    auto group = r.escaped(3, 2);
    require(group < 256 && !r.bit(), "invalid group or pre-virtualized presentation");
    r.skip(1);
    require(!r.bit(), "alternative IMS presentation");
    r.skip(1);
    auto presentation = r.escaped(2, 2);
    highest = std::max(highest, presentation);

    bool iframe = false;
    std::size_t audio = 0;
    for (std::size_t gi = 0; gi <= group; ++gi) {
        bool present = r.bit();
        bool hsf = r.bit();
        auto count = r.bit() ? 1 : r.escaped(2, 2) + 2;
        require(count <= 64 && r.bit(), "expected a channel-coded substream group");
        if (gi == group) require(present && !hsf && count == 1, "expected one IMS pair, no HSF");
        for (std::size_t i = 0; i < count; ++i) {
            int mode = channel_mode(r);
            if (gi == group) require(mode == 5 || mode == 6, "expected IMS channel mode");
            if (mode >= 11 && mode <= 14) r.skip(4);
            require(!r.bit(), "unsupported sample rate multiplier");
            if (r.bit() && (r.read(3) & 1)) r.skip(2);
            if (mode >= 7 && mode <= 10) r.skip(1);
            iframe = r.bit();
            if (present) {
                audio = r.escaped(2, 2);
                highest = std::max(highest, audio);
                if (hsf) highest = std::max(highest, r.escaped(2, 2));
            }
        }
        content_type(r);
    }

    auto count = std::size_t(r.read(2));
    if (!count) count = r.variable(2) + 4;
    require(audio != presentation && highest < count, "invalid IMS substream index");
    // Extended lengths can exceed size_t on 32-bit players. Validate the
    // byte counts against the containing frame before converting to bits.
    std::uint64_t start = 0, size = 0, total = base;
    for (std::size_t i = 0; i < count; ++i) {
        bool more = r.bit();
        std::uint64_t n = r.read(10);
        if (more) n += std::uint64_t(r.variable(2)) << 10;
        if (i == audio) {
            start = total;
            size = n;
        }
        total += n;
        require(total <= raw.size(), "substreams overrun frame");
    }
    r.align();
    require(total <= r.left() / 8, "substreams overrun payload");
    r.skip(8 * static_cast<std::size_t>(start));
    auto sub = r.take_bytes(size);
    std::uint64_t len = sub.read(15);
    if (sub.bit()) len += std::uint64_t(sub.variable(7)) << 15;
    auto body = sub.take_bytes(len);
    return {sequence, iframe, body, sub};
}

std::optional<Bits> ims_payload(Bits r) {
    if (r.bit()) {
        if (r.bit()) {
            r.skip(8);
            require(!r.bit(), "extended substream loudness");
        }
        if (r.bit()) r.skip(5);
        if (r.bit()) r.skip(1);
    }
    if (r.bit()) {
        if (r.bit()) r.skip(2);
        if (r.bit()) r.skip(18);
    }
    if (r.bit())
        for (int i = 0; i < 2; ++i)
            if (r.bit()) r.skip(1);
    if (r.bit()) r.skip(4);
    std::uint64_t tools = r.read(7);
    if (r.bit()) tools += std::uint64_t(r.variable(3)) << 7;
    // The IMS substream can carry dialogue enhancement before the EMDF
    // payloads (TS 103 190-2, 6.2.7.1). It is not applied to either output.
    // The length is in bits and excludes the following EMDF presence flag.
    require(tools > 0 && tools < r.left(), "invalid tools metadata size");
    auto tool_data = r.take(static_cast<std::size_t>(tools));
    require(!tool_data.bit() || tool_data.left(), "truncated dialogue enhancement");
    std::optional<Bits> update;
    if (r.bit()) {
        while (auto id = r.escaped(5, 5)) {
            bool offset = r.bit();
            if (offset) r.variable(11);
            if (r.bit()) r.variable(11);
            if (r.bit()) r.variable(2);
            if (r.bit()) r.skip(8);
            if (!r.bit()) {
                bool aligned = !offset && r.bit();
                if (aligned) r.skip(2);
                if (offset || aligned) r.skip(7);
            }
            auto item = r.take_bytes(r.variable(8));
            if (id == 18) {
                require(!update, "multiple IMS updates in one frame");
                update = item;
            }
        }
    }
    r.align();
    require(!r.left(), "trailing bytes in audio metadata");
    return update;
}
}  // namespace ac4ims::detail
