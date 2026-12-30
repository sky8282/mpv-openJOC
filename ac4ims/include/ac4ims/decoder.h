#pragma once
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace ac4ims {

void set_ims_dump_path(const std::filesystem::path& path);

inline constexpr int sample_rate = 48000;
inline constexpr int frame_size = 2048;
using Sample = std::array<double, 2>;  // L, R

struct Options {
    int bands = 64;
    std::filesystem::path headphones;  // empty selects the stereo core
};

struct Block {
    std::array<Sample, frame_size> pcm;
    int stereo_codec_mode;
    std::size_t fill_bits;
};

// Single selects stereo without a profile, binaural with one. Paired needs
// a profile and provides both on the same sample clock.
enum class Output { single, paired };

struct PcmView {
    std::span<const Sample> stereo, binaural;
    std::size_t size() const { return stereo.empty() ? binaural.size() : stereo.size(); }
    bool empty() const { return size() == 0; }
};

// One instance per continuous stream. Reset or discard it after a decode error.
class Decoder {
public:
    explicit Decoder(const Options& options = {}, Output output = Output::single);
    ~Decoder();
    Decoder(Decoder&&) noexcept;
    Decoder& operator=(Decoder&&) noexcept;

    int delay_samples() const;
    // Start a new continuous stream with the same settings and loaded room.
    // Discards all history and invalidates any outstanding views.
    void reset();
    // Pass a raw_ac4_frame (MP4 sample) or a complete AC40/AC41 sync frame.
    // The owning API returns the selected pair (binaural with a profile).
    Block decode_frame(std::span<const std::uint8_t> packet);
    std::vector<Sample> drain();

    // Non-owning alternatives. Use these for paired output. Views remain
    // valid until the next decode, drain, reset or destruction.
    PcmView decode_view(std::span<const std::uint8_t> packet);
    PcmView drain_view();

private:
    friend class FileDecoder;
    struct Checkpoint;
    std::shared_ptr<const Checkpoint> checkpoint() const;
    void restore(const Checkpoint&);
    // For pre-roll only. Follow with one full frame before saving or emitting.
    void advance(std::span<const std::uint8_t> packet);

    struct Impl;
    std::unique_ptr<Impl> impl_;
};

struct FileOptions : Options {
    std::optional<std::size_t> limit;       // Decode a prefix.
    std::optional<std::size_t> max_frames;  // Reject a longer input while indexing.
    // FileDecoder retains at most this many exact frame-boundary states.
    // Set to zero for sequential playback. decode_file/decode_input never cache.
    std::size_t seek_points = 96;
};

// Pull decoder for players. All positions count samples per channel after
// delay compensation and container trimming. No whole-track PCM buffer.
class FileDecoder {
public:
    explicit FileDecoder(const std::filesystem::path& input, const FileOptions& options = {},
                         Output output = Output::single);
    ~FileDecoder();
    FileDecoder(FileDecoder&&) noexcept;
    FileDecoder& operator=(FileDecoder&&) noexcept;

    std::uint64_t sample_count() const;
    std::uint64_t position() const;
    // Empty at EOF. The next read, seek or destruction invalidates the view.
    // On failure the position is unchanged. A retry rebuilds decoder state
    // from a checkpoint or the beginning, without skipping the failed frame.
    PcmView read();
    // Sample-exact. The next read resumes at the nearest available state
    // and advances through any uncached frames. The end position is valid.
    void seek(std::uint64_t sample);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// The callback receives delay-compensated, presentation-trimmed samples.
// A span is valid for the duration of the call only.
using Sink = void (*)(void* context, std::span<const Sample> samples);
void decode_file(const std::filesystem::path& input, const FileOptions& options, Sink sink, void* context);
std::vector<Sample> decode_input(const std::filesystem::path& input, const FileOptions& options = {});

}  // namespace ac4ims
