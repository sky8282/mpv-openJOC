#include "aspx.h"
#include "renderer.h"
#include <algorithm>
#include <utility>

namespace ac4ims {
using namespace detail;

namespace {
constexpr int hybrid_delay = 6 * 64;

// The hybrid filter bank delays the binaural path by six slots. Synthesize
// directly after the saved tail so alignment only copies those six slots.
struct DirectPair {
    Synthesis synthesis[2];
    std::array<Sample, frame_size + hybrid_delay> pcm{};

    void process(const Stereo& q) {
        std::copy_n(pcm.begin() + frame_size, hybrid_delay, pcm.begin());
        auto out = std::span(pcm).last<frame_size>();
        for (int ch = 0; ch < 2; ++ch) synthesis[ch].process(q[ch], ch, out);
    }
};
}  // namespace

struct Decoder::Impl {
    int bands;
    bool drained = false;
    Analysis analysis[2];
    aspx::Parser parser;
    aspx::Timeline timeline;
    std::unique_ptr<Renderer> renderer;
    std::unique_ptr<DirectPair> direct;
    Synthesis synthesis[2];
    Stereo q;
    Block buffer;

    Impl(int count, Output output, std::unique_ptr<Renderer> phones)
        : bands(count), renderer(std::move(phones)) {
        require(bands >= 1 && bands <= 64, "expected 1..64 synthesis bands");
        if (output == Output::paired) {
            require(bool(renderer), "paired output requires a headphone profile");
            direct = std::make_unique<DirectPair>();
        }
    }
    void limit() {
        if (bands == 64) return;
        for (auto& channel : q)
            for (auto& slot : channel) std::fill(slot.begin() + bands, slot.end(), Complex{});
    }
    void process(Frame* frame, Block& out, bool synthesize = true) {
        require(!drained, "decoder already drained");
        aspx::FrameControl control;
        Spectrum pair[2];
        int mode = 0;
        if (frame) {
            auto& r = frame->audio;
            mode = r.read(2);
            require(mode <= 1, "unsupported A-CPL stereo mode");
            if (mode) parser.header(r, frame->iframe, control);
            decode_stereo(r, frame->sequence, pair);
            if (mode) parser.envelopes(r, frame->iframe, control);
        } else
            drained = true;
        out.stereo_codec_mode = mode;
        out.fill_bits = frame ? frame->audio.left() : 0;
        for (int ch = 0; ch < 2; ++ch)
            analysis[ch].process(frame ? &pair[ch] : nullptr, control.grid ? control.grid->sbx : 64, q[ch]);
        timeline.process(q, std::move(control));
        limit();
        if (synthesize && direct) direct->process(q);
        if (renderer) {
            renderer->process(q, frame);
            if (synthesize) limit();
        }
        if (synthesize)
            for (int ch = 0; ch < 2; ++ch) synthesis[ch].process(q[ch], ch, out.pcm);
    }
    PcmView view(std::size_t count) const {
        auto main = std::span(buffer.pcm).first(count);
        if (!renderer) return {main, {}};
        if (!direct) return {{}, main};
        return {std::span(direct->pcm).first(count), main};
    }
};

// A point is recorded immediately before its next access unit. No bit
// readers, output views or packet storage are retained. The parser shares
// only immutable grids. The renderer owns the full, unrounded feedback loop.
struct Decoder::Checkpoint {
    AnalysisHistory analysis[2];
    aspx::Parser parser;
    aspx::Timeline::Snapshot timeline;
    Synthesis synthesis[2];
    std::unique_ptr<Renderer> renderer;
    struct Direct {
        Synthesis synthesis[2];
        std::array<Sample, hybrid_delay> tail;
    };
    std::unique_ptr<Direct> direct;
};

std::shared_ptr<const Decoder::Checkpoint> Decoder::checkpoint() const {
    const auto& d = *impl_;
    auto point = std::make_shared<Checkpoint>();
    for (int ch = 0; ch < 2; ++ch) {
        point->analysis[ch] = d.analysis[ch];
        point->synthesis[ch] = d.synthesis[ch];
    }
    point->parser = d.parser;
    d.timeline.save(point->timeline);
    if (d.renderer) point->renderer = std::make_unique<Renderer>(*d.renderer);
    if (d.direct) {
        point->direct = std::make_unique<Checkpoint::Direct>();
        std::copy_n(d.direct->synthesis, 2, point->direct->synthesis);
        std::copy_n(d.direct->pcm.begin() + frame_size, hybrid_delay, point->direct->tail.begin());
    }
    return point;
}

void Decoder::restore(const Checkpoint& point) {
    auto& d = *impl_;
    d.drained = false;
    for (int ch = 0; ch < 2; ++ch) {
        static_cast<AnalysisHistory&>(d.analysis[ch]) = point.analysis[ch];
        d.synthesis[ch] = point.synthesis[ch];
    }
    d.parser = point.parser;
    d.timeline.restore(point.timeline);
    if (d.renderer) *d.renderer = *point.renderer;
    if (d.direct) {
        std::copy_n(point.direct->synthesis, 2, d.direct->synthesis);
        std::copy_n(point.direct->tail.begin(), hybrid_delay, d.direct->pcm.begin() + frame_size);
    }
}

void Decoder::advance(std::span<const std::uint8_t> packet) {
    auto frame = parse_frame(unwrap(packet));
    impl_->process(&frame, impl_->buffer, false);
}

Decoder::Decoder(const Options& opts, Output output) {
    std::unique_ptr<Renderer> phones;
    if (!opts.headphones.empty()) phones = std::make_unique<Renderer>(load_room(opts.headphones));
    impl_ = std::make_unique<Impl>(opts.bands, output, std::move(phones));
}
Decoder::~Decoder() = default;
Decoder::Decoder(Decoder&&) noexcept = default;
Decoder& Decoder::operator=(Decoder&&) noexcept = default;
int Decoder::delay_samples() const { return 352 + 6 * 64 + (impl_->renderer ? hybrid_delay : 0); }

void Decoder::reset() {
    auto output = impl_->direct ? Output::paired : Output::single;
    std::unique_ptr<Renderer> phones;
    if (impl_->renderer) phones = std::make_unique<Renderer>(impl_->renderer->room());
    impl_ = std::make_unique<Impl>(impl_->bands, output, std::move(phones));
}

Block Decoder::decode_frame(std::span<const std::uint8_t> packet) {
    auto frame = parse_frame(unwrap(packet));
    Block block;
    impl_->process(&frame, block);
    return block;
}

std::vector<Sample> Decoder::drain() {
    impl_->process(nullptr, impl_->buffer);
    const auto& pcm = impl_->buffer.pcm;
    return {pcm.begin(), pcm.begin() + delay_samples()};
}

PcmView Decoder::decode_view(std::span<const std::uint8_t> packet) {
    auto frame = parse_frame(unwrap(packet));
    impl_->process(&frame, impl_->buffer);
    return impl_->view(frame_size);
}

PcmView Decoder::drain_view() {
    impl_->process(nullptr, impl_->buffer);
    return impl_->view(delay_samples());
}
}  // namespace ac4ims
