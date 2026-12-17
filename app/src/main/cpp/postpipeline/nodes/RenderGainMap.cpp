//
// Created by eszdman on 21.11.2026.
//

#include "postpipeline/PostGraph.hpp"
#include "Histogram.hpp"
#include "hdr_gainmap.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace photon::post {
using namespace shaders;

namespace {
class RenderGainMap final : public PostNode {
  public:
    RenderGainMap(float scale, SdrReadback& output) : scale_(scale), output_(output) {}

  private:
    float scale_;
    SdrReadback& output_;
    void run(PostState&) override;
};

float median(const uint32_t* bins) {
    auto total = std::accumulate(bins, bins + 256, uint64_t(0));
    if (!total) return 0;
    auto left = total / 2;
    for (int i = 255; i >= 0; --i) {
        if (left < bins[i]) return float((i + 1 - double(left) / bins[i]) / 255.);
        left -= bins[i];
    }
    return 1;
}
} // namespace

void RenderGainMap::run(PostState& s) {
    if (!(scale_ > 0) || !std::isfinite(scale_)) throw std::invalid_argument("Invalid HDR gain map scale");
    const auto& base = s.displayOutput;
    const auto counts = gainmapHistogram(s);
    float mid = std::clamp(median(counts.data()), 0.f, 1.f);
    float linear = mid <= .04045f ? mid / 12.92f : std::pow((mid + .055f) / 1.055f, 2.4f);
    auto program = s.passes.useProgram<hdr_gainmap>();
    program.setVar(hdr_gainmap::uAnchor, linear / std::max(.0001f, median(counts.data() + 256)));
    program.setVar(hdr_gainmap::uScale, scale_);
    program.setVar(hdr_gainmap::uDown, 1);
    program.setVar(hdr_gainmap::uEps, 1.f / 64);
    const auto output = s.sdr(base.size);
    program.bindInputs(hdr_gainmap::InputBuffer(base), hdr_gainmap::LBuffer(s.sceneLuma)).writeTo(output);
    auto readback = s.readbackSdr(output, false);
    output_ = {base.size, std::shared_ptr<const uint32_t>(readback, readback->data())};
}

PHOTON_NODE(RenderGainMap, (float, SdrReadback&));
} // namespace photon::post
