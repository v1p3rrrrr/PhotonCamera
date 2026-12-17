//
// Created by eszdman on 21.11.2026.
//

#include "BurstPipeline.hpp"
#include "framework/kompute/ComputeContext.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace photon::esd4d {
namespace {
class NormalizeFrames final : public BurstNode {
    void run(BurstState&) override;
};

Geometry validateInputs(const BurstOptions& options, const std::vector<BurstFrame>& frames) {
#if ESD4D_FLOWNET
    if (options.tunables.alignerSelect == AlignerSelect::flownet && !options.tunables.gyroOnly && !options.motion)
        throw std::invalid_argument("FlowNet alignment requires a motion provider");
#endif
    const auto& sensor = options.sensor;
    const auto geometry = geometryFor(sensor);
    if (frames.empty() || !std::isfinite(sensor.white) || !std::isfinite(options.sensorNoise.s) ||
        options.sensorNoise.s < 0 || !std::isfinite(options.sensorNoise.o) || options.sensorNoise.o < 0)
        throw std::invalid_argument("Invalid burst or sensor noise model");
    if (!std::all_of(sensor.black.begin(), sensor.black.end(),
                     [&](float b) { return std::isfinite(b) && b < sensor.white; }) ||
        !std::isfinite(std::exp2(options.mergeStrength)) ||
        !std::isfinite(options.tunables.noiseMpy) || options.tunables.noiseMpy < 0)
        throw std::invalid_argument("Invalid sensor levels or merge settings");
    return geometry;
}
} // namespace

void NormalizeFrames::run(BurstState& state) {
    const auto& options = state.options;
    auto& frames = state.frames;
    const auto geometry = validateInputs(options, frames);
    const bool streamAlternates = state.useHalide;
    const auto raw10Bytes = (uint64_t(options.sensor.width) * options.sensor.height * 10 + 7) / 8;
    std::vector<std::size_t> work;
    work.reserve(frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        if (!std::isfinite(frame.layerMultiplier) || frame.layerMultiplier <= 0 ||
            !std::isfinite(frame.exposure()))
            throw std::invalid_argument("Invalid exposure multiplier");
        if (!frame.packedRaw10.empty()) {
            // The detector and alignment worker can read the same packed alternates.
            if (frame.packedRaw10.size() < raw10Bytes)
                throw std::invalid_argument("Invalid packed RAW10 plane");
            if (!streamAlternates || i == 0) work.push_back(i);
        } else {
            work.push_back(i);
        }
    }

    auto processOne = [&](std::size_t idx) {
        auto& frame = frames[idx];
        if (!frame.packedRaw10.empty()) {
            frame.useDecodedRaw10(frame.unpackRaw10(options.sensor));
        } else {
            normalizeBayer(options.sensor, frame.pixels, frame.format);
            frame.format = SampleFormat::NormalizedF16;
        }
    };

    const unsigned hw = std::thread::hardware_concurrency();
    const std::size_t workerCount = std::min<std::size_t>(work.size(), std::clamp(hw, 1u, 4u));
    if (workerCount <= 1) {
        for (std::size_t idx : work) processOne(idx);
    } else {
        std::atomic<std::size_t> next{0};
        std::mutex errorMutex;
        std::exception_ptr error;
        auto runWorker = [&] {
            while (true) {
                const std::size_t pos = next.fetch_add(1, std::memory_order_relaxed);
                if (pos >= work.size()) break;
                try {
                    processOne(work[pos]);
                } catch (...) {
                    std::lock_guard<std::mutex> lock(errorMutex);
                    if (!error) error = std::current_exception();
                    next.store(work.size(), std::memory_order_relaxed);
                    break;
                }
            }
        };
        std::vector<std::thread> threads;
        threads.reserve(workerCount - 1);
        try {
            for (std::size_t t = 1; t < workerCount; ++t) threads.emplace_back(runWorker);
        } catch (...) {
            next.store(work.size(), std::memory_order_relaxed);
            for (auto& t : threads) t.join();
            throw;
        }
        runWorker();
        for (auto& t : threads) t.join();
        if (error) std::rethrow_exception(error);
    }

    checkMergeLimits(state.context, geometry, options.tunables.mergeType != MergeType::current);
    state.result.geometry = geometry;
}

PHOTON_NODE(NormalizeFrames, ());
} // namespace photon::esd4d
