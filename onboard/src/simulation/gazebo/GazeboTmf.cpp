#include "simulation/gazebo/GazeboTmf.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string_view>

#include "perception/tof/TmfInputContract.hpp"

namespace boomBirds {
namespace {

void appendLittle(std::vector<std::uint8_t>& bytes, std::uint64_t value, unsigned int count) {
    for (unsigned int i = 0; i < count; ++i) {
        bytes.push_back(static_cast<std::uint8_t>(value >> (8U * i)));
    }
}

}  // namespace

GazeboTmf::GazeboTmf(const config::TmfConfig& config) : geometry_(config) {
    if (geometry_.maxSlantRangeM() > 20 || geometry_.maxSlantRangeM() < 0.001) {
        throw std::invalid_argument("invalid Gazebo TMF slant range");
    }
}

std::vector<std::uint8_t> GazeboTmf::packet(std::span<const std::uint8_t> image, std::uint32_t width,
                                            std::uint32_t height, std::uint32_t step,
                                            std::uint64_t sequence) const {
    static_assert(std::endian::native == std::endian::little && sizeof(float) == 4);
    const auto n = geometry_.zonesPerSide();
    if (!sequence || width < n || height < n || step < width * sizeof(float) ||
        image.size() != static_cast<std::size_t>(step) * height ||
        std::abs(static_cast<double>(width) / height - geometry_.config().aspectRatio) > 1e-6) {
        throw std::invalid_argument("invalid Gazebo TMF raster or sequence");
    }

    using namespace tmfContractDetail;
    constexpr std::string_view version = "gazebo-axial-v1";
    const auto rangeMm = static_cast<std::uint32_t>(std::floor(geometry_.maxSlantRangeM() * 1000.0 + 1e-6));
    std::vector<std::uint8_t> bytes;
    bytes.reserve(kV1FixedHeaderBytes + version.size() + 3 * geometry_.zoneCount());
    bytes.insert(bytes.end(), kV1Magic.begin(), kV1Magic.end());
    bytes.insert(bytes.end(), {kV1Version, 0, n, 0});
    appendLittle(bytes, rangeMm, 4);
    appendLittle(bytes, sequence, 8);
    appendLittle(bytes, version.size(), 2);
    bytes.insert(bytes.end(), version.begin(), version.end());

    bool allClear = true;
    std::vector<std::uint8_t> mask(geometry_.zoneCount(), 1);
    for (std::size_t i = 0; i < mask.size(); ++i) {
        const auto x = (2 * (i % n) + 1) * width / (2 * n);
        const auto y = (2 * (i / n) + 1) * height / (2 * n);
        float axial = 0;
        std::memcpy(&axial, image.data() + y * step + x * sizeof(float), sizeof(float));
        const double slantMm = 1000.0 * axial / geometry_.axialFactor()[i];
        std::uint16_t code = 0;
        // Gazebo 深度相机远端裁剪为 +inf。近端、NaN 和零不能证明该区无障碍。
        if (!(slantMm > 0.0)) {
            mask[i] = 0;
            allClear = false;
        } else if (slantMm <= rangeMm) {
            code = static_cast<std::uint16_t>(std::max(1L, std::lround(slantMm)));
            allClear = false;
        }
        appendLittle(bytes, code, 2);
    }
    if (allClear) {
        bytes[7] = kV1FlagNoReturnConfirmed;
    }
    bytes.insert(bytes.end(), mask.begin(), mask.end());
    return bytes;
}

}  // namespace boomBirds
