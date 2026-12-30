#include "simulation/evaluation/MovingCrossing.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace boomBirds::evaluation {
namespace {

constexpr double kCrossingSyncToleranceS = 0.050001;

[[nodiscard]] double nearestValue(const std::vector<double>& values, double stampS) {
    std::size_t best = 0;
    double bestDistance = std::abs(values[0] - stampS);
    for (std::size_t index = 1; index < values.size(); ++index) {
        const double distance = std::abs(values[index] - stampS);
        if (distance < bestDistance) {
            best = index;
            bestDistance = distance;
        }
    }
    return values[best];
}

}  // namespace

std::vector<std::array<double, 3>> crossingTimes(const std::vector<double>& timesS,
                                                 const std::vector<MoverTripletSample>& boxesM,
                                                 const std::array<double, 2>& unit, double lengthM, double startS,
                                                 double endS, double homeX, double homeY) {
    if (timesS.size() != boxesM.size()) {
        throw std::invalid_argument("mover truth time and box arrays must have equal length");
    }
    for (const double timeS : timesS) {
        if (!std::isfinite(timeS)) {
            throw std::invalid_argument("mover truth time must be finite");
        }
    }
    for (std::size_t index = 1; index < timesS.size(); ++index) {
        if (!(timesS[index] > timesS[index - 1])) {
            throw std::invalid_argument("mover truth time must increase strictly");
        }
    }
    for (const auto& sample : boxesM) {
        for (const auto& box : sample.boxesM) {
            for (const double coordinate : box) {
                if (!std::isfinite(coordinate)) {
                    throw std::invalid_argument("mover truth position must be finite");
                }
            }
        }
    }
    if (!std::isfinite(unit[0]) || !std::isfinite(unit[1]) || !std::isfinite(lengthM) || !std::isfinite(startS) ||
        !std::isfinite(endS) || !std::isfinite(homeX) || !std::isfinite(homeY)) {
        throw std::invalid_argument("crossing geometry inputs must be finite");
    }
    if (timesS.size() < 2) {
        return {};
    }

    std::vector<std::vector<double>> groups(3);
    for (std::size_t boxIndex = 0; boxIndex < 3; ++boxIndex) {
        std::vector<double> lateral(timesS.size(), 0.0);
        std::vector<double> along(timesS.size(), 0.0);
        for (std::size_t index = 0; index < timesS.size(); ++index) {
            // offset = xyz[:, :, :2] - home[:2]; lateral = offset @ [unit_y, -unit_x]; along = offset @ unit。
            const auto& box = boxesM[index].boxesM[boxIndex];
            const double offsetX = box[0] - homeX;
            const double offsetY = box[1] - homeY;
            lateral[index] = offsetX * unit[1] - offsetY * unit[0];
            along[index] = offsetX * unit[0] + offsetY * unit[1];
        }
        for (std::size_t index = 0; index + 1 < timesS.size(); ++index) {
            if (std::signbit(lateral[index]) == std::signbit(lateral[index + 1])) {
                continue;
            }
            const double fraction = lateral[index] / (lateral[index] - lateral[index + 1]);
            const double crossingS = timesS[index] + fraction * (timesS[index + 1] - timesS[index]);
            const double crossingAlongM = along[index] + fraction * (along[index + 1] - along[index]);
            if (crossingS >= startS && crossingS <= endS && crossingAlongM >= 0.0 && crossingAlongM <= lengthM) {
                groups[boxIndex].push_back(crossingS);
            }
        }
        if (groups[boxIndex].empty()) {
            return {};
        }
    }

    std::vector<std::array<double, 3>> matches;
    for (const double stampS : groups[0]) {
        std::array<double, 3> triplet{};
        double minimum = std::numeric_limits<double>::infinity();
        double maximum = -std::numeric_limits<double>::infinity();
        for (std::size_t boxIndex = 0; boxIndex < 3; ++boxIndex) {
            triplet[boxIndex] = nearestValue(groups[boxIndex], stampS);
            minimum = std::min(minimum, triplet[boxIndex]);
            maximum = std::max(maximum, triplet[boxIndex]);
        }
        if (maximum - minimum <= kCrossingSyncToleranceS) {
            matches.push_back(triplet);
        }
    }
    return matches;
}

}  // namespace boomBirds::evaluation
