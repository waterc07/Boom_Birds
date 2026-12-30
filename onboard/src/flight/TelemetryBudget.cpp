#include "flight/TelemetryBudget.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

namespace boomBirds::legacy {
namespace {

constexpr const char* kLimitations =
    "Full payload upper bound; verify actual frames, all other streams and source timestamps on device.";

[[nodiscard]] int payloadSize(const TelemetryPayloadSizes& sizes, int messageId) {
    const auto it = sizes.find(messageId);
    if (it == sizes.end()) {
        throw std::invalid_argument("missing_payload_size:" + std::to_string(messageId));
    }
    return it->second;
}

[[nodiscard]] TelemetryStream downlinkStream(int messageId, double intervalUs,
                                             const TelemetryPayloadSizes& sizes, int overhead) {
    const int frame = payloadSize(sizes, messageId) + overhead;
    TelemetryStream stream;
    stream.messageId = messageId;
    stream.requestedHz = 1.0e6 / intervalUs;
    stream.maxFrameBytes = frame;
    stream.bytesPerSecond = static_cast<double>(frame) * 1.0e6 / intervalUs;
    return stream;
}

}  // namespace

TelemetryIntervals observationIntervals(const std::string& controlMode, bool sih, bool platform, bool ekf) {
    TelemetryIntervals intervals;
    if (controlMode == "companion_attitude") {
        intervals = {{30, 50000.0}, {32, 500000.0}, {245, 1000000.0}, {436, 1000000.0}, {331, 1000000.0}};
    } else {
        intervals = {{30, 20000.0}, {32, 20000.0}, {245, 1000000.0}, {436, 100000.0}, {331, 100000.0}};
    }
    if (controlMode == "companion_attitude" && sih) {
        intervals[30] = 20000.0;
        intervals[32] = 20000.0;
    }
    if (controlMode == "px4_velocity") {
        intervals[245] = 200000.0;
        intervals[32] = 50000.0;
        intervals[230] = 50000.0;
    }
    if (platform) {
        intervals[30] = std::min(intervals[30], 50000.0);
        intervals[32] = std::min(intervals[32], 50000.0);
        intervals[85] = 50000.0;
        intervals[230] = 100000.0;
    }
    if (ekf) {
        intervals[331] = std::min(intervals[331], 50000.0);
        const auto it = intervals.find(230);
        const double current = it == intervals.end() ? 50000.0 : it->second;
        intervals[230] = std::min(current, 50000.0);
    }
    return intervals;
}

TelemetryBudgetReport budgetReport(double baud, double mavRateBytesPerSecond,
                                   const TelemetryPayloadSizes& payloadSizes, bool platform,
                                   bool signedFrames, double reserve, const std::string& controlMode) {
    if (!std::isfinite(baud) || baud <= 0.0 || !std::isfinite(mavRateBytesPerSecond) ||
        mavRateBytesPerSecond <= 0.0 || !std::isfinite(reserve) || reserve < 0.0 || reserve >= 1.0) {
        throw std::invalid_argument("baud/mavRate must be positive; reserve must be in [0,1)");
    }

    // 旧实现：IMU/range/time 与基础状态流在运行期请求之外固定计入。
    TelemetryIntervals intervals = {{0, 1000000.0}, {1, 1000000.0}, {2, 1000000.0}, {105, 20000.0},
                                    {111, 100000.0}, {132, 50000.0}, {147, 1000000.0}};
    const TelemetryIntervals observed =
        observationIntervals(controlMode, false, platform, controlMode != "px4_velocity");
    for (const auto& [messageId, interval] : observed) {
        intervals[messageId] = interval;
    }

    const int overhead = 12 + (signedFrames ? 13 : 0);
    TelemetryBudgetReport report;
    report.baud = baud;
    report.mavRateBytesPerSecond = mavRateBytesPerSecond;
    report.signedFrames = signedFrames;
    report.reserve = reserve;
    report.limitations = kLimitations;
    double required = 0.0;
    for (const auto& [messageId, interval] : intervals) {
        TelemetryStream stream = downlinkStream(messageId, interval, payloadSizes, overhead);
        required += stream.bytesPerSecond;
        report.streams.push_back(stream);
    }
    report.requiredMaxBytesPerSecond = required;
    report.usableBytesPerSecond =
        std::min(baud / 10.0, mavRateBytesPerSecond) * (1.0 - reserve);

    if (controlMode == "px4_velocity") {
        // 旧实现：UART 全双工；Pi 上行不占用飞控 MAV_X_RATE 下行额度。
        TelemetryUplinkReport uplinkReport;
        for (const auto& [messageId, hz] :
             std::vector<std::pair<int, double>>{{331, 50.0}, {84, 50.0}, {111, 20.0}, {0, 1.0}}) {
            const int frame = payloadSize(payloadSizes, messageId) + overhead;
            TelemetryStream stream;
            stream.messageId = messageId;
            stream.requestedHz = hz;
            stream.maxFrameBytes = frame;
            stream.bytesPerSecond = static_cast<double>(frame) * hz;
            uplinkReport.requiredMaxBytesPerSecond += stream.bytesPerSecond;
            uplinkReport.streams.push_back(stream);
        }
        uplinkReport.usableBytesPerSecond = baud / 10.0 * (1.0 - reserve);
        report.uplink = std::move(uplinkReport);
    }

    const bool fits = required <= report.usableBytesPerSecond &&
                      (!report.uplink.has_value() ||
                       report.uplink->requiredMaxBytesPerSecond <= report.uplink->usableBytesPerSecond);
    report.status = fits ? "BUDGET_OK_UNVERIFIED" : "BUDGET_INSUFFICIENT";
    return report;
}

}  // namespace boomBirds::legacy
