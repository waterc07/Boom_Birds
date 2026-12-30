#include "simulation/gazebo/GazeboEvaluation.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace boomBirds::gazebo {
namespace {

constexpr double kGravityForImuCheckMps2 = 9.81;
constexpr double kImuAccelP95MaxMps2 = 0.05;
constexpr double kImuGyroP95MaxRadps = 0.02;
constexpr double kImuMeasuredAccelRangeMin = 0.05;
constexpr double kImuTruthZRangeMinM = 0.01;
constexpr double kDepthBinEdges[] = {0.2, 2.0, 3.0, 4.0, 6.0, 15.0};
constexpr std::size_t kDepthBinCount = 5;
constexpr double kQuaternionNormTolerance = 1.0e-3;

std::string trimCopy(std::string_view value) {
    constexpr std::string_view kWhitespace = " \t\r\n";
    const auto first = value.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(kWhitespace);
    return std::string(value.substr(first, last - first + 1));
}

double percentileLinear(std::vector<double> values, double percentile) {
    if (values.empty()) {
        throw std::invalid_argument("percentile of empty sample");
    }
    if (!(percentile >= 0.0) || !(percentile <= 1.0)) {
        throw std::invalid_argument("percentile must be in [0,1]");
    }
    std::sort(values.begin(), values.end());
    if (values.size() == 1) {
        return values.front();
    }
    // 与 numpy.percentile 默认 linear 插值一致：位置 = (n-1)*q。
    const double position = static_cast<double>(values.size() - 1) * percentile;
    const std::size_t lower = static_cast<std::size_t>(std::floor(position));
    const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
    if (lower == upper) {
        return values[lower];
    }
    const double fraction = position - static_cast<double>(lower);
    return values[lower] * (1.0 - fraction) + values[upper] * fraction;
}

double medianOf(std::vector<double> values) { return percentileLinear(std::move(values), 0.5); }

struct TruthTrack {
    std::vector<double> times;
    std::vector<Vec3> positions;
    std::vector<Quaternion> rotations;

    [[nodiscard]] Vec3 positionAt(double timeS) const {
        const auto next = std::upper_bound(times.begin(), times.end(), timeS);
        if (next == times.begin()) {
            return positions.front();
        }
        if (next == times.end()) {
            return positions.back();
        }
        const std::size_t upper = static_cast<std::size_t>(next - times.begin());
        const std::size_t lower = upper - 1;
        const double span = times[upper] - times[lower];
        const double alpha = span > 0.0 ? (timeS - times[lower]) / span : 0.0;
        return positions[lower] * (1.0 - alpha) + positions[upper] * alpha;
    }

    [[nodiscard]] Quaternion rotationAt(double timeS) const {
        const auto next = std::upper_bound(times.begin(), times.end(), timeS);
        if (next == times.begin()) {
            return rotations.front();
        }
        if (next == times.end()) {
            return rotations.back();
        }
        const std::size_t upper = static_cast<std::size_t>(next - times.begin());
        const std::size_t lower = upper - 1;
        const double span = times[upper] - times[lower];
        const double alpha = span > 0.0 ? (timeS - times[lower]) / span : 0.0;
        return rotations[lower].slerp(alpha, rotations[upper]);
    }
};

void validatePose(const PoseSample& sample, std::string_view label) {
    if (!std::isfinite(sample.timeS)) {
        throw std::invalid_argument(std::string(label) + ": timeS must be finite");
    }
    if (!sample.positionEnuM.allFinite()) {
        throw std::invalid_argument(std::string(label) + ": position must be finite");
    }
    const double norm = sample.orientationWxyz.norm();
    if (!sample.orientationWxyz.coeffs().allFinite() || !std::isfinite(norm) ||
        std::abs(norm - 1.0) > kQuaternionNormTolerance || norm <= 0.0) {
        throw std::invalid_argument(std::string(label) + ": orientation must be a finite unit quaternion");
    }
}

TruthTrack makeTruthTrack(const std::vector<PoseSample>& truth) {
    if (truth.size() < 2) {
        throw std::invalid_argument("truth requires at least two pose samples");
    }
    TruthTrack track;
    track.times.reserve(truth.size());
    track.positions.reserve(truth.size());
    track.rotations.reserve(truth.size());
    for (std::size_t index = 0; index < truth.size(); ++index) {
        validatePose(truth[index], "truth");
        if (index > 0 && !(truth[index].timeS > truth[index - 1].timeS)) {
            throw std::invalid_argument("truth sample times must be strictly increasing");
        }
        track.times.push_back(truth[index].timeS);
        track.positions.push_back(truth[index].positionEnuM);
        track.rotations.push_back(truth[index].orientationWxyz.normalized());
    }
    return track;
}

Vec3 interpolateVec3(const std::vector<double>& times, const std::vector<Vec3>& values, double timeS) {
    const auto next = std::upper_bound(times.begin(), times.end(), timeS);
    if (next == times.begin()) {
        return values.front();
    }
    if (next == times.end()) {
        return values.back();
    }
    const std::size_t upper = static_cast<std::size_t>(next - times.begin());
    const std::size_t lower = upper - 1;
    const double span = times[upper] - times[lower];
    const double alpha = span > 0.0 ? (timeS - times[lower]) / span : 0.0;
    return values[lower] * (1.0 - alpha) + values[upper] * alpha;
}

std::vector<Vec3> gradientVec3(const std::vector<double>& times, const std::vector<Vec3>& values) {
    const std::size_t count = times.size();
    if (values.size() != count || count < 2) {
        throw std::invalid_argument("gradient requires at least two consistent samples");
    }
    std::vector<Vec3> result(count, Vec3::Zero());
    result.front() = (values[1] - values[0]) / (times[1] - times[0]);
    result.back() = (values[count - 1] - values[count - 2]) / (times[count - 1] - times[count - 2]);
    for (std::size_t index = 1; index + 1 < count; ++index) {
        const double h0 = times[index] - times[index - 1];
        const double h1 = times[index + 1] - times[index];
        if (!(h0 > 0.0) || !(h1 > 0.0)) {
            throw std::invalid_argument("gradient requires strictly increasing times");
        }
        // numpy.gradient 非均匀二阶中心差分：h0^2*y[i+1] - h1^2*y[i-1] + (h1^2-h0^2)*y[i] / (h0*h1*(h0+h1))。
        result[index] = (values[index + 1] * (h0 * h0) - values[index - 1] * (h1 * h1) +
                         values[index] * (h1 * h1 - h0 * h0)) /
                        (h0 * h1 * (h0 + h1));
    }
    return result;
}

Vec3 rotationVector(const Quaternion& rotation) {
    Quaternion normalized = rotation.normalized();
    if (normalized.w() < 0.0) {
        normalized.coeffs() *= -1.0;
    }
    const Vec3 imaginary = normalized.vec();
    const double imaginaryNorm = imaginary.norm();
    if (imaginaryNorm < 1.0e-15) {
        return Vec3::Zero();
    }
    const double angle = 2.0 * std::atan2(imaginaryNorm, normalized.w());
    return imaginary * (angle / imaginaryNorm);
}

std::optional<Vec3> parseBiasVector(std::string_view text) {
    std::array<double, 3> values{};
    std::size_t count = 0;
    std::size_t start = 0;
    while (start <= text.size()) {
        const std::size_t comma = text.find(',', start);
        const std::string part = trimCopy(text.substr(start, comma == std::string_view::npos ? text.size() - start
                                                                                                   : comma - start));
        if (part.empty() || count >= values.size()) {
            return std::nullopt;
        }
        double value = 0.0;
        const auto parsed = std::from_chars(part.data(), part.data() + part.size(), value, std::chars_format::general);
        if (parsed.ec != std::errc{} || parsed.ptr != part.data() + part.size() || !std::isfinite(value)) {
            return std::nullopt;
        }
        values[count++] = value;
        if (comma == std::string_view::npos) {
            break;
        }
        start = comma + 1;
    }
    if (count != values.size()) {
        return std::nullopt;
    }
    return Vec3{values[0], values[1], values[2]};
}

std::size_t countOccurrences(const std::string& text, std::string_view needle) {
    std::size_t count = 0;
    std::size_t position = 0;
    while ((position = text.find(needle, position)) != std::string::npos) {
        ++count;
        position += needle.size();
    }
    return count;
}

}  // namespace

PoseErrors evaluatePoseErrors(const std::vector<PoseSample>& truth, const std::vector<PoseSample>& estimate) {
    const TruthTrack track = makeTruthTrack(truth);
    for (const PoseSample& sample : estimate) {
        validatePose(sample, "estimate");
    }
    std::vector<const PoseSample*> overlapping;
    overlapping.reserve(estimate.size());
    const double truthStart = track.times.front();
    const double truthEnd = track.times.back();
    for (const PoseSample& sample : estimate) {
        if (sample.timeS >= truthStart && sample.timeS <= truthEnd) {
            overlapping.push_back(&sample);
        }
    }
    // 旧实现要求至少 2 个重叠位姿，否则抛 ValueError("insufficient overlapping poses")。
    if (overlapping.size() < 2) {
        throw std::invalid_argument("insufficient overlapping poses");
    }
    const PoseSample& firstEstimate = *overlapping.front();
    const Vec3 firstTruthPosition = track.positionAt(firstEstimate.timeS);
    const Quaternion firstTruthRotation = track.rotationAt(firstEstimate.timeS);
    const Quaternion firstEstimateRotation = firstEstimate.orientationWxyz.normalized();
    const double yawTrue = yawFromRotation(firstTruthRotation);
    const double yawEstimate = yawFromRotation(firstEstimateRotation);
    const double yawAlignment = yawTrue - yawEstimate;
    const Quaternion alignment = rotationFromYaw(yawAlignment);
    const Vec3 alignedFirst = alignment * firstEstimate.positionEnuM;
    const Vec3 translation = firstTruthPosition - alignedFirst;

    PoseErrors result;
    result.samples = overlapping.size();
    result.firstOutputSimS = overlapping.front()->timeS;
    result.scaleFitted = false;
    result.yawAlignmentRad = yawAlignment;
    result.trajectory.reserve(overlapping.size());
    std::vector<double> positionErrors;
    std::vector<double> orientationErrorsDeg;
    std::vector<Vec3> truthPositions;
    positionErrors.reserve(overlapping.size());
    orientationErrorsDeg.reserve(overlapping.size());
    truthPositions.reserve(overlapping.size());
    for (const PoseSample* sample : overlapping) {
        const Vec3 truthPosition = track.positionAt(sample->timeS);
        const Quaternion truthRotation = track.rotationAt(sample->timeS);
        const Quaternion estimateRotation = sample->orientationWxyz.normalized();
        const Vec3 alignedEstimate = alignment * sample->positionEnuM + translation;
        const double positionError = (alignedEstimate - truthPosition).norm();
        const Quaternion relative = truthRotation.inverse() * (alignment * estimateRotation);
        const double angleRad = 2.0 * std::atan2(relative.vec().norm(), std::abs(relative.w()));
        const double angleDeg = angleRad * 180.0 / kPi;
        PoseErrorSample trajectorySample;
        trajectorySample.timeS = sample->timeS;
        trajectorySample.truthPositionEnuM = truthPosition;
        trajectorySample.alignedEstimatePositionEnuM = alignedEstimate;
        trajectorySample.positionErrorM = positionError;
        trajectorySample.orientationErrorDeg = angleDeg;
        result.trajectory.push_back(trajectorySample);
        positionErrors.push_back(positionError);
        orientationErrorsDeg.push_back(angleDeg);
        truthPositions.push_back(truthPosition);
    }
    const auto sumOfSquares = [](const std::vector<double>& values) {
        double sum = 0.0;
        for (const double value : values) {
            sum += value * value;
        }
        return sum;
    };
    result.positionRmseM = std::sqrt(sumOfSquares(positionErrors) / static_cast<double>(positionErrors.size()));
    result.positionP95M = percentileLinear(positionErrors, 0.95);
    result.endpointErrorM = positionErrors.back();
    result.orientationP95Deg = percentileLinear(orientationErrorsDeg, 0.95);
    double travel = 0.0;
    for (std::size_t index = 1; index < truthPositions.size(); ++index) {
        travel += (truthPositions[index] - truthPositions[index - 1]).norm();
    }
    result.referenceTravelM = travel;
    double maxGap = 0.0;
    for (std::size_t index = 1; index < result.trajectory.size(); ++index) {
        maxGap = std::max(maxGap, result.trajectory[index].timeS - result.trajectory[index - 1].timeS);
    }
    result.maxPoseGapSimS = maxGap;
    // 旧 evaluate 以 5 s 宽、0..45 s 窗口统计逐窗 RMSE/最大误差；空窗不写入。
    for (int windowStart = 0; windowStart < 45; windowStart += 5) {
        const double low = static_cast<double>(windowStart);
        const double high = low + 5.0;
        TimeWindowError window;
        window.startS = low;
        window.endS = high;
        std::vector<double> errors;
        for (const PoseErrorSample& sample : result.trajectory) {
            if (sample.timeS >= low && sample.timeS < high) {
                errors.push_back(sample.positionErrorM);
                window.maxErrorM = std::max(window.maxErrorM, sample.positionErrorM);
            }
        }
        if (!errors.empty()) {
            window.samples = errors.size();
            window.rmseM = std::sqrt(sumOfSquares(errors) / static_cast<double>(errors.size()));
            result.errorByTimeWindow.push_back(window);
        }
    }
    return result;
}

PoseGateResult evaluatePoseGates(const PoseErrors& errors, const SensorGates& gates, const PoseGateContext& context,
                                 bool visualUpdatesObserved) {
    PoseGateResult result;
    result.firstPoseElapsedSimS = errors.firstOutputSimS - context.initialSimS;
    std::size_t remainingImages = 0;
    for (const double stamp : context.imageStampsS) {
        if (stamp >= errors.firstOutputSimS) {
            ++remainingImages;
        }
    }
    result.poseCoverage =
        std::min(1.0, static_cast<double>(errors.samples) /
                           static_cast<double>(std::max<std::size_t>(remainingImages, 1U)));
    result.visualUpdatesObserved = visualUpdatesObserved;
    const auto fail = [&result](const std::string& reason) { result.failures.push_back(reason); };
    if (errors.samples < gates.poseMinCount) {
        fail("pose samples below minimum");
    }
    if (result.firstPoseElapsedSimS > gates.initMaxS) {
        fail("first pose elapsed exceeds init_max_s");
    }
    if (result.poseCoverage < gates.poseCoverageMin) {
        fail("pose coverage below minimum");
    }
    if (errors.positionRmseM > gates.positionRmseMaxM) {
        fail("position rmse exceeds gate");
    }
    if (errors.endpointErrorM > gates.endpointErrorMaxM) {
        fail("endpoint error exceeds gate");
    }
    if (errors.orientationP95Deg > gates.orientationP95MaxDeg) {
        fail("orientation p95 exceeds gate");
    }
    if (gates.requireVisualUpdates && !visualUpdatesObserved) {
        fail("visual updates not observed");
    }
    result.pass = result.failures.empty();
    return result;
}

ImuTruthCheck checkImuTruth(const std::vector<PoseSample>& truth, const std::vector<ImuSample>& imu) {
    ImuTruthCheck result;
    if (truth.size() < 3 || imu.size() < 3) {
        result.passCheck = false;
        result.reason = "insufficient IMU/pose samples";
        return result;
    }
    const TruthTrack track = makeTruthTrack(truth);
    for (const ImuSample& sample : imu) {
        if (!std::isfinite(sample.timeS) || !sample.linearAccelerationMps2.allFinite() ||
            !sample.angularVelocityRadps.allFinite()) {
            throw std::invalid_argument("checkImuTruth: IMU samples must be finite");
        }
    }
    std::vector<ImuSample> windowed;
    windowed.reserve(imu.size());
    for (const ImuSample& sample : imu) {
        if (sample.timeS > track.times[1] && sample.timeS < track.times[track.times.size() - 2]) {
            windowed.push_back(sample);
        }
    }
    if (windowed.empty()) {
        result.passCheck = false;
        result.reason = "no IMU samples inside the truth window";
        return result;
    }
    const std::vector<Vec3> velocity = gradientVec3(track.times, track.positions);
    const std::vector<Vec3> acceleration = gradientVec3(track.times, velocity);
    std::vector<double> accelErrors;
    std::vector<double> gyroErrors;
    std::vector<Vec3> measured;
    accelErrors.reserve(windowed.size());
    gyroErrors.reserve(windowed.size());
    measured.reserve(windowed.size());
    for (const ImuSample& sample : windowed) {
        const Vec3 referenceAccel = interpolateVec3(track.times, acceleration, sample.timeS);
        const Vec3 measuredAccel =
            track.rotationAt(sample.timeS).toRotationMatrix() * sample.linearAccelerationMps2 +
            Vec3{0.0, 0.0, -kGravityForImuCheckMps2};
        measured.push_back(measuredAccel);
        accelErrors.push_back((measuredAccel - referenceAccel).norm());
    }
    std::vector<double> midTimes;
    std::vector<Vec3> angularVelocities;
    midTimes.reserve(track.times.size() - 1);
    angularVelocities.reserve(track.times.size() - 1);
    for (std::size_t index = 0; index + 1 < track.times.size(); ++index) {
        const double dt = track.times[index + 1] - track.times[index];
        const Quaternion delta = track.rotations[index].inverse() * track.rotations[index + 1];
        angularVelocities.push_back(rotationVector(delta) / dt);
        midTimes.push_back((track.times[index + 1] + track.times[index]) * 0.5);
    }
    for (const ImuSample& sample : windowed) {
        const Vec3 referenceGyro = interpolateVec3(midTimes, angularVelocities, sample.timeS);
        gyroErrors.push_back((sample.angularVelocityRadps - referenceGyro).norm());
    }
    Vec3 measuredMin = measured.front();
    Vec3 measuredMax = measured.front();
    for (const Vec3& value : measured) {
        measuredMin = measuredMin.cwiseMin(value);
        measuredMax = measuredMax.cwiseMax(value);
    }
    Vec3 truthMin = track.positions.front();
    Vec3 truthMax = track.positions.front();
    for (const Vec3& value : track.positions) {
        truthMin = truthMin.cwiseMin(value);
        truthMax = truthMax.cwiseMax(value);
    }
    result.accelErrorP95Mps2 = percentileLinear(accelErrors, 0.95);
    result.gyroErrorP95Radps = percentileLinear(gyroErrors, 0.95);
    result.measuredWorldAccelRangeMps2 = measuredMax - measuredMin;
    result.truthPositionRangeM = truthMax - truthMin;
    result.passCheck = result.accelErrorP95Mps2 <= kImuAccelP95MaxMps2 &&
                       result.gyroErrorP95Radps <= kImuGyroP95MaxRadps &&
                       result.measuredWorldAccelRangeMps2.maxCoeff() > kImuMeasuredAccelRangeMin &&
                       result.truthPositionRangeM.z() > kImuTruthZRangeMinM;
    return result;
}

EstimatorDiagnostics parseEstimatorDiagnostics(std::string_view logText, bool stateFileExists) {
    EstimatorDiagnostics result;
    result.available = true;
    result.stateFileExists = stateFileExists;
    std::string text(logText);
    // 去掉 OpenVINS 日志中的 ANSI 颜色序列；与旧实现 re.sub(r"\x1b\[[0-9;]*m", "", text) 对应。
    static const std::regex ansiPattern("\x1b\\[[0-9;]*m");
    text = std::regex_replace(text, ansiPattern, "");
    result.initializationSuccess = text.find("successful initialization") != std::string::npos;
    result.zuptAccepted = countOccurrences(text, "[ZUPT]: accepted");
    result.zuptRejected = countOccurrences(text, "[ZUPT]: rejected");
    static const std::regex msckfPattern("MSCKF update \\(([0-9]+) feats\\)");
    std::vector<std::size_t> featureCounts;
    for (std::sregex_iterator it(text.begin(), text.end(), msckfPattern), end; it != end; ++it) {
        const std::string value = (*it)[1].str();
        std::size_t features = 0;
        const auto parsed = std::from_chars(value.data(), value.data() + value.size(), features, 10);
        if (parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size()) {
            featureCounts.push_back(features);
            result.msckfUpdatedFeaturesTotal += features;
            if (features > 0) {
                ++result.msckfNonzeroUpdateFrames;
            }
        }
    }
    result.msckfUpdateFrames = featureCounts.size();
    const std::size_t recentStart = featureCounts.size() > 100 ? featureCounts.size() - 100 : 0;
    for (std::size_t index = recentStart; index < featureCounts.size(); ++index) {
        if (featureCounts[index] > 0) {
            ++result.msckfLast100NonzeroFrames;
        }
    }
    static const std::regex biasPattern("bg = ([^|\\n]+) \\| ba = ([^\\n]+)");
    for (std::sregex_iterator it(text.begin(), text.end(), biasPattern), end; it != end; ++it) {
        const std::optional<Vec3> gyroBias = parseBiasVector((*it)[1].str());
        const std::optional<Vec3> accelBias = parseBiasVector((*it)[2].str());
        if (gyroBias.has_value() && accelBias.has_value()) {
            result.finalGyroBiasRadS = gyroBias;
            result.finalAccelBiasMps2 = accelBias;
        }
    }
    return result;
}

EstimatorDiagnostics loadEstimatorDiagnostics(const std::filesystem::path& logPath, bool stateFileExists) {
    std::error_code error;
    if (!std::filesystem::is_regular_file(logPath, error) || error) {
        EstimatorDiagnostics result;
        result.available = false;
        result.stateFileExists = stateFileExists;
        return result;
    }
    std::ifstream input(logPath, std::ios::binary);
    if (!input.is_open()) {
        EstimatorDiagnostics result;
        result.available = false;
        result.stateFileExists = stateFileExists;
        return result;
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return parseEstimatorDiagnostics(buffer.str(), stateFileExists);
}

DepthEvaluation evaluateDepth(const DepthEvidence& evidence, const SensorGates& gates) {
    DepthEvaluation result;
    result.outputFrames = evidence.outputFrames;
    result.unmatchedOutputStamps = evidence.unmatchedOutputStamps;
    result.roi = {kDepthRoiTop, kDepthRoiBottom, kDepthRoiLeft, kDepthRoiRight};
    result.matchedFrames = evidence.matchedFrames.size();
    result.contractsPass = true;
    std::vector<double> absoluteResiduals;
    std::vector<double> signedResiduals;
    std::array<std::vector<double>, kDepthBinCount> binResiduals;
    // 典型矩阵有上百帧 320x240 ROI；预留避免 Debug 下数百万次 push_back 的反复扩容。
    const std::size_t expectedResiduals = kDepthRoiPixels * evidence.matchedFrames.size();
    absoluteResiduals.reserve(expectedResiduals);
    signedResiduals.reserve(expectedResiduals);
    for (std::vector<double>& bin : binResiduals) {
        bin.reserve(expectedResiduals / kDepthBinCount + 1);
    }
    double validRatioSum = 0.0;
    for (const DepthFrame& frame : evidence.matchedFrames) {
        if (frame.observedRoiM.size() != kDepthRoiPixels || frame.expectedRoiM.size() != kDepthRoiPixels) {
            throw std::invalid_argument("evaluateDepth: ROI arrays must contain exactly 160*220 pixels");
        }
        result.contractsPass = result.contractsPass && frame.contract.valid();
        std::size_t targetPixels = 0;
        std::size_t validPixels = 0;
        for (std::size_t index = 0; index < kDepthRoiPixels; ++index) {
            const double expected = static_cast<double>(frame.expectedRoiM[index]);
            const double observed = static_cast<double>(frame.observedRoiM[index]);
            const bool target = std::isfinite(expected) && expected >= 0.2 && expected <= 15.0;
            if (target) {
                ++targetPixels;
            }
            const bool valid = target && std::isfinite(observed);
            if (!valid) {
                continue;
            }
            ++validPixels;
            const double signedError = observed - expected;
            const double absoluteError = std::abs(signedError);
            signedResiduals.push_back(signedError);
            absoluteResiduals.push_back(absoluteError);
            for (std::size_t bin = 0; bin < kDepthBinCount; ++bin) {
                if (expected >= kDepthBinEdges[bin] && expected < kDepthBinEdges[bin + 1]) {
                    binResiduals[bin].push_back(absoluteError);
                    break;
                }
            }
        }
        validRatioSum += static_cast<double>(validPixels) / static_cast<double>(std::max<std::size_t>(targetPixels, 1U));
    }
    if (!absoluteResiduals.empty()) {
        result.medianAbsoluteErrorM = medianOf(absoluteResiduals);
        result.p95AbsoluteErrorM = percentileLinear(absoluteResiduals, 0.95);
        result.meanValidRatio = validRatioSum / static_cast<double>(evidence.matchedFrames.size());
        result.medianSignedErrorM = medianOf(signedResiduals);
    }
    for (std::size_t bin = 0; bin < kDepthBinCount; ++bin) {
        if (binResiduals[bin].empty()) {
            continue;
        }
        DepthRangeBin range;
        range.minM = kDepthBinEdges[bin];
        range.maxM = kDepthBinEdges[bin + 1];
        range.pixels = binResiduals[bin].size();
        range.medianAbsoluteErrorM = medianOf(binResiduals[bin]);
        range.p95AbsoluteErrorM = percentileLinear(binResiduals[bin], 0.95);
        result.errorByReferenceRange.push_back(range);
    }
    // 旧 pass：至少一条有效残差、像素格式/非 inf/非 0 合约通过、配对帧数达标、中位/P95 误差与有效率达标。
    result.pass = !absoluteResiduals.empty() && result.contractsPass &&
                  evidence.matchedFrames.size() >= gates.depthPairMinCount &&
                  result.medianAbsoluteErrorM.value() <= gates.depthMedianAbsMaxM &&
                  result.p95AbsoluteErrorM.value() <= gates.depthP95AbsMaxM &&
                  result.meanValidRatio.value() >= gates.depthValidMinRatio;
    return result;
}

MissionEvaluation evaluateMissionTruth(const std::vector<PoseSample>& truth, const std::vector<PoseSample>& estimate,
                                       const Vec3& goalArenaM, const MissionEvaluationSpec& spec,
                                       const SensorGates& gates) {
    if (!goalArenaM.allFinite()) {
        throw std::invalid_argument("evaluateMissionTruth: goal must be finite");
    }
    if (!std::isfinite(spec.arrivalRadiusM) || !(spec.arrivalRadiusM > 0.0) ||
        !std::isfinite(spec.bodyRadiusM) || spec.bodyRadiusM < 0.0 || !std::isfinite(spec.groundHeightM)) {
        throw std::invalid_argument("evaluateMissionTruth: invalid arrival/body/ground parameter");
    }
    for (const NamedBox& box : spec.obstacles) {
        if (!box.centerWorldM.allFinite() || !box.sizeM.allFinite() || !(box.sizeM.x() > 0.0) ||
            !(box.sizeM.y() > 0.0) || !(box.sizeM.z() > 0.0)) {
            throw std::invalid_argument("evaluateMissionTruth: obstacle boxes require finite center and positive size");
        }
    }
    if (truth.empty()) {
        throw std::invalid_argument("evaluateMissionTruth: truth trajectory is empty");
    }
    MissionEvaluation result;
    result.samples = truth.size();
    Vec3 firstPosition = truth.front().positionEnuM;
    if (!firstPosition.allFinite()) {
        throw std::invalid_argument("evaluateMissionTruth: truth position must be finite");
    }
    result.minGoalDistanceM = std::numeric_limits<double>::infinity();
    for (const PoseSample& sample : truth) {
        if (!sample.positionEnuM.allFinite()) {
            throw std::invalid_argument("evaluateMissionTruth: truth position must be finite");
        }
        const double distance = (sample.positionEnuM - goalArenaM).norm();
        result.finalGoalDistanceM = distance;
        if (distance < result.minGoalDistanceM) {
            result.minGoalDistanceM = distance;
        }
        if (!result.arrivalAchieved && distance <= spec.arrivalRadiusM) {
            result.arrivalAchieved = true;
            result.arrivalTimeS = sample.timeS;
        }
        bool collides = sample.positionEnuM.z() < spec.groundHeightM;
        for (const NamedBox& box : spec.obstacles) {
            const Vec3 half = box.sizeM * 0.5 + Vec3::Constant(spec.bodyRadiusM);
            const Vec3 lower = box.centerWorldM - half;
            const Vec3 upper = box.centerWorldM + half;
            if (sample.positionEnuM.x() >= lower.x() && sample.positionEnuM.x() <= upper.x() &&
                sample.positionEnuM.y() >= lower.y() && sample.positionEnuM.y() <= upper.y() &&
                sample.positionEnuM.z() >= lower.z() && sample.positionEnuM.z() <= upper.z()) {
                collides = true;
                break;
            }
        }
        if (collides) {
            ++result.collisionSamples;
        }
    }
    result.collisionFree = result.collisionSamples == 0;
    if (!result.arrivalAchieved) {
        result.failedGates.push_back("arrival");
    }
    if (!result.collisionFree) {
        result.failedGates.push_back("collision");
    }
    if (!estimate.empty()) {
        try {
            result.trajectory = evaluatePoseErrors(truth, estimate);
            result.trajectoryGatePassed = result.trajectory->positionRmseM <= gates.positionRmseMaxM &&
                                          result.trajectory->endpointErrorM <= gates.endpointErrorMaxM &&
                                          result.trajectory->orientationP95Deg <= gates.orientationP95MaxDeg;
        } catch (const std::invalid_argument&) {
            result.trajectory.reset();
            result.trajectoryGatePassed = false;
        }
    }
    if (!result.trajectoryGatePassed) {
        result.failedGates.push_back("trajectory");
    }
    // 三个门等权，仅用于离线汇总；不复用旧比赛/任务评分规则。
    constexpr std::size_t kGateCount = 3;
    result.gateScore = static_cast<double>(kGateCount - result.failedGates.size()) /
                       static_cast<double>(kGateCount);
    result.passed = result.failedGates.empty();
    return result;
}

}  // namespace boomBirds::gazebo
