#include "simulation/evaluation/RecoveryScore.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kLandingXyMaxM = 0.10;
constexpr double kLandingDownMinMps = 0.0;
constexpr double kLandingDownMaxMps = 0.30;
constexpr double kFaultSpeedMinMps = 0.45;
constexpr double kRecoveryXyMaxM = 0.10;
constexpr double kRecoveryYawMaxDeg = 3.0;

[[nodiscard]] double r6(double value) {
    return std::isfinite(value) ? detail::roundDecimal(value, 6) : value;
}

[[nodiscard]] bool truthy(double value) { return value != 0.0; }

[[nodiscard]] std::size_t nearestIndex(const std::vector<double>& times, double stampS) {
    std::size_t best = 0;
    double bestDistance = std::abs(times[0] - stampS);
    for (std::size_t index = 1; index < times.size(); ++index) {
        const double distance = std::abs(times[index] - stampS);
        if (distance < bestDistance) {
            best = index;
            bestDistance = distance;
        }
    }
    return best;
}

}  // namespace

RecoveryScoreResult evaluateRecoveryScore(const RecoveryScoreInput& input) {
    if (input.track.empty() || input.events.empty()) {
        throw std::invalid_argument("recovery score requires non-empty events and track");
    }
    const std::size_t count = input.track.size();
    std::vector<double> times(count);
    for (std::size_t index = 0; index < count; ++index) {
        times[index] = input.track[index].timeS;
        if (!std::isfinite(times[index])) {
            throw std::invalid_argument("recovery track time must be finite");
        }
        if (index > 0 && !(times[index] > times[index - 1])) {
            throw std::invalid_argument("clock regression");
        }
    }

    const auto phase = [&](const std::string& name) -> std::optional<double> {
        std::optional<double> value;
        for (const auto& event : input.events) {
            if (event.name == name) {
                value = event.timeS;
            }
        }
        return value;
    };
    const auto phaseTruthy = [&](const std::optional<double>& value) { return value.has_value() && truthy(*value); };

    std::vector<double> truthX(count);
    std::vector<double> truthY(count);
    std::vector<double> truthZ(count);
    std::vector<double> error(count);
    std::vector<double> yawDeg(count);
    std::vector<double> speed(count);
    for (std::size_t index = 0; index < count; ++index) {
        const auto& row = input.track[index];
        truthX[index] = row.truthX;
        truthY[index] = row.truthY;
        truthZ[index] = row.truthZ;
        error[index] = std::hypot(row.xM - row.truthX, row.yM - row.truthY);
        const double heading = row.yawRad - row.truthYawRad;
        yawDeg[index] = std::abs(std::atan2(std::sin(heading), std::cos(heading))) * 180.0 / kPi;
        speed[index] = std::hypot(row.truthVxMps, row.truthVyMps);
    }

    RecoveryScoreResult out;
    out.run = input.runName;
    out.route = input.caseInfo.route;
    out.flow = input.caseInfo.flow;
    out.seed = input.caseInfo.seed;
    out.speedCmdMps = input.caseInfo.speedCmdMps;
    out.triggerM = input.caseInfo.triggerM;
    out.gapS = input.caseInfo.gapS;
    out.endEvent = input.events.back().name;
    out.endReason = input.events.back().detail;

    const std::optional<double> fault = phase("camera_off");
    const std::optional<double> brake = phase("brake");
    const std::optional<double> stop = phase("settle");
    const std::optional<double> epoch = phase("new_epoch");
    const std::optional<double> probed = phase("probe");
    const std::optional<double> backEntry = phase("back_entry");
    const std::optional<double> homePhase = phase("home");
    const std::optional<double> returned = backEntry.has_value() ? backEntry : homePhase;
    const std::optional<double> tag = phase("align");
    const std::optional<double> cameraOn = phase("camera_on");
    const std::optional<double> secondView = phase("second_view");
    const std::optional<double> takeoff = input.audit.takeoffS;
    const bool hasContact = input.audit.contact.has_value();
    const double lastTime = hasContact ? input.audit.contact->tS : times.back();
    const double airStart = takeoff.has_value() ? *takeoff : std::numeric_limits<double>::infinity();

    out.faultS = fault;
    out.brakeS = brake;
    out.holdS = stop;
    out.epochS = epoch;
    out.probeS = probed;
    out.restoredS = returned;
    out.tagS = tag;
    out.takeoffS = takeoff;
    if (hasContact) {
        out.contactS = lastTime;
    }
    out.disarmS = input.audit.disarmedS;
    out.cad = input.clearance.verdict;
    out.marginM = input.clearance.staticMarginM;
    out.feetM = input.clearance.footMinM;
    out.rimM = input.clearance.supportMarginM;
    double maxImuAge = 0.0;
    for (const auto& row : input.track) {
        maxImuAge = std::max(maxImuAge, std::abs(row.imuAgeS));
    }
    out.maxImuAgeS = r6(maxImuAge);
    out.autoDisarmed = input.audit.autoDisarmed;
    out.gpsOff = input.audit.gpsFusionOff;
    out.failsafe = input.audit.failsafe;
    out.offboard = input.audit.offboardWhileArmed;
    out.dropouts = input.audit.dropouts;

    std::vector<bool> air(count, false);
    std::vector<double> airError;
    std::vector<double> airZError;
    std::vector<double> airYaw;
    int within10 = 0;
    int within30 = 0;
    for (std::size_t index = 0; index < count; ++index) {
        air[index] = times[index] >= airStart && times[index] <= lastTime;
        if (air[index]) {
            airError.push_back(error[index]);
            airZError.push_back(std::abs(input.track[index].zM - input.track[index].truthZ));
            airYaw.push_back(yawDeg[index]);
            if (error[index] <= 0.10) {
                ++within10;
            }
            if (error[index] <= 0.30) {
                ++within30;
            }
        }
    }
    out.airN = static_cast<int>(std::count(air.begin(), air.end(), true));
    out.within10N = within10;
    out.within30N = within30;
    if (!airError.empty()) {
        out.xyP50M = r6(detail::percentileLinear(airError, 0.50));
        out.xyP95M = r6(detail::percentileLinear(airError, 0.95));
        out.xyMaxM = r6(*std::max_element(airError.begin(), airError.end()));
        out.zP95M = r6(detail::percentileLinear(airZError, 0.95));
        out.yawP95Deg = r6(detail::percentileLinear(airYaw, 0.95));
        out.within30Pct = r6(100.0 * static_cast<double>(within30) / static_cast<double>(airError.size()));
        out.within10Pct = r6(100.0 * static_cast<double>(within10) / static_cast<double>(airError.size()));
    }

    std::vector<bool> back(count, false);
    if (fault.has_value()) {
        const std::size_t faultIndex = nearestIndex(times, *fault);
        out.faultVio = input.track[faultIndex].vioOk == 1;
        out.faultAgeS = r6(input.track[faultIndex].lastCoupledS);
        out.cameraOnS = cameraOn;
        out.view2S = secondView;
        out.faultSpeedMps = r6(speed[faultIndex]);
        out.faultX = r6(truthX[faultIndex]);
        out.faultY = r6(truthY[faultIndex]);
        if (brake.has_value()) {
            out.latencyS = r6(*brake - *fault);
        }
        const double windowEnd = phaseTruthy(returned) ? *returned : lastTime + 0.001;
        std::vector<double> bridgeError;
        int flowOk = 0;
        int altOk = 0;
        for (std::size_t index = 0; index < count; ++index) {
            if (times[index] >= *fault && times[index] < windowEnd) {
                bridgeError.push_back(error[index]);
                if (input.track[index].lastFlowS < 0.001) {
                    ++flowOk;
                }
                if (input.track[index].lastAltS < 0.001) {
                    ++altOk;
                }
            }
        }
        if (!bridgeError.empty()) {
            out.bridgeP95M = r6(detail::percentileLinear(bridgeError, 0.95));
            out.bridgeMaxM = r6(*std::max_element(bridgeError.begin(), bridgeError.end()));
            out.flowPct = r6(100.0 * static_cast<double>(flowOk) / static_cast<double>(bridgeError.size()));
            out.rangePct = r6(100.0 * static_cast<double>(altOk) / static_cast<double>(bridgeError.size()));
        }

        const double stopUpper = phaseTruthy(probed) ? *probed : lastTime;
        const double stopLower = brake.has_value() ? *brake : std::numeric_limits<double>::infinity();
        for (std::size_t index = 0; index < count; ++index) {
            if (times[index] < stopLower || times[index] > stopUpper) {
                continue;
            }
            const double reach = times[index] + 0.20 - 1.0e-6;
            const std::size_t endIndex =
                static_cast<std::size_t>(std::lower_bound(times.begin(), times.end(), reach) - times.begin());
            if (endIndex >= count) {
                continue;
            }
            bool slow = true;
            for (std::size_t j = index; j <= endIndex; ++j) {
                if (!(speed[j] <= 0.15)) {
                    slow = false;
                    break;
                }
            }
            if (!slow) {
                continue;
            }
            out.stoppedS = r6(times[index] - *fault);
            double maxExcursion = 0.0;
            for (std::size_t j = faultIndex; j <= index; ++j) {
                maxExcursion = std::max(maxExcursion, std::hypot(truthX[j] - truthX[faultIndex],
                                                                 truthY[j] - truthY[faultIndex]));
            }
            out.excursionM = r6(maxExcursion);
            break;
        }
        if (stop.has_value()) {
            const double holdEnd = phaseTruthy(probed) ? *probed : lastTime + 0.001;
            std::vector<std::size_t> hover;
            for (std::size_t index = 0; index < count; ++index) {
                if (times[index] >= *stop && times[index] < holdEnd) {
                    hover.push_back(index);
                }
            }
            if (!hover.empty()) {
                const std::size_t base = hover.front();
                double drift = 0.0;
                double dzMin = truthZ[base];
                double dzMax = truthZ[base];
                for (const std::size_t index : hover) {
                    drift = std::max(drift, std::hypot(truthX[index] - truthX[base], truthY[index] - truthY[base]));
                    dzMin = std::min(dzMin, truthZ[index]);
                    dzMax = std::max(dzMax, truthZ[index]);
                }
                out.holdDriftM = r6(drift);
                out.holdDzM = r6(dzMax - dzMin);
            }
        }
        if (phaseTruthy(returned)) {
            const std::size_t j = nearestIndex(times, *returned);
            out.recoveryS = r6(*returned - *fault);
            out.recoveryXyM = r6(error[j]);
            out.recoveryZM = r6(std::abs(input.track[j].zM - input.track[j].truthZ));
            out.recoveryYawDeg = r6(yawDeg[j]);
            out.updatesAtReturn = input.track[j].coupled - input.track[faultIndex].coupled;
            out.flowAgeS = r6(input.track[j].lastFlowS);
            out.coupledAgeS = r6(input.track[j].lastCoupledS);
            const double backEnd = phaseTruthy(tag) ? *tag : lastTime + 0.001;
            int coupledOk = 0;
            int backCount = 0;
            for (std::size_t index = 0; index < count; ++index) {
                back[index] = times[index] >= *returned && times[index] < backEnd;
                if (back[index]) {
                    ++backCount;
                    if (input.track[index].lastCoupledS < 0.25) {
                        ++coupledOk;
                    }
                }
            }
            if (backCount > 0) {
                out.returnVioPct = r6(100.0 * static_cast<double>(coupledOk) / static_cast<double>(backCount));
            }
        }
    }

    if (hasContact) {
        out.landM = input.audit.contact->errorXyM;
        out.landDown = input.audit.contact->downMps;
        out.landHorizontal = input.audit.contact->horizontalMps;
    }
    out.vioStart = phase("vio_map").has_value();
    out.mapOnly = phase("map_only").has_value();
    out.vioReturn = false;
    if (phaseTruthy(returned) && input.hasVioOkColumn) {
        const double backEnd = phaseTruthy(tag) ? *tag : lastTime + 0.001;
        int backCount = 0;
        int vioCount = 0;
        bool anyVio = false;
        for (std::size_t index = 0; index < count; ++index) {
            back[index] = times[index] >= *returned && times[index] < backEnd;
            if (back[index]) {
                ++backCount;
                if (input.track[index].vioOk == 1) {
                    ++vioCount;
                    anyVio = true;
                }
            }
        }
        out.vioReturn = anyVio;
        if (backCount > 0) {
            out.returnStrictPct = r6(100.0 * static_cast<double>(vioCount) / static_cast<double>(backCount));
        }
        if (fault.has_value()) {
            const double confirmStart = phaseTruthy(epoch) ? *epoch : lastTime;
            for (std::size_t index = 0; index < count; ++index) {
                if (times[index] > *fault && input.track[index].vioOk == 1 && times[index] >= confirmStart &&
                    times[index] < (phaseTruthy(tag) ? *tag : lastTime)) {
                    out.vioConfirmS = r6(times[index] - *fault);
                    break;
                }
            }
            for (const auto& fix : input.fixes) {
                if (fix.stage == "search" && fix.reason == "ok") {
                    out.searchS = r6(fix.timeS - *fault);
                    break;
                }
            }
            if (probed.has_value()) {
                for (std::size_t index = 0; index < count; ++index) {
                    if (times[index] >= *probed && input.track[index].confirm >= 3) {
                        out.threeMapS = r6(times[index] - *fault);
                        break;
                    }
                }
            }
        }
    }

    out.braked = stop.has_value() && out.stoppedS.has_value();
    out.relocked = out.braked && phaseTruthy(returned) && out.faultVio.value_or(false) &&
                   out.faultSpeedMps.value_or(0.0) > kFaultSpeedMinMps && phaseTruthy(secondView) &&
                   out.recoveryXyM.value_or(std::numeric_limits<double>::infinity()) <= kRecoveryXyMaxM &&
                   out.recoveryYawDeg.value_or(std::numeric_limits<double>::infinity()) <= kRecoveryYawMaxDeg;
    out.px4Ok = out.endEvent == "complete" && phaseTruthy(tag) && input.audit.gpsFusionOff &&
                input.audit.offboardWhileArmed && input.audit.landed && input.audit.autoDisarmed &&
                !input.audit.failsafe && !input.audit.fileCorruption && input.audit.dropouts == 0 && hasContact;
    out.success = out.px4Ok && out.relocked && hasContact && out.landM.value_or(std::numeric_limits<double>::infinity()) <= kLandingXyMaxM &&
                  out.landDown.value_or(-1.0) >= kLandingDownMinMps && out.landDown.value_or(-1.0) <= kLandingDownMaxMps &&
                  out.cad == "CLEAR";
    out.fullVio = out.success && out.vioStart;
    return out;
}

}  // namespace boomBirds::evaluation
