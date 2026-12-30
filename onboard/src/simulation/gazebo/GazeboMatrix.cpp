#include "simulation/gazebo/GazeboMatrix.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds::gazebo {
namespace {

constexpr double kGeometryAtol = 1.0e-10;
constexpr double kFrontWallMatchToleranceM = 1.0e-9;

std::vector<double> parseNumberList(std::string_view text) {
    std::istringstream stream{std::string(text)};
    std::vector<double> values;
    std::string token;
    while (stream >> token) {
        double value = 0.0;
        const auto parsed = std::from_chars(token.data(), token.data() + token.size(), value,
                                            std::chars_format::general);
        if (parsed.ec != std::errc{} || parsed.ptr != token.data() + token.size() || !std::isfinite(value)) {
            throw std::invalid_argument("world motion parameters must be finite numbers");
        }
        values.push_back(value);
    }
    return values;
}

std::string tupleText(const MatrixCaseKey& key) {
    return "('" + key.scene + "', '" + key.motionProfile + "')";
}

std::map<std::string, int> expectedProcessExits() { return {{"openvins", 0}, {"depth", 0}, {"playback", 0}}; }

}  // namespace

bool MatrixGeometry::operator==(const MatrixGeometry& other) const {
    return width == other.width && height == other.height && fx == other.fx && fy == other.fy && cx == other.cx &&
           cy == other.cy && baselineM == other.baselineM && imageRateHz == other.imageRateHz &&
           imuRateHz == other.imuRateHz &&
           cameraToImuRotation.cwiseEqual(other.cameraToImuRotation).all() &&
           leftCameraPositionInImuM.cwiseEqual(other.leftCameraPositionInImuM).all() && seed == other.seed &&
           sensorNoise == other.sensorNoise;
}

MatrixGeometry makeMatrixGeometry(const SensorRig& rig, std::uint64_t seed, std::string sensorNoise) {
    MatrixGeometry geometry;
    geometry.width = rig.camera.width;
    geometry.height = rig.camera.height;
    geometry.fx = rig.camera.fx;
    geometry.fy = rig.camera.fy;
    geometry.cx = rig.camera.cx;
    geometry.cy = rig.camera.cy;
    geometry.baselineM = rig.baselineM;
    geometry.imageRateHz = rig.imageRateHz;
    geometry.imuRateHz = rig.imuRateHz;
    geometry.cameraToImuRotation = rig.cameraToImuRotation;
    geometry.leftCameraPositionInImuM = rig.leftCameraPositionFluM;
    geometry.seed = seed;
    geometry.sensorNoise = std::move(sensorNoise);
    return geometry;
}

bool MatrixCaseKey::operator<(const MatrixCaseKey& other) const {
    if (scene != other.scene) {
        return scene < other.scene;
    }
    return motionProfile < other.motionProfile;
}

bool MatrixCaseKey::operator==(const MatrixCaseKey& other) const {
    return scene == other.scene && motionProfile == other.motionProfile;
}

const std::vector<MatrixCaseKey>& expectedMatrixCases() {
    static const std::vector<MatrixCaseKey> cases{
        {"range_3m", "nominal"}, {"range_3m", "gentle"}, {"range_5m", "nominal"}, {"range_5m", "gentle"}};
    return cases;
}

MatrixCaseKey inferMatrixCaseFromWorld(const MatrixWorldEvidence& world, const std::vector<MotionProfile>& profiles) {
    if (!std::isfinite(world.frontWallPoseXM)) {
        throw std::invalid_argument("saved world has a non-finite front_wall pose");
    }
    std::string scene;
    if (std::abs(world.frontWallPoseXM - 3.2) <= kFrontWallMatchToleranceM) {
        scene = "range_3m";
    } else if (std::abs(world.frontWallPoseXM - 5.0) <= kFrontWallMatchToleranceM) {
        scene = "range_5m";
    } else {
        throw std::invalid_argument("saved world uses an unknown front_wall distance");
    }
    if (world.motionAmplitudes.size() != 6 || world.motionFrequencies.size() != 6) {
        throw std::invalid_argument("world uses unknown motion profile");
    }
    std::vector<std::string> matches;
    for (const MotionProfile& profile : profiles) {
        bool same = true;
        for (std::size_t index = 0; index < 6; ++index) {
            if (std::abs(world.motionAmplitudes[index] - profile.amplitudes[index]) > kGeometryAtol ||
                std::abs(world.motionFrequencies[index] - profile.frequencies[index]) > kGeometryAtol) {
                same = false;
                break;
            }
        }
        if (same) {
            matches.push_back(profile.name);
        }
    }
    if (matches.size() != 1) {
        throw std::invalid_argument("world uses unknown motion profile");
    }
    return MatrixCaseKey{scene, matches.front()};
}

MatrixCaseKey inferMatrixCaseFromSdf(std::string_view sdfText, const std::vector<MotionProfile>& profiles) {
    static const std::regex wallPattern(R"(<model\s+name="front_wall">[\s\S]*?<pose>\s*([^\s<]+))");
    static const std::regex motionPattern(
        R"(<plugin[^>]*name="boom_birds::SensorMotion"[^>]*>[\s\S]*?<amplitudes>([^<]+)</amplitudes>[\s\S]*?<frequencies>([^<]+)</frequencies>)");
    const std::string text(sdfText);
    std::smatch wallMatch;
    if (!std::regex_search(text, wallMatch, wallPattern)) {
        throw std::invalid_argument("saved world is missing a front_wall model pose");
    }
    MatrixWorldEvidence world;
    try {
        world.frontWallPoseXM = std::stod(wallMatch[1].str());
    } catch (const std::exception&) {
        throw std::invalid_argument("saved world has an invalid front_wall pose");
    }
    std::smatch motionMatch;
    if (!std::regex_search(text, motionMatch, motionPattern)) {
        throw std::invalid_argument("saved world is missing the SensorMotion plugin parameters");
    }
    world.motionAmplitudes = parseNumberList(motionMatch[1].str());
    world.motionFrequencies = parseNumberList(motionMatch[2].str());
    return inferMatrixCaseFromWorld(world, profiles);
}

MatrixSummary summarizeMatrix(const std::vector<MatrixRunEvidence>& runs,
                             const std::vector<MotionProfile>& motionProfiles) {
    MatrixSummary summary;
    const std::vector<MatrixCaseKey> expected = expectedMatrixCases();
    const std::set<MatrixCaseKey> expectedSet(expected.begin(), expected.end());
    std::set<MatrixCaseKey> seen;
    std::set<std::string> isolationErrors;
    std::vector<MatrixGeometry> geometries;
    std::vector<std::string> gates;
    std::set<std::string> estimatorProfiles;
    const std::set<std::string> truthTopics{std::string(kTruthOdometryTopic), std::string(kTruthDepthTopic)};
    const auto containsTruthTopic = [&truthTopics](const std::vector<std::string>& topics) {
        for (const std::string& topic : topics) {
            if (truthTopics.find(topic) != truthTopics.end()) {
                return true;
            }
        }
        return false;
    };
    for (const MatrixRunEvidence& run : runs) {
        MatrixRunResult row;
        if (run.selectedInputTopics.empty()) {
            row.truthIsolated = false;
            row.isolationReason = "missing playback input whitelist";
        } else if (containsTruthTopic(run.selectedInputTopics)) {
            row.truthIsolated = false;
            row.isolationReason = "playback whitelist includes evaluation truth";
        } else {
            row.truthIsolated = true;
        }
        if (!row.truthIsolated && row.isolationReason.has_value()) {
            isolationErrors.insert(*row.isolationReason);
        }
        row.exitOk = run.processExits == expectedProcessExits();
        row.visualOk = run.visualUpdatesObserved;
        row.fingerprintOk = run.fingerprintMatches;
        row.calibrationOk = run.calibrationMatches;
        bool caseValid = true;
        try {
            row.key = inferMatrixCaseFromSdf(run.worldSdfText, motionProfiles);
            if (!run.manifestScene.empty() && run.manifestScene != row.key.scene) {
                summary.errors.push_back("manifest does not match saved world");
                caseValid = false;
            }
            if (!run.manifestMotionProfile.empty() && run.manifestMotionProfile != row.key.motionProfile) {
                summary.errors.push_back("manifest does not match saved world");
                caseValid = false;
            }
            seen.insert(row.key);
            row.caseMatchesManifest = caseValid;
        } catch (const std::exception& error) {
            summary.errors.push_back(std::string("saved world case error: ") + error.what());
            caseValid = false;
            row.caseMatchesManifest = false;
        }
        geometries.push_back(run.geometry);
        gates.push_back(run.gatesFingerprint);
        estimatorProfiles.insert(run.estimatorProfileKey);
        row.passCase = run.evaluationPass && row.exitOk && row.visualOk && row.fingerprintOk &&
                        row.calibrationOk && row.truthIsolated && caseValid;
        summary.runs.push_back(row);
    }
    for (const std::string& reason : isolationErrors) {
        summary.errors.push_back(reason);
    }
    if (!geometries.empty() && geometries.front().sensorNoise != "disabled baseline") {
        summary.errors.push_back("matrix requires noiseless baseline");
    }
    std::vector<MatrixCaseKey> missing;
    for (const MatrixCaseKey& key : expectedSet) {
        if (seen.find(key) == seen.end()) {
            missing.push_back(key);
        }
    }
    if (!missing.empty()) {
        std::string list;
        for (const MatrixCaseKey& key : missing) {
            if (!list.empty()) {
                list += ", ";
            }
            list += tupleText(key);
        }
        summary.errors.push_back("missing combinations: [" + list + "]");
    }
    for (const MatrixCaseKey& key : seen) {
        if (expectedSet.find(key) == expectedSet.end()) {
            summary.errors.push_back("unexpected scene/motion combination");
            break;
        }
    }
    if (estimatorProfiles.size() != 1 && !runs.empty()) {
        summary.errors.push_back("runs use different estimator/depth profiles");
    }
    if (!geometries.empty()) {
        const MatrixGeometry& first = geometries.front();
        for (const MatrixGeometry& geometry : geometries) {
            if (!(geometry == first)) {
                summary.errors.push_back("sensor geometry, seed, noise or rates differ");
                break;
            }
        }
    }
    if (!gates.empty()) {
        const std::string& first = gates.front();
        for (const std::string& gate : gates) {
            if (gate != first) {
                summary.errors.push_back("acceptance gates differ");
                break;
            }
        }
    }
    summary.combinations = seen.size();
    summary.passMatrix = !summary.runs.empty() && summary.errors.empty() &&
                         std::all_of(summary.runs.begin(), summary.runs.end(),
                                     [](const MatrixRunResult& row) { return row.passCase; });
    return summary;
}

}  // namespace boomBirds::gazebo
