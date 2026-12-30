#include "hal/sitl/SihGuard.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace boomBirds::sitl {
namespace {

bool endsWith(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string lowerAscii(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char character : text) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(character))));
    }
    return out;
}

std::string trimmed(std::string_view text) {
    std::size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return std::string{text.substr(begin, end - begin)};
}

bool containsAny(const std::string& text, std::initializer_list<const char*> needles) {
    for (const char* needle : needles) {
        if (text.find(needle) != std::string::npos) {
            return true;
        }
    }
    return false;
}

bool readEnvironmentFile(const std::filesystem::path& path, std::unordered_map<std::string, std::string>& variables) {
    std::ifstream environ(path, std::ios::binary);
    if (!environ) {
        return false;
    }
    const std::string bytes((std::istreambuf_iterator<char>(environ)), std::istreambuf_iterator<char>());
    std::size_t begin = 0;
    while (begin < bytes.size()) {
        std::size_t end = bytes.find('\0', begin);
        if (end == std::string::npos) {
            end = bytes.size();
        }
        const std::string entry = bytes.substr(begin, end - begin);
        const std::size_t equals = entry.find('=');
        if (equals != std::string::npos) {
            variables[entry.substr(0, equals)] = entry.substr(equals + 1);
        }
        begin = end + 1;
    }
    return true;
}

SihTruthDecision truthReject(SihTruthReject reject, std::string detail) {
    SihTruthDecision decision;
    decision.accepted = false;
    decision.reject = reject;
    decision.detail = std::move(detail);
    decision.sourceLabel = kSihTruthSourceLabel;
    return decision;
}

RecordedAlignmentResult alignmentFailure(std::string reason) {
    RecordedAlignmentResult result;
    result.ok = false;
    result.reason = std::move(reason);
    return result;
}

}  // namespace

ProcessCheckResult checkSihProcess(int pid, const std::filesystem::path& procRoot) {
    if (pid <= 0) {
        return ProcessCheckResult{false, "pid_invalid"};
    }
    std::error_code error;
    const std::filesystem::path processRoot = procRoot / std::to_string(pid);
    if (!std::filesystem::exists(processRoot, error) || error) {
        return ProcessCheckResult{false, "process_missing"};
    }
    // 与旧 verifySihProcess 一致：解析 /proc/<pid>/exe，并要求可执行文件位于 PX4 SITL 构建路径。
    const std::filesystem::path executable = std::filesystem::canonical(processRoot / "exe", error);
    if (error || executable.empty()) {
        return ProcessCheckResult{false, "exe_unreadable"};
    }
    if (!endsWith(executable.string(), kSihExecutableSuffix)) {
        return ProcessCheckResult{false, "exe_not_px4_sitl"};
    }
    std::unordered_map<std::string, std::string> variables;
    if (!readEnvironmentFile(processRoot / "environ", variables)) {
        return ProcessCheckResult{false, "environ_unreadable"};
    }
    if (variables["PX4_SIM_MODEL"] != kSihSimModel) {
        return ProcessCheckResult{false, "env_px4_sim_model_mismatch"};
    }
    if (variables["PX4_SIMULATOR"] != kSihSimulator) {
        return ProcessCheckResult{false, "env_px4_simulator_mismatch"};
    }
    if (variables["PX4_SYS_AUTOSTART"] != kSihSysAutostart) {
        return ProcessCheckResult{false, "env_px4_sys_autostart_mismatch"};
    }
    return ProcessCheckResult{true, ""};
}

bool verifySihProcess(int pid, const std::filesystem::path& procRoot) {
    return checkSihProcess(pid, procRoot).ok;
}

Status readSihPidFile(const std::filesystem::path& path, int& pid) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Status::error("sih_pid_file_unreadable:" + path.string());
    }
    std::string text;
    text.resize(64);
    input.read(text.data(), static_cast<std::streamsize>(text.size()));
    const std::streamsize count = input.gcount();
    if (count <= 0) {
        return Status::error("sih_pid_file_empty:" + path.string());
    }
    text.resize(static_cast<std::size_t>(count));
    const std::string body = trimmed(text);
    if (body.empty()) {
        return Status::error("sih_pid_file_empty:" + path.string());
    }
    long long value = 0;
    for (const char character : body) {
        if (character < '0' || character > '9') {
            return Status::error("sih_pid_file_invalid:" + path.string());
        }
        value = value * 10 + (character - '0');
        if (value > 2147483647LL) {
            return Status::error("sih_pid_file_invalid:" + path.string());
        }
    }
    if (value <= 0) {
        return Status::error("sih_pid_file_invalid:" + path.string());
    }
    pid = static_cast<int>(value);
    return Status::ok();
}

RunningSimulationProcesses detectRunningSimulationProcesses(const std::filesystem::path& procRoot) {
    RunningSimulationProcesses result;
    std::error_code error;
    for (std::filesystem::directory_iterator iterator(procRoot, error), end; !error && iterator != end;
         iterator.increment(error)) {
        const std::string name = iterator->path().filename().string();
        if (name.empty() ||
            !std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isdigit(c) != 0; })) {
            continue;
        }
        std::error_code exeError;
        const std::filesystem::path executable = std::filesystem::canonical(iterator->path() / "exe", exeError);
        if (exeError || executable.filename() != "px4") {
            continue;
        }
        std::unordered_map<std::string, std::string> variables;
        if (!readEnvironmentFile(iterator->path() / "environ", variables)) {
            continue;
        }
        const std::string model = variables["PX4_SIM_MODEL"];
        const std::string simulator = variables["PX4_SIMULATOR"];
        // 只按 PX4_* 仿真模型/simulator 标记识别，不把普通 px4 进程或真机链路误判为 SITL/SIH。
        if (simulator == kSihSimulator || model.rfind("sihsim_", 0) == 0) {
            result.sih = true;
        }
        if (simulator == "gz" || model.rfind("gz_", 0) == 0) {
            result.sitl = true;
        }
        if (result.sih && result.sitl) {
            break;
        }
    }
    return result;
}

Matrix3 LocalFrameAlignment::rotation() const {
    if (!std::isfinite(yawOffsetRad)) {
        throw std::invalid_argument("LocalFrameAlignment: non-finite yawOffsetRad");
    }
    const double cosine = std::cos(yawOffsetRad);
    const double sine = std::sin(yawOffsetRad);
    // Rz(-yaw) * diag(1,-1,-1)，与旧 px4_frames.rosLocalToNedRotation 一致。
    Matrix3 rz;
    rz << cosine, sine, 0.0,
        -sine, cosine, 0.0,
        0.0, 0.0, 1.0;
    Matrix3 flip = Matrix3::Zero();
    flip(0, 0) = 1.0;
    flip(1, 1) = -1.0;
    flip(2, 2) = -1.0;
    return rz * flip;
}

Vec3 LocalFrameAlignment::positionRosToNed(const Vec3& positionRosM) const {
    if (!positionRosM.allFinite() || !translationM.allFinite()) {
        throw std::invalid_argument("LocalFrameAlignment: non-finite position or translation");
    }
    return rotation() * (positionRosM - translationM);
}

Vec3 LocalFrameAlignment::positionNedToRos(const Vec3& positionNedM) const {
    if (!positionNedM.allFinite() || !translationM.allFinite()) {
        throw std::invalid_argument("LocalFrameAlignment: non-finite position or translation");
    }
    return rotation().transpose() * positionNedM + translationM;
}

RecordedAlignmentResult recordedAlignment(const std::vector<RecordedAlignmentRow>& rows) {
    bool haveAlignment = false;
    Vec3 translation = Vec3::Zero();
    double yawOffsetRad = 0.0;
    for (const RecordedAlignmentRow& row : rows) {
        // 重启失效声明优先于 position_allowed 过滤：旧实现先检查该标记。
        if (row.invalidatedAfterPx4Restart) {
            return alignmentFailure("recorded alignment reset after PX4 restart");
        }
        if (!row.positionAllowed) {
            continue;
        }
        if (!row.translationM.has_value() || !row.yawOffsetRad.has_value() ||
            !row.translationM->allFinite() || !std::isfinite(*row.yawOffsetRad)) {
            return alignmentFailure("recorded alignment is invalid");
        }
        if (!haveAlignment) {
            translation = *row.translationM;
            yawOffsetRad = *row.yawOffsetRad;
            haveAlignment = true;
        } else if (translation != *row.translationM || yawOffsetRad != *row.yawOffsetRad) {
            return alignmentFailure("recorded alignment missing or changed");
        }
    }
    if (!haveAlignment) {
        return alignmentFailure("recorded alignment missing or changed");
    }
    RecordedAlignmentResult result;
    result.ok = true;
    result.alignment.yawOffsetRad = yawOffsetRad;
    result.alignment.translationM = translation;
    result.alignment.source = "recorded control status";
    return result;
}

const char* toString(SihTruthReject reject) {
    switch (reject) {
        case SihTruthReject::None: return "none";
        case SihTruthReject::Unavailable: return "sih_truth_unavailable";
        case SihTruthReject::Stale: return "sih_truth_stale";
        case SihTruthReject::SourceTimeUnobserved: return "source_time_unobserved";
        case SihTruthReject::SourceTimeNotIncreasing: return "source_time_not_increasing";
        case SihTruthReject::Px4RestartLatched: return "px4_restart_epoch_changed";
        case SihTruthReject::InvalidConfig: return "invalid_config";
    }
    return "unknown";
}

Status validateSihTruthConfig(const SihTruthConfig& config) {
    if (!std::isfinite(config.maxStateAgeS) || config.maxStateAgeS <= 0.0) {
        return Status::error("sih_truth.max_state_age_s must be finite and > 0");
    }
    if (!config.worldOriginRosM.allFinite()) {
        return Status::error("sih_truth.world_origin_ros_m must be 3 finite components");
    }
    return Status::ok();
}

SihTruthGuard::SihTruthGuard(SihTruthConfig config) : config_(config) {
    const Status status = validateSihTruthConfig(config_);
    if (!status.isOk()) {
        throw std::invalid_argument("SihTruthGuard: " + status.message());
    }
}

SihTruthDecision SihTruthGuard::evaluate(const SihTruthSample& sample) {
    if (latched_) {
        return truthReject(SihTruthReject::Px4RestartLatched, "px4_restart_latched");
    }
    // 先记首次连接 epoch，再拒绝重启后的 epoch；重启闭锁后不因后续样本匹配而恢复。
    if (firstEpoch_.has_value() && sample.restartEpoch != *firstEpoch_) {
        latched_ = true;
        return truthReject(SihTruthReject::Px4RestartLatched, "px4_restart_epoch_changed");
    }
    if (!firstEpoch_.has_value() && sample.connected) {
        firstEpoch_ = sample.restartEpoch;
    }
    if (!sample.connected) {
        return truthReject(SihTruthReject::Unavailable, "connected=false");
    }
    if (!sample.positionNedM.has_value() || !sample.velocityNedMs.has_value() ||
        !sample.yawRad.has_value() || !sample.rollRad.has_value() || !sample.pitchRad.has_value()) {
        return truthReject(SihTruthReject::Unavailable, "state_field_missing");
    }
    if (!sample.positionNedM->allFinite() || !sample.velocityNedMs->allFinite() ||
        !std::isfinite(*sample.yawRad) || !std::isfinite(*sample.rollRad) ||
        !std::isfinite(*sample.pitchRad)) {
        return truthReject(SihTruthReject::Unavailable, "state_field_nonfinite");
    }
    if (!sample.positionAgeS.has_value() || !sample.attitudeAgeS.has_value()) {
        return truthReject(SihTruthReject::Unavailable, "state_age_missing");
    }
    if (!std::isfinite(*sample.positionAgeS) || !std::isfinite(*sample.attitudeAgeS) ||
        *sample.positionAgeS < 0.0 || *sample.attitudeAgeS < 0.0) {
        return truthReject(SihTruthReject::Stale, "state_age_invalid");
    }
    if (*sample.positionAgeS > config_.maxStateAgeS || *sample.attitudeAgeS > config_.maxStateAgeS) {
        return truthReject(SihTruthReject::Stale, "state_age_exceeded");
    }
    if (!sample.positionReceivedMonoS.has_value() || !sample.attitudeReceivedMonoS.has_value()) {
        return truthReject(SihTruthReject::SourceTimeUnobserved, "source_time_missing");
    }
    if (!std::isfinite(*sample.positionReceivedMonoS) ||
        !std::isfinite(*sample.attitudeReceivedMonoS)) {
        return truthReject(SihTruthReject::SourceTimeUnobserved, "source_time_nonfinite");
    }
    const std::pair<double, double> sourceTimes{*sample.positionReceivedMonoS,
                                                *sample.attitudeReceivedMonoS};
    if (lastSourceTimes_.has_value() &&
        (sourceTimes.first <= lastSourceTimes_->first ||
         sourceTimes.second <= lastSourceTimes_->second)) {
        // 重复时间戳不能对应另一帧几何；不更新基准，也不发布真值。
        return truthReject(SihTruthReject::SourceTimeNotIncreasing, "source_time_not_increasing");
    }
    lastSourceTimes_ = sourceTimes;
    SihTruthDecision decision;
    decision.accepted = true;
    decision.reject = SihTruthReject::None;
    decision.detail.clear();
    decision.sourceLabel = kSihTruthSourceLabel;
    return decision;
}

const char* toString(EvidenceStage stage) {
    switch (stage) {
        case EvidenceStage::Preflight: return "preflight";
        case EvidenceStage::Startup: return "startup";
        case EvidenceStage::Sensor: return "sensor";
        case EvidenceStage::Control: return "control";
        case EvidenceStage::Mission: return "mission";
        case EvidenceStage::Shutdown: return "shutdown";
    }
    return "unknown";
}

Status validateEvidenceProvenance(const EvidenceProvenance& provenance) {
    const std::string source = lowerAscii(trimmed(provenance.source));
    if (source.empty()) {
        return Status::error("evidence_source_empty");
    }
    const Environment environment = provenance.environment;
    std::string environmentName = toString(environment);
    if (environmentName == "unknown") {
        return Status::error("evidence_environment_invalid");
    }
    if (environment == Environment::RealHardware) {
        if (provenance.truthDerived) {
            return Status::error("truth_evidence_forbidden_in_real_hardware");
        }
        if (provenance.testOnly) {
            return Status::error("test_only_evidence_forbidden_in_real_hardware");
        }
        if (containsAny(source, {"sih", "sitl", "truth", "test_only"})) {
            return Status::error("sih_or_truth_evidence_forbidden_in_real_hardware");
        }
    }
    if (provenance.truthDerived) {
        if (environment != Environment::Sitl && environment != Environment::Sih) {
            return Status::error("truth_evidence_requires_sitl_or_sih_environment");
        }
        if (!provenance.testOnly) {
            return Status::error("truth_evidence_must_be_test_only");
        }
        // 真值证据必须带对应环境的真值标签；不能匿名成 OpenVINS/MAVROS 或真实硬件。
        const bool labelMatches = environment == Environment::Sih ? containsAny(source, {"sih_truth"})
                                                                   : containsAny(source, {"sitl_truth"});
        if (!labelMatches) {
            return Status::error("truth_source_label_mismatch");
        }
        if (containsAny(source, {"openvins", "open_vins", "vio", "mavros", "real_hardware"})) {
            return Status::error("truth_mislabeled_as_estimator_or_hardware");
        }
    } else {
        if (containsAny(source, {"truth"})) {
            return Status::error("truth_source_label_without_truth_flag");
        }
        if (environment != Environment::Sitl && environment != Environment::Sih &&
            containsAny(source, {"sih", "sitl"})) {
            return Status::error("sih_or_sitl_evidence_forbidden_in_" + environmentName);
        }
    }
    return Status::ok();
}

}  // namespace boomBirds::sitl
