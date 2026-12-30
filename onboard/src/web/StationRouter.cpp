#include "web/StationRouter.hpp"

#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <fstream>
#include <set>
#include <string>
#include <unistd.h>
#include <utility>
#include <vector>

namespace boomBirds::web {
namespace {

constexpr std::uintmax_t kMaxStaticFileBytes = 64U * 1024U * 1024U;

std::string trimAscii(std::string value) {
    const auto notSpace = [](unsigned char c) {
        return c != ' ' && c != '\t' && c != '\n' && c != '\r' && c != '\v' && c != '\f';
    };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
    value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
    return value;
}

std::string lowerAscii(std::string value) {
    for (char& c : value) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return value;
}

bool constantTimeEquals(const std::string& left, const std::string& right) {
    if (left.size() != right.size()) {
        return false;
    }
    unsigned char difference = 0;
    for (std::size_t index = 0; index < left.size(); ++index) {
        difference = static_cast<unsigned char>(difference |
                                                (static_cast<unsigned char>(left[index]) ^
                                                 static_cast<unsigned char>(right[index])));
    }
    return difference == 0;
}

bool isAsciiOnly(const std::string& value) {
    for (const char c : value) {
        if (static_cast<unsigned char>(c) > 0x7FU) return false;
    }
    return true;
}

bool hasOnlyKeys(const Json& object, std::initializer_list<const char*> keys) {
    if (!object.isObject() || object.members().size() != keys.size()) {
        return false;
    }
    for (const char* key : keys) {
        if (!object.contains(key)) return false;
    }
    return true;
}

Json stringArray(const std::vector<std::string>& values) {
    Json array = Json::makeArray();
    for (const std::string& value : values) {
        array.push(Json(value));
    }
    return array;
}

std::filesystem::path absoluteLocal(const std::filesystem::path& input) {
    return std::filesystem::absolute(input).lexically_normal();
}

bool isLocalAbsolutePath(const std::filesystem::path& path) {
    std::error_code error;
    const std::filesystem::path canonical = std::filesystem::weakly_canonical(path, error);
    return !error && canonical == path;
}

bool isHex24(const std::string& text) {
    if (text.size() != 24) return false;
    for (const char c : text) {
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

std::vector<std::string> splitPath(const std::string& path) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (true) {
        const std::size_t slash = path.find('/', start);
        if (slash == std::string::npos) {
            parts.push_back(path.substr(start));
            break;
        }
        parts.push_back(path.substr(start, slash - start));
        start = slash + 1;
    }
    return parts;
}

std::vector<std::string> blockedList() {
    return {kBlockedTerrainClearance, kBlockedDetourInsertion, kBlockedTerrainWarnings, "simulation_jobs",
            "flat_world", "flat_preview", "return_control"};
}

}  // namespace

std::string generateStationToken() {
    static constexpr char kHex[] = "0123456789abcdef";
    unsigned char bytes[24] = {};
    const int fd = ::open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        throw std::runtime_error("cannot open /dev/urandom for station token");
    }
    std::size_t filled = 0;
    while (filled < sizeof(bytes)) {
        const ssize_t count = ::read(fd, bytes + filled, sizeof(bytes) - filled);
        if (count > 0) {
            filled += static_cast<std::size_t>(count);
            continue;
        }
        if (count < 0 && errno == EINTR) continue;
        ::close(fd);
        throw std::runtime_error("cannot read /dev/urandom for station token");
    }
    ::close(fd);
    std::string token;
    token.reserve(sizeof(bytes) * 2);
    for (const unsigned char byte : bytes) {
        token.push_back(kHex[(byte >> 4U) & 0x0FU]);
        token.push_back(kHex[byte & 0x0FU]);
    }
    return token;
}

StationRouter::StationRouter(StationConfig config)
    : config_(std::move(config)),
      store_(config_.batch),
      port_(config_.port),
      token_(config_.token.empty() ? generateStationToken() : config_.token) {
    if (config_.webRoot.empty()) {
        throw std::invalid_argument("web root is required (--web-root)");
    }
    webRoot_ = absoluteLocal(config_.webRoot);
    if (!isLocalAbsolutePath(webRoot_)) {
        throw std::invalid_argument("web-root must be a local path without symlink components");
    }
    if (config_.assetsRoot.empty()) {
        assetsRoot_ = store_.batch() / "station-assets";
    } else {
        assetsRoot_ = absoluteLocal(config_.assetsRoot);
        if (!isLocalAbsolutePath(assetsRoot_)) {
            throw std::invalid_argument("assets-root must be a local path without symlink components");
        }
    }
    if (!config_.speedHtml.empty()) {
        speedHtml_ = absoluteLocal(config_.speedHtml);
    }
}

void StationRouter::setPort(int port) { port_.store(port); }

int StationRouter::port() const { return port_.load(); }

HttpResponse StationRouter::handle(const HttpRequest& request) {
    try {
        return route(request);
    } catch (const StationError& error) {
        return makeErrorResponse(error.status(), error.what());
    } catch (const PlanBlockedError& error) {
        return makeErrorResponse(501, error.what());
    } catch (const PlanValidationError& error) {
        return makeErrorResponse(400, error.what());
    } catch (const JsonError&) {
        return makeErrorResponse(400, "请求参数错误");
    } catch (const std::exception&) {
        return makeErrorResponse(500, "本机文件或进程不可用");
    } catch (...) {
        return makeErrorResponse(500, "本机文件或进程不可用");
    }
}

HttpResponse StationRouter::route(const HttpRequest& request) {
    const std::string* host = request.header("host");
    if (host == nullptr) {
        return makeErrorResponse(403, "仅允许本站请求");
    }
    const std::string loopback = "127.0.0.1:" + std::to_string(port_.load());
    const std::string localhostName = "localhost:" + std::to_string(port_.load());
    if (*host != loopback && *host != localhostName) {
        return makeErrorResponse(403, "仅允许本站请求");
    }
    const std::string* origin = request.header("origin");
    if (origin != nullptr && *origin != "http://" + *host) {
        return makeErrorResponse(403, "仅允许本站请求");
    }
    for (const std::string& part : splitPath(request.path)) {
        if (!part.empty() && part.front() == '.') {
            return makeErrorResponse(404, "航次或文件不存在");
        }
    }
    if (request.method == "POST") {
        static const std::set<std::string> kPostPaths = {
            "/api/offline", "/api/flat", "/api/flat/start", "/api/flat/return",
            "/api/start", "/api/validate", "/api/return",
        };
        if (kPostPaths.count(request.path) == 0U) {
            HttpResponse response = makeErrorResponse(405, "方法不允许");
            response.headers.emplace_back("Allow", "GET, HEAD");
            return response;
        }
        if (!request.query.empty()) {
            return makeErrorResponse(404, "航次或文件不存在");
        }
        return handlePost(request);
    }
    if (request.method == "GET" || request.method == "HEAD") {
        return handleGet(request);
    }
    HttpResponse response = makeErrorResponse(405, "方法不允许");
    response.headers.emplace_back("Allow", "GET, HEAD, POST");
    return response;
}

HttpResponse StationRouter::handlePost(const HttpRequest& request) {
    const std::string* host = request.header("host");
    const std::string* origin = request.header("origin");
    const std::string* tokenHeader = request.header("x-bb-token");
    if (host == nullptr || origin == nullptr || *origin != "http://" + *host || tokenHeader == nullptr ||
        !isAsciiOnly(*tokenHeader) || !constantTimeEquals(*tokenHeader, token_)) {
        return makeErrorResponse(403, "请从本站刷新后重试");
    }
    const std::string* contentTypeHeader = request.header("content-type");
    std::string mediaType;
    if (contentTypeHeader != nullptr) {
        mediaType = *contentTypeHeader;
        const std::size_t semicolon = mediaType.find(';');
        if (semicolon != std::string::npos) {
            mediaType.resize(semicolon);
        }
        mediaType = lowerAscii(trimAscii(mediaType));
    }
    if (mediaType != "application/json") {
        return makeErrorResponse(415, "需要 JSON");
    }
    if (request.body.size() > config_.limits.maxBodyBytes) {
        return makeErrorResponse(413, "请求不能超过 16 KiB");
    }
    if (request.body.empty()) {
        return makeErrorResponse(400, "请求参数错误");
    }
    Json body;
    try {
        body = parseJson(request.body);
    } catch (const JsonError&) {
        return makeErrorResponse(400, "请求参数错误");
    }
    if (!body.isObject()) {
        return makeErrorResponse(400, "请求参数错误");
    }

    if (request.path == "/api/flat") {
        return makeErrorResponse(501, "BLOCKED: 空地预演生成依赖未迁移的 rmuc2027_flat_plan 与 flat_world"
                                      "（旧 Gazebo 仿真），新栈未执行，未写入任何场景或计划");
    }
    if (request.path == "/api/flat/start") {
        return makeErrorResponse(501, "BLOCKED: 空地仿真实时执行依赖旧 Gazebo/PX4 SITL 与 flat_flight 子进程，"
                                      "新栈未迁移，不启动任何进程");
    }
    if (request.path == "/api/flat/return") {
        return makeErrorResponse(501, "BLOCKED: 空地提前回库需要旧 flat_flight 运行时，新栈未迁移，"
                                      "未写入 return.request、未发送任何控制");
    }
    if (request.path == "/api/validate") {
        if (!hasOnlyKeys(body, {"mission"}) || !body.at("mission").isObject()) {
            return makeErrorResponse(400, "需要完整的航点任务");
        }
        const PlanValidationOutcome outcome = validatePlanForStation(body.at("mission"), config_.field);
        Json response = Json::object({
            {"mission", outcome.mission},
            {"warnings", stringArray(outcome.warnings)},
            {"inserted", Json::makeArray()},
            {"clearance_checked", Json(false)},
            {"blocked", stringArray(outcome.blocked)},
        });
        return makeJsonResponse(200, response);
    }
    if (request.path == "/api/offline") {
        return makeJsonResponse(200, offlineRouteForStation(body, config_.field));
    }
    if (request.path == "/api/return") {
        if (!hasOnlyKeys(body, {"id"}) || !body.at("id").isString()) {
            return makeErrorResponse(400, "请求参数错误");
        }
        const std::string id = body.at("id").stringValue();
        std::string source;
        const bool liveWaypoint = RecordStore::isLiveId(id, &source) && source == "WP";
        if (!liveWaypoint || store_.active() != id) {
            return makeErrorResponse(409, "只能让当前运行中的航点任务回库");
        }
        return makeErrorResponse(501, "BLOCKED: 回库控制需要旧 fly_plan.sh/fly_plan 运行时写 WP/return.request，"
                                      "新栈未迁移，未发送任何控制");
    }
    if (request.path == "/api/start") {
        if (hasOnlyKeys(body, {"id"})) {
            if (!body.at("id").isString() || !RecordStore::isFixedPlanId(body.at("id").stringValue())) {
                return makeErrorResponse(400, "未知的预设任务");
            }
            return makeErrorResponse(501, "BLOCKED: 固定复飞依赖旧 reproduce.sh 与 Gazebo/PX4 SITL，"
                                          "新栈未迁移，不启动任何进程");
        }
        if (!hasOnlyKeys(body, {"mission"}) || !body.at("mission").isObject()) {
            return makeErrorResponse(400, "需要完整的航点任务");
        }
        // 与旧实现一致：先做结构校验再进入启动；启动阶段被阻塞，不会写任务文件或启动子进程。
        (void)normalizePlan(body.at("mission"), config_.field);
        return makeErrorResponse(501, "BLOCKED: 航点任务执行依赖旧 fly_plan.sh 与 Gazebo/PX4 SITL，"
                                      "新栈未迁移，不写任务文件、不启动任何进程");
    }
    return makeErrorResponse(404, "航次或文件不存在");
}

HttpResponse StationRouter::healthResponse() const {
    const std::optional<std::string> active = store_.active();
    Json capabilities = Json::makeObject();
    capabilities.set("records", Json(true));
    capabilities.set("static_files", Json(true));
    capabilities.set("plan_validate", Json(true));
    capabilities.set("route_package", Json(true));
    capabilities.set("terrain_clearance", Json(false));
    capabilities.set("job_start", Json(false));
    capabilities.set("return_control", Json(false));
    capabilities.set("flat_jobs", Json(false));
    capabilities.set("flat_preview", Json(false));
    capabilities.set("tags_deck_overlay", Json(false));
    Json result = Json::makeObject();
    result.set("status", Json("ok"));
    result.set("service", Json("bb_station"));
    result.set("batch", Json(store_.batch().string()));
    result.set("web_root", Json(webRoot_.string()));
    result.set("assets_root", Json(assetsRoot_.string()));
    result.set("active", active.has_value() ? Json(*active) : Json(nullptr));
    result.set("capabilities", capabilities);
    result.set("blocked", stringArray(blockedList()));
    return makeJsonResponse(200, result);
}

HttpResponse StationRouter::serveFile(const std::filesystem::path& path, const std::string& contentType,
                                      bool immutableCache) const {
    if (contentType.empty() || !isRegularLocalFile(path)) {
        throw StationError(404, "航次或文件不存在");
    }
    std::error_code error;
    const std::uintmax_t size = std::filesystem::file_size(path, error);
    if (error || size > kMaxStaticFileBytes) {
        throw StationError(500, "本机文件或进程不可用");
    }
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw StationError(500, "本机文件或进程不可用");
    }
    std::string data(static_cast<std::size_t>(size), '\0');
    if (!data.empty()) {
        input.read(data.data(), static_cast<std::streamsize>(data.size()));
        if (!input) {
            data.resize(static_cast<std::size_t>(input.gcount()));
        }
    }
    HttpResponse response;
    response.status = 200;
    response.contentType = contentType;
    response.body = std::move(data);
    if (immutableCache) {
        response.cacheControl = "private, max-age=86400, immutable";
    } else if (contentType.rfind("application/json", 0) == 0) {
        // 与旧 headers_for 一致：JSON 文件也不缓存。
        response.cacheControl = "no-store";
    } else {
        response.cacheControl = "no-cache";
    }
    return response;
}

std::filesystem::path StationRouter::resolveStaticFile(const std::filesystem::path& base,
                                                       const std::string& relative) const {
    if (!relative.empty() && relative.front() == '/') {
        return {};
    }
    const std::filesystem::path name = relative.empty() ? std::filesystem::path("index.html")
                                                         : std::filesystem::path(relative);
    const std::filesystem::path target = (base / name).lexically_normal();
    const std::filesystem::path normalizedBase = base.lexically_normal();
    const std::string baseText = normalizedBase.string();
    const std::string targetText = target.string();
    if (targetText.size() <= baseText.size() || targetText.compare(0, baseText.size(), baseText) != 0 ||
        targetText[baseText.size()] != '/') {
        return {};
    }
    std::error_code error;
    const std::filesystem::path canonicalBase = std::filesystem::weakly_canonical(normalizedBase, error);
    if (error || !std::filesystem::is_directory(canonicalBase, error) || error) {
        return {};
    }
    if (!isRegularLocalFile(target)) {
        return {};
    }
    const std::filesystem::path canonicalTarget = std::filesystem::canonical(target, error);
    if (error) {
        return {};
    }
    const std::string canonicalBaseText = canonicalBase.string();
    const std::string canonicalTargetText = canonicalTarget.string();
    if (canonicalTargetText.size() <= canonicalBaseText.size() ||
        canonicalTargetText.compare(0, canonicalBaseText.size(), canonicalBaseText) != 0 ||
        canonicalTargetText[canonicalBaseText.size()] != '/') {
        return {};
    }
    return target;
}

HttpResponse StationRouter::handleGet(const HttpRequest& request) {
    const std::string& path = request.path;
    if (path == "/api/health") {
        return healthResponse();
    }
    if (path == "/api/plans") {
        return makeJsonResponse(200, store_.fixedPlans());
    }
    if (path == "/api/runs") {
        return makeJsonResponse(200, store_.runs(token_));
    }
    if (path.rfind("/api/run/", 0) == 0) {
        const std::string name = path.substr(9);
        if (!name.empty() && name.find('/') == std::string::npos) {
            std::size_t after = 0;
            if (!request.query.empty()) {
                const std::string prefix = "after=";
                if (request.query.rfind(prefix, 0) != 0) {
                    return makeErrorResponse(400, "请求参数错误");
                }
                const std::string digits = request.query.substr(prefix.size());
                if (digits.empty() || digits.size() > 9) {
                    return makeErrorResponse(400, "请求参数错误");
                }
                for (const char c : digits) {
                    if (c < '0' || c > '9') {
                        return makeErrorResponse(400, "请求参数错误");
                    }
                }
                after = static_cast<std::size_t>(std::stoul(digits));
            }
            return makeJsonResponse(200, store_.run(name, after));
        }
    }
    if (path.rfind("/api/image/", 0) == 0) {
        const std::string rest = path.substr(11);
        const std::size_t slash = rest.find('/');
        if (slash != std::string::npos && rest.find('/', slash + 1) == std::string::npos && slash > 0 &&
            slash + 1 < rest.size()) {
            const std::string name = rest.substr(0, slash);
            const std::string fileName = rest.substr(slash + 1);
            if (matchImageName(fileName).has_value()) {
                const std::filesystem::path file = store_.imageFile(name, fileName);
                return serveFile(file, contentTypeForPath(fileName), true);
            }
        }
        return makeErrorResponse(404, "航次或文件不存在");
    }
    if (path.rfind("/api/flat/", 0) == 0) {
        const std::string rest = path.substr(10);
        const std::size_t slash = rest.find('/');
        if (slash != std::string::npos && rest.find('/', slash + 1) == std::string::npos && slash > 0 &&
            slash + 1 < rest.size()) {
            const std::string id = rest.substr(0, slash);
            const std::string tail = rest.substr(slash + 1);
            if (isHex24(id) && (tail == "world.sdf" || tail == "live" || tail == "front.jpg")) {
                if (tail == "live") {
                    return makeJsonResponse(200, store_.flatLive(id));
                }
                const std::filesystem::path file = store_.flatFile(id, tail);
                return serveFile(file, contentTypeForPath(tail), false);
            }
        }
        return makeErrorResponse(404, "航次或文件不存在");
    }
    if (path == "/speed.html") {
        if (speedHtml_.empty()) {
            return makeErrorResponse(404, "航次或文件不存在");
        }
        return serveFile(speedHtml_, contentTypeForPath(speedHtml_.string()), false);
    }
    if (path.rfind("/api/", 0) == 0) {
        return makeErrorResponse(404, "航次或文件不存在");
    }
    const std::filesystem::path file = resolveStaticFile(
        path.rfind("/assets/", 0) == 0 ? assetsRoot_ : webRoot_,
        path.rfind("/assets/", 0) == 0 ? path.substr(8) : path.substr(1));
    if (file.empty()) {
        return makeErrorResponse(404, "航次或文件不存在");
    }
    return serveFile(file, contentTypeForPath(file.string()), false);
}

}  // namespace boomBirds::web
