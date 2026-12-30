#pragma once

#include <atomic>
#include <filesystem>
#include <string>

#include "web/Http.hpp"
#include "web/PlanCore.hpp"
#include "web/Records.hpp"

namespace boomBirds::web {

/// 台站服务启动配置。只读记录来自 batch；静态前端来自 webRoot；/assets/ 来自 assetsRoot
/// （默认 batch/station-assets）；/speed.html 默认关闭（可选指向旧 heading 资源 replay.html）。
struct StationConfig {
    std::filesystem::path batch;
    std::filesystem::path webRoot;
    std::filesystem::path assetsRoot;
    std::filesystem::path speedHtml;
    std::string token;  ///< 空则启动时从 /dev/urandom 生成 48 位十六进制会话令牌
    int port{0};        ///< 实际监听端口，由 main 在绑定后 setPort；直接单测路由时显式设置
    HttpLimits limits;
    FieldProfile field;
};

/// 生成 24 字节（48 hex）会话令牌；读取 /dev/urandom 失败时抛 std::runtime_error，不使用弱随机回退。
std::string generateStationToken();

/// 旧 server.py Handler 的纯路由实现（不接触 socket）：鉴权/同源/Host、路径校验、JSON 错误语义、
/// POST 校验/导出、记录 GET、静态文件、健康检查。线程安全（仅依赖只读配置与 RecordStore 文件读取）。
class StationRouter {
public:
    explicit StationRouter(StationConfig config);

    void setPort(int port);
    int port() const;

    const StationConfig& config() const { return config_; }
    const std::string& token() const { return token_; }

    /// 永不抛异常；错误转 JSON {"error": ...} 与旧 server 状态码。
    HttpResponse handle(const HttpRequest& request);

private:
    HttpResponse route(const HttpRequest& request);
    HttpResponse handlePost(const HttpRequest& request);
    HttpResponse handleGet(const HttpRequest& request);
    HttpResponse healthResponse() const;
    HttpResponse serveFile(const std::filesystem::path& path, const std::string& contentType, bool immutableCache) const;
    std::filesystem::path resolveStaticFile(const std::filesystem::path& base, const std::string& relative) const;

    StationConfig config_;
    RecordStore store_;
    std::atomic<int> port_;
    std::string token_;
    std::filesystem::path webRoot_;
    std::filesystem::path assetsRoot_;
    std::filesystem::path speedHtml_;
};

}  // namespace boomBirds::web
