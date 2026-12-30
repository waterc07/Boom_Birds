#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "web/Json.hpp"

namespace boomBirds::web {

/// HTTP 层上限：默认值与旧台站语义一致（16 KiB 请求体、Host/Origin 同源、JSON-only POST），
/// 另加请求行/头/行数/超时/排队上限，防慢速与超大请求占用本机服务资源。
struct HttpLimits {
    std::size_t maxRequestLineBytes{8 * 1024};
    std::size_t maxHeaderBytes{32 * 1024};
    std::size_t maxHeaderCount{100};
    std::size_t maxBodyBytes{16 * 1024};
    int ioTimeoutMs{5000};
    std::size_t maxPendingConnections{32};
};

/// HTTP 解析/协议错误，携带建议响应码（400/408/413/414/431/505）。
class HttpParseError : public std::runtime_error {
public:
    HttpParseError(int status, const std::string& message);
    int status() const;
private:
    int status_;
};

struct HttpRequest {
    std::string method;
    std::string target;
    std::string path;   ///< 百分号解码后的路径（用于路由）
    std::string query;  ///< 未解码的查询串（不含 '?'）
    std::vector<std::pair<std::string, std::string>> headers;  ///< 头部名统一小写，保持出现顺序
    std::string body;

    /// 返回首个同名头部值；不存在返回 nullptr。
    const std::string* header(std::string_view name) const;
    std::vector<std::string> headerValues(std::string_view name) const;
};

struct HttpResponse {
    int status{200};
    std::string contentType{"application/json; charset=utf-8"};
    std::string body;
    std::string cacheControl{"no-store"};
    std::vector<std::pair<std::string, std::string>> headers;
};

/// 解析请求行与头部（不含结尾空行与 body）；对方法 token、HTTP 版本、Content-Length 唯一性、
/// Transfer-Encoding 存在性、头部大小/数量/控制字符执行严格校验。
struct HttpHead {
    std::string method;
    std::string target;
    std::string version;
    std::vector<std::pair<std::string, std::string>> headers;
    std::size_t contentLength{0};
    bool hasContentLength{false};
    bool hasTransferEncoding{false};

    const std::string* header(std::string_view name) const;
    std::vector<std::string> headerValues(std::string_view name) const;
};

HttpHead parseHttpHead(std::string_view head, const HttpLimits& limits);

/// 测试/纯函数入口：从完整原始请求（含 CRLFCRLF 与 body）解析 HttpRequest，校验 body 长度与限制。
HttpRequest parseHttpRequest(std::string_view raw, const HttpLimits& limits);

std::string httpStatusText(int status);
std::string serializeHttpResponse(const HttpResponse& response, bool omitBody);

HttpResponse makeJsonResponse(int status, const Json& body);
HttpResponse makeErrorResponse(int status, const std::string& message);

using HttpHandler = std::function<HttpResponse(const HttpRequest&)>;

/// 最小 POSIX TCP HTTP/1.0 服务器：仅绑定 127.0.0.1；固定工作线程池 + 有界待处理连接队列
/// （队列满直接关闭新连接作为背压）；每连接只处理一个请求并关闭（Connection: close）；
/// 读/写带绝对截止时间；停止时停止 accept、丢弃排队连接、等待在途请求退出、RAII 关闭 fd。
/// SIGPIPE 由 main 忽略，发送使用 MSG_NOSIGNAL；库本身不安装进程级信号处理器。
class HttpServer {
public:
    HttpServer(HttpHandler handler, HttpLimits limits, int port, std::size_t workerThreads = 2,
               std::function<void(int)> onBound = {});
    ~HttpServer();
    HttpServer(const HttpServer&) = delete;
    HttpServer& operator=(const HttpServer&) = delete;

    /// 绑定 127.0.0.1:port（port=0 取临时端口）并启动 accept 线程与工作线程。失败抛 std::runtime_error。
    void start();
    /// 幂等关闭：停止 accept、关闭排队连接、等待在途连接结束（受 ioTimeoutMs 约束）、join 线程、关闭监听 fd。
    void stop();

    int port() const;
    bool started() const;
    std::uint64_t servedRequests() const;
    std::uint64_t rejectedConnections() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds::web
