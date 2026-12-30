#include "web/Http.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace boomBirds::web {
namespace {

using Clock = std::chrono::steady_clock;

std::string lowerAscii(std::string value) {
    for (char& c : value) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return value;
}

bool isTokenChar(unsigned char c) {
    if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')) return true;
    switch (c) {
        case '!': case '#': case '$': case '%': case '&': case '\'': case '*': case '+': case '-':
        case '.': case '^': case '_': case '\x60': case '|': case '~':
            return true;
        default:
            return false;
    }
}

std::string_view trimOws(std::string_view value) {
    while (!value.empty() && (value.front() == ' ' || value.front() == '\t')) value.remove_prefix(1);
    while (!value.empty() && (value.back() == ' ' || value.back() == '\t')) value.remove_suffix(1);
    return value;
}

int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

std::string percentDecode(std::string_view raw) {
    std::string out;
    out.reserve(raw.size());
    for (std::size_t index = 0; index < raw.size(); ++index) {
        if (raw[index] == '%' && index + 2 < raw.size()) {
            const int high = hexDigit(raw[index + 1]);
            const int low = hexDigit(raw[index + 2]);
            if (high >= 0 && low >= 0) {
                out.push_back(static_cast<char>((high << 4) | low));
                index += 2;
                continue;
            }
        }
        out.push_back(raw[index]);
    }
    return out;
}

struct ParsedTarget {
    std::string path;
    std::string query;
};

ParsedTarget parseRequestTarget(const std::string& target) {
    if (target.empty() || target[0] != '/') {
        throw HttpParseError(400, "请求参数错误");
    }
    if (target.size() >= 2 && target[1] == '/') {
        // 旧 server 用 urlsplit；'//host/path' 会解析出 netloc 并被拒绝。
        throw HttpParseError(400, "请求参数错误");
    }
    std::string withoutFragment = target;
    const std::size_t hash = withoutFragment.find('#');
    if (hash != std::string::npos) {
        withoutFragment.resize(hash);
    }
    std::string rawPath = withoutFragment;
    std::string rawQuery;
    const std::size_t question = withoutFragment.find('?');
    if (question != std::string::npos) {
        rawPath = withoutFragment.substr(0, question);
        rawQuery = withoutFragment.substr(question + 1);
    }
    std::string decoded = percentDecode(rawPath);
    if (decoded.empty() || decoded[0] != '/') {
        throw HttpParseError(400, "请求参数错误");
    }
    for (const char raw : decoded) {
        const unsigned char c = static_cast<unsigned char>(raw);
        if (c == 0U || c == '\\' || c < 0x20U || c == 0x7FU) {
            throw HttpParseError(400, "请求参数错误");
        }
    }
    return ParsedTarget{std::move(decoded), std::move(rawQuery)};
}

std::uint64_t parseUnsignedDecimal(std::string_view text, bool& ok) {
    ok = false;
    if (text.empty()) return 0;
    std::uint64_t value = 0;
    for (const char c : text) {
        if (c < '0' || c > '9') return 0;
        const std::uint64_t digit = static_cast<std::uint64_t>(c - '0');
        if (value > (UINT64_MAX - digit) / 10U) return 0;
        value = value * 10U + digit;
    }
    ok = true;
    return value;
}

class UniqueFd {
public:
    explicit UniqueFd(int fd = -1) : fd_(fd) {}
    ~UniqueFd() { reset(); }
    UniqueFd(const UniqueFd&) = delete;
    UniqueFd& operator=(const UniqueFd&) = delete;
    int get() const { return fd_; }
    int release() {
        const int value = fd_;
        fd_ = -1;
        return value;
    }
    void reset(int fd = -1) {
        if (fd_ >= 0) {
            ::close(fd_);
        }
        fd_ = fd;
    }
private:
    int fd_{-1};
};

struct Deadline {
    Clock::time_point at;
    int remainingMs() const {
        const auto now = Clock::now();
        if (now >= at) return 0;
        const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(at - now).count();
        return static_cast<int>(std::min<long long>(millis, 60000));
    }
    bool expired() const { return Clock::now() >= at; }
};

void setSocketTimeout(int fd, int option, int milliseconds) {
    const int bounded = std::max(1, milliseconds);
    timeval value{};
    value.tv_sec = bounded / 1000;
    value.tv_usec = (bounded % 1000) * 1000;
    ::setsockopt(fd, SOL_SOCKET, option, &value, sizeof(value));
}

bool sendAll(int fd, std::string_view data, const Deadline& deadline) {
    std::size_t sent = 0;
    while (sent < data.size()) {
        const int remaining = deadline.remainingMs();
        if (remaining <= 0) return false;
        setSocketTimeout(fd, SO_SNDTIMEO, remaining);
        const ssize_t written = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (written > 0) {
            sent += static_cast<std::size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR) continue;
        return false;
    }
    return true;
}

void drainUnread(int fd, std::size_t limit) {
    if (limit == 0) return;
    char buffer[4096];
    std::size_t drained = 0;
    const auto deadline = Clock::now() + std::chrono::milliseconds(100);
    while (drained < limit) {
        const auto now = Clock::now();
        if (now >= deadline) break;
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        setSocketTimeout(fd, SO_RCVTIMEO, static_cast<int>(std::max<long long>(1, remaining)));
        const std::size_t want = std::min(sizeof(buffer), limit - drained);
        const ssize_t count = ::recv(fd, buffer, want, 0);
        if (count <= 0) break;
        drained += static_cast<std::size_t>(count);
    }
}

void sendResponseAndClose(int fd, const HttpResponse& response, bool omitBody, const HttpLimits& limits,
                          std::size_t unreadBodyLimit) {
    const std::string data = serializeHttpResponse(response, omitBody);
    const Deadline deadline{Clock::now() + std::chrono::milliseconds(limits.ioTimeoutMs)};
    sendAll(fd, data, deadline);
    ::shutdown(fd, SHUT_WR);
    if (unreadBodyLimit > 0) {
        drainUnread(fd, unreadBodyLimit);
    }
}

}  // namespace

HttpParseError::HttpParseError(int status, const std::string& message)
    : std::runtime_error(message), status_(status) {}

int HttpParseError::status() const { return status_; }

const std::string* HttpRequest::header(std::string_view name) const {
    const std::string key = lowerAscii(std::string(name));
    for (const auto& entry : headers) {
        if (entry.first == key) return &entry.second;
    }
    return nullptr;
}

std::vector<std::string> HttpRequest::headerValues(std::string_view name) const {
    const std::string key = lowerAscii(std::string(name));
    std::vector<std::string> values;
    for (const auto& entry : headers) {
        if (entry.first == key) values.push_back(entry.second);
    }
    return values;
}

const std::string* HttpHead::header(std::string_view name) const {
    const std::string key = lowerAscii(std::string(name));
    for (const auto& entry : headers) {
        if (entry.first == key) return &entry.second;
    }
    return nullptr;
}

std::vector<std::string> HttpHead::headerValues(std::string_view name) const {
    const std::string key = lowerAscii(std::string(name));
    std::vector<std::string> values;
    for (const auto& entry : headers) {
        if (entry.first == key) values.push_back(entry.second);
    }
    return values;
}

HttpHead parseHttpHead(std::string_view head, const HttpLimits& limits) {
    if (head.size() + 4 > limits.maxHeaderBytes) {
        throw HttpParseError(431, "请求头过大");
    }
    const std::size_t lineEnd = head.find("\r\n");
    const std::string_view requestLine = lineEnd == std::string_view::npos ? head : head.substr(0, lineEnd);
    if (requestLine.size() > limits.maxRequestLineBytes) {
        throw HttpParseError(414, "请求行过长");
    }
    if (requestLine.empty() || requestLine.find('\r') != std::string_view::npos ||
        requestLine.find('\n') != std::string_view::npos) {
        throw HttpParseError(400, "请求参数错误");
    }
    const std::size_t firstSpace = requestLine.find(' ');
    if (firstSpace == std::string_view::npos || firstSpace == 0) {
        throw HttpParseError(400, "请求参数错误");
    }
    const std::string_view method = requestLine.substr(0, firstSpace);
    for (const char c : method) {
        if (!isTokenChar(static_cast<unsigned char>(c))) {
            throw HttpParseError(400, "请求参数错误");
        }
    }
    const std::size_t lastSpace = requestLine.rfind(' ');
    if (lastSpace == firstSpace || lastSpace + 1 >= requestLine.size()) {
        throw HttpParseError(400, "请求参数错误");
    }
    const std::string_view target = requestLine.substr(firstSpace + 1, lastSpace - firstSpace - 1);
    const std::string_view version = requestLine.substr(lastSpace + 1);
    if (target.empty() || target.find(' ') != std::string_view::npos) {
        throw HttpParseError(400, "请求参数错误");
    }
    if (version != "HTTP/1.1" && version != "HTTP/1.0") {
        if (version.rfind("HTTP/", 0) == 0) {
            throw HttpParseError(505, "HTTP 版本不支持");
        }
        throw HttpParseError(400, "请求参数错误");
    }
    HttpHead result;
    result.method = std::string(method);
    result.target = std::string(target);
    result.version = std::string(version);
    std::size_t position = lineEnd;
    while (position != std::string_view::npos) {
        position += 2;
        if (position >= head.size()) {
            break;
        }
        const std::size_t next = head.find("\r\n", position);
        const std::string_view line =
            next == std::string_view::npos ? head.substr(position) : head.substr(position, next - position);
        if (line.empty()) {
            throw HttpParseError(400, "请求参数错误");
        }
        if (line.front() == ' ' || line.front() == '\t') {
            throw HttpParseError(400, "请求参数错误");
        }
        const std::size_t colon = line.find(':');
        if (colon == std::string_view::npos || colon == 0) {
            throw HttpParseError(400, "请求参数错误");
        }
        const std::string_view name = line.substr(0, colon);
        for (const char c : name) {
            if (!isTokenChar(static_cast<unsigned char>(c))) {
                throw HttpParseError(400, "请求参数错误");
            }
        }
        const std::string_view value = trimOws(line.substr(colon + 1));
        for (const char c : value) {
            const unsigned char byte = static_cast<unsigned char>(c);
            if ((byte < 0x20U && byte != 0x09U) || byte == 0x7FU) {
                throw HttpParseError(400, "请求参数错误");
            }
        }
        if (result.headers.size() >= limits.maxHeaderCount) {
            throw HttpParseError(431, "请求头过大");
        }
        result.headers.emplace_back(lowerAscii(std::string(name)), std::string(value));
        if (next == std::string_view::npos) {
            break;
        }
        position = next;
    }
    static const char* kSingletonHeaders[] = {
        "host", "origin", "content-length", "content-type", "x-bb-token", "transfer-encoding",
    };
    for (const char* singleton : kSingletonHeaders) {
        if (result.headerValues(singleton).size() > 1) {
            throw HttpParseError(400, "请求参数错误");
        }
    }
    if (const std::string* length = result.header("content-length")) {
        if (length->empty()) {
            throw HttpParseError(400, "请求参数错误");
        }
        bool ok = false;
        const std::uint64_t value = parseUnsignedDecimal(*length, ok);
        if (!ok) {
            throw HttpParseError(400, "请求参数错误");
        }
        result.hasContentLength = true;
        result.contentLength = static_cast<std::size_t>(std::min<std::uint64_t>(value, SIZE_MAX));
        if (value > static_cast<std::uint64_t>(SIZE_MAX)) {
            throw HttpParseError(413, "请求不能超过 16 KiB");
        }
    }
    if (result.header("transfer-encoding") != nullptr) {
        result.hasTransferEncoding = true;
    }
    return result;
}

HttpRequest parseHttpRequest(std::string_view raw, const HttpLimits& limits) {
    const std::size_t separator = raw.find("\r\n\r\n");
    if (separator == std::string_view::npos) {
        if (raw.size() > limits.maxHeaderBytes) {
            throw HttpParseError(431, "请求头过大");
        }
        throw HttpParseError(400, "请求参数错误");
    }
    const std::string_view head = raw.substr(0, separator);
    const std::string_view rest = raw.substr(separator + 4);
    const HttpHead parsed = parseHttpHead(head, limits);
    if (parsed.hasTransferEncoding) {
        throw HttpParseError(400, "请求参数错误");
    }
    HttpRequest request;
    request.method = parsed.method;
    request.target = parsed.target;
    request.headers = parsed.headers;
    if (parsed.method == "POST") {
        if (!parsed.hasContentLength || parsed.contentLength == 0) {
            throw HttpParseError(400, "请求参数错误");
        }
        if (parsed.contentLength > limits.maxBodyBytes) {
            throw HttpParseError(413, "请求不能超过 16 KiB");
        }
        if (rest.size() != parsed.contentLength) {
            throw HttpParseError(400, "请求参数错误");
        }
        request.body = std::string(rest);
    } else {
        if (parsed.hasContentLength && parsed.contentLength > 0) {
            throw HttpParseError(400, "请求参数错误");
        }
        if (!rest.empty()) {
            throw HttpParseError(400, "请求参数错误");
        }
    }
    ParsedTarget target = parseRequestTarget(parsed.target);
    request.path = std::move(target.path);
    request.query = std::move(target.query);
    return request;
}

std::string httpStatusText(int status) {
    switch (status) {
        case 200: return "OK";
        case 202: return "Accepted";
        case 400: return "Bad Request";
        case 403: return "Forbidden";
        case 404: return "Not Found";
        case 405: return "Method Not Allowed";
        case 408: return "Request Timeout";
        case 409: return "Conflict";
        case 413: return "Payload Too Large";
        case 414: return "URI Too Long";
        case 415: return "Unsupported Media Type";
        case 431: return "Request Header Fields Too Large";
        case 500: return "Internal Server Error";
        case 501: return "Not Implemented";
        case 505: return "HTTP Version Not Supported";
        default: return "Unknown";
    }
}

std::string serializeHttpResponse(const HttpResponse& response, bool omitBody) {
    std::string out;
    out.reserve(320 + (omitBody ? 0 : response.body.size()));
    out += "HTTP/1.0 ";
    out += std::to_string(response.status);
    out += " ";
    out += httpStatusText(response.status);
    out += "\r\n";
    out += "Content-Type: ";
    out += response.contentType;
    out += "\r\n";
    out += "Content-Length: ";
    out += std::to_string(response.body.size());
    out += "\r\n";
    out += "Cache-Control: ";
    out += response.cacheControl;
    out += "\r\n";
    out += "X-Content-Type-Options: nosniff\r\n";
    out += "Cross-Origin-Resource-Policy: same-origin\r\n";
    out += "X-Frame-Options: DENY\r\n";
    for (const auto& header : response.headers) {
        out += header.first;
        out += ": ";
        out += header.second;
        out += "\r\n";
    }
    out += "Connection: close\r\n\r\n";
    if (!omitBody) {
        out += response.body;
    }
    return out;
}

HttpResponse makeJsonResponse(int status, const Json& body) {
    HttpResponse response;
    response.status = status;
    response.contentType = "application/json; charset=utf-8";
    response.body = dumpJson(body);
    response.cacheControl = "no-store";
    return response;
}

HttpResponse makeErrorResponse(int status, const std::string& message) {
    return makeJsonResponse(status, Json::object({{"error", Json(message)}}));
}

struct HttpServer::Impl {
    HttpHandler handler;
    HttpLimits limits;
    std::function<void(int)> onBound;
    int requestedPort{0};
    std::size_t workerThreads{2};
    UniqueFd listenFd;
    std::atomic<int> actualPort{0};
    std::atomic<bool> started{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> acceptStop{false};
    std::atomic<bool> workerStop{false};
    std::atomic<std::uint64_t> served{0};
    std::atomic<std::uint64_t> rejected{0};
    std::thread acceptThread;
    std::vector<std::thread> workers;
    std::mutex mutex;
    std::condition_variable condition;
    std::deque<int> queue;

    void acceptLoop();
    void workerLoop();
    void serveConnection(int fd);
    bool readHead(int fd, std::string& buffer, std::string& errorMessage, int& errorStatus);
    bool readBody(int fd, std::string& buffer, std::size_t length, std::string& body, int& errorStatus);
};

void HttpServer::Impl::acceptLoop() {
    while (!acceptStop.load()) {
        pollfd descriptor{listenFd.get(), POLLIN, 0};
        const int ready = ::poll(&descriptor, 1, 100);
        if (ready < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (ready == 0) continue;
        if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (descriptor.revents & POLLIN) == 0) {
            break;
        }
        sockaddr_in client{};
        socklen_t clientLength = sizeof(client);
        const int fd = ::accept4(listenFd.get(), reinterpret_cast<sockaddr*>(&client), &clientLength,
                                 SOCK_CLOEXEC);
        if (fd < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            if (acceptStop.load()) break;
            continue;
        }
        if (client.sin_family != AF_INET || client.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) {
            ::close(fd);
            rejected.fetch_add(1);
            continue;
        }
        bool queued = false;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!acceptStop.load() && queue.size() < limits.maxPendingConnections) {
                queue.push_back(fd);
                queued = true;
            }
        }
        if (queued) {
            condition.notify_one();
        } else {
            ::close(fd);
            rejected.fetch_add(1);
        }
    }
}

void HttpServer::Impl::workerLoop() {
    while (true) {
        int fd = -1;
        {
            std::unique_lock<std::mutex> lock(mutex);
            condition.wait(lock, [this] { return !queue.empty() || workerStop.load(); });
            if (queue.empty()) {
                if (workerStop.load()) break;
                continue;
            }
            fd = queue.front();
            queue.pop_front();
        }
        serveConnection(fd);
        ::close(fd);
        served.fetch_add(1);
    }
}

bool HttpServer::Impl::readHead(int fd, std::string& buffer, std::string& errorMessage, int& errorStatus) {
    const Deadline deadline{Clock::now() + std::chrono::milliseconds(limits.ioTimeoutMs)};
    buffer.clear();
    char chunk[4096];
    while (true) {
        if (buffer.find("\r\n\r\n") != std::string::npos) {
            return true;
        }
        if (buffer.size() > limits.maxHeaderBytes + 4) {
            errorStatus = 431;
            errorMessage = "请求头过大";
            return false;
        }
        const int remaining = deadline.remainingMs();
        if (remaining <= 0) {
            errorStatus = 408;
            errorMessage = "请求超时";
            return false;
        }
        setSocketTimeout(fd, SO_RCVTIMEO, remaining);
        const ssize_t count = ::recv(fd, chunk, sizeof(chunk), 0);
        if (count > 0) {
            buffer.append(chunk, static_cast<std::size_t>(count));
            continue;
        }
        if (count == 0) {
            if (buffer.empty()) {
                errorStatus = 0;
                errorMessage.clear();
            } else {
                errorStatus = 400;
                errorMessage = "请求参数错误";
            }
            return false;
        }
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            errorStatus = 408;
            errorMessage = "请求超时";
            return false;
        }
        errorStatus = 400;
        errorMessage = "请求参数错误";
        return false;
    }
}

bool HttpServer::Impl::readBody(int fd, std::string& buffer, std::size_t length, std::string& body,
                                int& errorStatus) {
    const Deadline deadline{Clock::now() + std::chrono::milliseconds(limits.ioTimeoutMs)};
    body.clear();
    if (buffer.size() >= length) {
        body.assign(buffer, 0, length);
        return true;
    }
    body = buffer;
    char chunk[4096];
    while (body.size() < length) {
        const int remaining = deadline.remainingMs();
        if (remaining <= 0) {
            errorStatus = 408;
            return false;
        }
        setSocketTimeout(fd, SO_RCVTIMEO, remaining);
        const std::size_t want = std::min(sizeof(chunk), length - body.size());
        const ssize_t count = ::recv(fd, chunk, want, 0);
        if (count > 0) {
            body.append(chunk, static_cast<std::size_t>(count));
            continue;
        }
        if (count == 0) {
            errorStatus = 400;
            return false;
        }
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            errorStatus = 408;
            return false;
        }
        errorStatus = 400;
        return false;
    }
    return true;
}

void HttpServer::Impl::serveConnection(int fd) {
    std::string buffer;
    std::string errorMessage;
    int errorStatus = 0;
    if (!readHead(fd, buffer, errorMessage, errorStatus)) {
        if (errorStatus != 0) {
            sendResponseAndClose(fd, makeErrorResponse(errorStatus, errorMessage), false, limits, 0);
        }
        return;
    }
    const std::size_t separator = buffer.find("\r\n\r\n");
    const std::string headBytes = buffer.substr(0, separator);
    const std::string leftover = buffer.substr(separator + 4);
    HttpHead head;
    try {
        head = parseHttpHead(headBytes, limits);
    } catch (const HttpParseError& error) {
        sendResponseAndClose(fd, makeErrorResponse(error.status(), error.what()), false, limits, 0);
        return;
    }
    const bool isHead = head.method == "HEAD";
    if (head.hasTransferEncoding) {
        sendResponseAndClose(fd, makeErrorResponse(400, "请求参数错误"), false, limits, 0);
        return;
    }
    std::string body;
    if (head.method == "POST") {
        if (!head.hasContentLength || head.contentLength == 0) {
            sendResponseAndClose(fd, makeErrorResponse(400, "请求参数错误"), false, limits, 0);
            return;
        }
        if (head.contentLength > limits.maxBodyBytes) {
            const std::size_t drainLimit =
                std::min<std::size_t>(head.contentLength, 64U * 1024U);
            sendResponseAndClose(fd, makeErrorResponse(413, "请求不能超过 16 KiB"), false, limits, drainLimit);
            return;
        }
        std::string bodyInput = leftover;
        int bodyStatus = 0;
        if (!readBody(fd, bodyInput, head.contentLength, body, bodyStatus)) {
            sendResponseAndClose(fd, makeErrorResponse(bodyStatus == 0 ? 400 : bodyStatus,
                                                      bodyStatus == 408 ? "请求超时" : "请求参数错误"),
                                 false, limits, 0);
            return;
        }
    } else {
        if (head.hasContentLength && head.contentLength > 0) {
            sendResponseAndClose(fd, makeErrorResponse(400, "请求参数错误"), false, limits,
                                 std::min<std::size_t>(head.contentLength, 64U * 1024U));
            return;
        }
    }
    HttpRequest request;
    request.method = head.method;
    request.target = head.target;
    request.headers = head.headers;
    request.body = std::move(body);
    try {
        const ParsedTarget target = parseRequestTarget(head.target);
        request.path = target.path;
        request.query = target.query;
    } catch (const HttpParseError& error) {
        sendResponseAndClose(fd, makeErrorResponse(error.status(), error.what()), isHead, limits, 0);
        return;
    }
    HttpResponse response;
    try {
        response = handler(request);
    } catch (const std::exception&) {
        response = makeErrorResponse(500, "本机文件或进程不可用");
    } catch (...) {
        response = makeErrorResponse(500, "本机文件或进程不可用");
    }
    sendResponseAndClose(fd, response, isHead, limits, 0);
}

HttpServer::HttpServer(HttpHandler handler, HttpLimits limits, int port, std::size_t workerThreads,
                       std::function<void(int)> onBound)
    : impl_(std::make_unique<Impl>()) {
    impl_->handler = std::move(handler);
    impl_->onBound = std::move(onBound);
    impl_->limits = limits;
    impl_->requestedPort = port;
    impl_->workerThreads = std::clamp<std::size_t>(workerThreads == 0 ? 2 : workerThreads, 1, 8);
}

HttpServer::~HttpServer() {
    stop();
}

void HttpServer::start() {
    if (impl_->started.load()) {
        throw std::runtime_error("http server already started");
    }
    if (impl_->requestedPort < 0 || impl_->requestedPort > 65535) {
        throw std::runtime_error("invalid port");
    }
    UniqueFd socket(::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0));
    if (socket.get() < 0) {
        throw std::runtime_error(std::string("socket failed: ") + std::strerror(errno));
    }
    int enable = 1;
    if (::setsockopt(socket.get(), SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable)) != 0) {
        throw std::runtime_error(std::string("setsockopt failed: ") + std::strerror(errno));
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // 仅回环，不提供对外监听开关
    address.sin_port = htons(static_cast<std::uint16_t>(impl_->requestedPort));
    if (::bind(socket.get(), reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        throw std::runtime_error(std::string("bind 127.0.0.1 failed: ") + std::strerror(errno));
    }
    if (::listen(socket.get(), 16) != 0) {
        throw std::runtime_error(std::string("listen failed: ") + std::strerror(errno));
    }
    sockaddr_in bound{};
    socklen_t boundLength = sizeof(bound);
    if (::getsockname(socket.get(), reinterpret_cast<sockaddr*>(&bound), &boundLength) != 0) {
        throw std::runtime_error(std::string("getsockname failed: ") + std::strerror(errno));
    }
    impl_->actualPort.store(ntohs(bound.sin_port));
    if (impl_->onBound) {
        impl_->onBound(impl_->actualPort.load());
    }
    impl_->listenFd.reset(socket.release());
    impl_->stopping.store(false);
    impl_->acceptStop.store(false);
    impl_->workerStop.store(false);
    impl_->queue.clear();
    impl_->started.store(true);
    try {
        for (std::size_t index = 0; index < impl_->workerThreads; ++index) {
            impl_->workers.emplace_back([this] { impl_->workerLoop(); });
        }
        impl_->acceptThread = std::thread([this] { impl_->acceptLoop(); });
    } catch (...) {
        // 线程创建失败：复用 stop() 的关闭/join 语义，避免析构时 std::terminate。
        stop();
        throw;
    }
}

void HttpServer::stop() {
    if (!impl_ || !impl_->started.load()) {
        return;
    }
    impl_->acceptStop.store(true);
    if (impl_->acceptThread.joinable()) {
        impl_->acceptThread.join();
    }
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        for (const int fd : impl_->queue) {
            ::close(fd);
        }
        impl_->queue.clear();
        impl_->workerStop.store(true);
    }
    impl_->condition.notify_all();
    for (std::thread& worker : impl_->workers) {
        if (worker.joinable()) {
            worker.join();
        }
    }
    impl_->workers.clear();
    impl_->listenFd.reset();
    impl_->started.store(false);
}

int HttpServer::port() const {
    if (!impl_) return 0;
    if (impl_->started.load()) return impl_->actualPort.load();
    return impl_->requestedPort;
}

bool HttpServer::started() const { return impl_ && impl_->started.load(); }

std::uint64_t HttpServer::servedRequests() const { return impl_ ? impl_->served.load() : 0; }

std::uint64_t HttpServer::rejectedConnections() const { return impl_ ? impl_->rejected.load() : 0; }

}  // namespace boomBirds::web
