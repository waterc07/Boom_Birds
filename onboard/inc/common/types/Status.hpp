#pragma once

#include <string>
#include <utility>

namespace boomBirds {

/// 显式结果类型。适合初始化、IO 与可预期失败；实时控制路径使用带原因的状态枚举，不使用异常作流程控制。
class Status {
public:
    Status() = default;

    static Status ok() { return Status{}; }
    static Status error(std::string message) {
        Status status;
        status.message_ = std::move(message);
        return status;
    }

    [[nodiscard]] bool isOk() const { return message_.empty(); }
    explicit operator bool() const { return isOk(); }
    [[nodiscard]] const std::string& message() const { return message_; }

private:
    std::string message_;
};

}  // namespace boomBirds
