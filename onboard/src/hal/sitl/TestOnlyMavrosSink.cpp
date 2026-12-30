#include "hal/sitl/TestOnlyMavrosSink.hpp"

#include <stdexcept>
#include <utility>

namespace boomBirds::sitl {

TestOnlyMavrosSink::TestOnlyMavrosSink(std::unique_ptr<ICommandSink> delegate) : delegate_(std::move(delegate)) {
    if (!delegate_) {
        throw std::invalid_argument("TestOnlyMavrosSink requires a non-null delegate sink");
    }
    const SinkCapabilities capabilities = delegate_->capabilities();
    if (capabilities.kind != SinkKind::Mavros || !capabilities.isRealHardware) {
        throw std::invalid_argument(
            "TestOnlyMavrosSink requires a real MAVROS delegate sink (kind=Mavros, isRealHardware=true)");
    }
}

TestOnlyMavrosSink::~TestOnlyMavrosSink() {
    close();
}

std::string TestOnlyMavrosSink::name() const {
    return "mavros_test_only";
}

SinkCapabilities TestOnlyMavrosSink::capabilities() const {
    SinkCapabilities capabilities = delegate_->capabilities();
    // 对外绝不宣称真实硬件：test-only 授权不能通过 RealHardware 分支，也不能触发 FlightRuntime 的真实输出检查。
    capabilities.kind = SinkKind::TestOnlyMavros;
    capabilities.isRealHardware = false;
    return capabilities;
}

Status TestOnlyMavrosSink::send(const VelocityCommand& command) {
    if (closed_.load(std::memory_order_acquire)) {
        return Status::error("test-only MAVROS sink is closed; refusing to send");
    }
    return delegate_->send(command);
}

void TestOnlyMavrosSink::close() {
    // 幂等：仅第一次 close 关闭 delegate；send() 之后一律拒绝。
    if (!closed_.exchange(true, std::memory_order_acq_rel)) {
        delegate_->close();
    }
}

}  // namespace boomBirds::sitl
