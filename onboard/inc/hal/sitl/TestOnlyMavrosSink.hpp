#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "hal/interface/ICommandSink.hpp"

namespace boomBirds::sitl {

/// Test-only MAVROS sink：仅由 OnboardDriver 在显式 --environment sitl|sih 且环境策略/配置安全门全部通过后创建。
/// 底层 delegate 是 bridge 的原始 MAVROS 写入器（SinkKind::Mavros, isRealHardware=true），但本包装对外暴露
/// SinkKind::TestOnlyMavros 与 isRealHardware=false：
///   - OutputGate 只允许 TestOnlySitl/TestOnlySih 授权分支放行它（不得走 real_hardware 分支）；
///   - FlightRuntime 的 onboard 分支要求 real_hardware 授权 + isRealHardware，因此这里不会误触发真实硬件检查，
///     也不会被 dry_run/real_hardware 授权接受；
///   - 既有的 prestream/回读/取消/Guard/速度/会话门全部保持原样，由 OutputGate/FlightRuntime 继续强制。
/// 生命周期：close() 幂等；close() 之后的 send() 返回错误且不再委托 delegate。
class TestOnlyMavrosSink final : public ICommandSink {
public:
    /// delegate 必须非空且 capabilities().kind==SinkKind::Mavros && isRealHardware==true；否则抛 std::invalid_argument。
    explicit TestOnlyMavrosSink(std::unique_ptr<ICommandSink> delegate);
    ~TestOnlyMavrosSink() override;

    TestOnlyMavrosSink(const TestOnlyMavrosSink&) = delete;
    TestOnlyMavrosSink& operator=(const TestOnlyMavrosSink&) = delete;

    [[nodiscard]] std::string name() const override;
    [[nodiscard]] SinkCapabilities capabilities() const override;
    Status send(const VelocityCommand& command) override;
    void close() override;

    /// 只读访问底层 delegate（诊断/测试用；不转移所有权）。
    [[nodiscard]] const ICommandSink& delegate() const { return *delegate_; }

private:
    std::unique_ptr<ICommandSink> delegate_;
    std::atomic<bool> closed_{false};
};

}  // namespace boomBirds::sitl
