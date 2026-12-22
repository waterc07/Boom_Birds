// 一个实例驱动一个连到 world 的关节。角位移按仿真时间积分，暂停和降速不改变相位。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace boom_birds {
class FieldDrive final : public gz::sim::System,
                         public gz::sim::ISystemConfigure,
                         public gz::sim::ISystemPreUpdate {
    struct Window {
        double start, duration, amplitude, frequency;
    };
    gz::sim::Joint joint;
    std::string kind;
    double direction = 1, stop = 180, speed = .28;
    std::vector<Window> windows;

    double travel(double t) const {
        t = std::max(t, 0.);
        if (kind == "dart") {
            constexpr double half = .28;
            return half - std::abs(std::fmod(speed*t + half, 4*half) - 2*half);
        }
        if (kind == "outpost") {
            // 线性起速 5 s。正常 180 s 恰好转 71 圈，提前停止时保持停转时刻的位置。
            t = std::min(t, stop);
            return .8*M_PI * (t < 5 ? t*t/10 : t-2.5);
        }
        double angle = t*M_PI/3;
        for (const auto &w : windows) {
            const double u = std::clamp(t-w.start, 0., w.duration);
            angle += (2.090-w.amplitude-M_PI/3)*u
                + w.amplitude*(1-std::cos(w.frequency*u))/w.frequency;
        }
        return angle;
    }

public:
    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
        joint = gz::sim::Joint(gz::sim::Model(entity).JointByName(ecm, "drive"));
        kind = sdf->Get<std::string>("kind");
        direction = sdf->Get<double>("direction");
        stop = sdf->Get<double>("stop", 180.).first;
        speed = sdf->Get<double>("speed", .28).first;
        if (sdf->HasElement("windows")) {
            std::istringstream input(sdf->Get<std::string>("windows"));
            Window w{};
            while (input >> w.start >> w.duration >> w.amplitude >> w.frequency)
                windows.push_back(w);
        }
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
        if (info.paused || info.dt.count() <= 0) return;
        const double t = std::chrono::duration<double>(info.simTime).count();
        const double dt = std::chrono::duration<double>(info.dt).count();
        joint.SetVelocity(ecm, {direction * (travel(t) - travel(t-dt)) / dt});
    }
};
}
GZ_ADD_PLUGIN(boom_birds::FieldDrive, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)

// 多个传感器同时读回时，个别步会超过 2 ms。按单调时钟的绝对截止时间睡眠，
// 允许后续空闲步补回短延迟。重置、暂停和长阻塞后重新对时，避免连续突发。
namespace boom_birds {
class RealtimePacer final : public gz::sim::System, public gz::sim::ISystemPreUpdate {
    using Clock = std::chrono::steady_clock;
    Clock::time_point next{};
    Clock::duration previous{};
    bool active = false;

public:
    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override {
        if (info.paused || info.dt.count() <= 0) {
            active = false;
            return;
        }
        const auto now = Clock::now();
        next += info.dt;
        if (!active || info.simTime != previous + info.dt || now-next > std::chrono::milliseconds(50))
            next = now;
        active = true;
        previous = info.simTime;
        if (next > now) std::this_thread::sleep_until(next);
    }
};
}
GZ_ADD_PLUGIN(boom_birds::RealtimePacer, gz::sim::System, gz::sim::ISystemPreUpdate)
