// bb_vision --self-test 的 GTest 无关集成可执行：复用 VisionApplication 的无 ROS 自检路径。
// 输出单行 JSON；成功 exit 0，失败 exit 1。BB_BUILD_VISION=OFF 时跳过（exit 0）并明确打印 skipped。
#include <iostream>

#include "application/VisionApplication.hpp"

#if defined(BB_BUILD_VISION) && BB_BUILD_VISION
#define BB_VISION_INTEGRATION_OPENCV 1
#elif !defined(BB_BUILD_VISION) && __has_include(<opencv2/aruco.hpp>)
#define BB_VISION_INTEGRATION_OPENCV 1
#else
#define BB_VISION_INTEGRATION_OPENCV 0
#endif

int main() {
#if !BB_VISION_INTEGRATION_OPENCV
    std::cout << "{\"selfTest\":\"vision\",\"skipped\":true,\"reason\":\"vision support not built (BB_BUILD_VISION=OFF or OpenCV unavailable)\"}"
              << std::endl;
    return 0;
#else
    const boomBirds::VisionSelfTestResult result = boomBirds::runVisionSelfTest();
    std::cout << result.json << std::endl;
    return result.ok ? 0 : 1;
#endif
}
