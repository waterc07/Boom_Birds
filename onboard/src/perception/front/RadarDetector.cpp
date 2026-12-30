#include "perception/front/RadarDetector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/front/FrontImageInternal.hpp"
#include "perception/front/RadarBoardGeometry.hpp"

namespace boomBirds::front {

namespace {
constexpr int kGridU = 105;
constexpr int kGridV = 29;
constexpr int kGridCount = kGridU * kGridV;
constexpr double kDotCoreRadiusM = 0.045;
constexpr double kDotInkRadiusM = 0.118;
constexpr double kWhiteMarginM = 0.122;
constexpr double kMaxTiltRad = 0.55;

struct Panel {
    Vec2 center{};
    double width{0.0};
    double height{0.0};
};

bool panelLess(const Panel& first, const Panel& second) {
    if (first.center.x() != second.center.x()) return first.center.x() < second.center.x();
    if (first.center.y() != second.center.y()) return first.center.y() < second.center.y();
    if (first.width != second.width) return first.width < second.width;
    return first.height < second.height;
}

double medianOf(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const std::size_t count = values.size();
    if ((count % 2U) == 1U) {
        return values[count / 2U];
    }
    return 0.5 * (values[count / 2U - 1U] + values[count / 2U]);
}

}  // namespace

struct RadarDetector::Impl {
    FrontCameraModel camera;
    std::array<std::array<double, 2>, 7> local{};
    std::array<std::array<double, 2>, kGridCount> points{};
    std::array<std::array<std::uint8_t, kGridCount>, 7> core{};
    std::array<std::array<std::uint8_t, kGridCount>, 7> ink{};
    std::array<std::array<std::uint8_t, kGridCount>, 2> white{};

    explicit Impl(FrontCameraModel model) : camera(model) {
        camera.validate();
        for (std::size_t dot = 0; dot < kRadarDots.size(); ++dot) {
            const double panelCenter = kRadarDots[dot][0] < 0.0 ? -kRadarPanelCenterU : kRadarPanelCenterU;
            local[dot][0] = kRadarDots[dot][0] - panelCenter;
            local[dot][1] = kRadarDots[dot][1];
        }
        for (int iv = 0; iv < kGridV; ++iv) {
            for (int iu = 0; iu < kGridU; ++iu) {
                const int index = iv * kGridU + iu;
                points[static_cast<std::size_t>(index)][0] = -0.52 + static_cast<double>(iu) * 0.01;
                points[static_cast<std::size_t>(index)][1] = -0.14 + static_cast<double>(iv) * 0.01;
            }
        }
        for (int index = 0; index < kGridCount; ++index) {
            double distance[7];
            for (std::size_t dot = 0; dot < kRadarDots.size(); ++dot) {
                distance[dot] = std::hypot(points[static_cast<std::size_t>(index)][0] - local[dot][0],
                                           points[static_cast<std::size_t>(index)][1] - local[dot][1]);
                core[dot][static_cast<std::size_t>(index)] = distance[dot] < kDotCoreRadiusM ? 1U : 0U;
                ink[dot][static_cast<std::size_t>(index)] = distance[dot] < kDotInkRadiusM ? 1U : 0U;
            }
            for (int section = 0; section < 2; ++section) {
                const std::size_t begin = section == 0 ? 0U : 4U;
                const std::size_t end = section == 0 ? 4U : 7U;
                bool allWhite = true;
                for (std::size_t dot = begin; dot < end; ++dot) {
                    if (!(distance[dot] > kWhiteMarginM)) {
                        allWhite = false;
                        break;
                    }
                }
                white[static_cast<std::size_t>(section)][static_cast<std::size_t>(index)] = allWhite ? 1U : 0U;
            }
        }
    }

    std::optional<RadarObservation> patch(const cv::Mat& gray, const Panel& left, const Panel& right,
                                          const Vec3& up) const {
        const std::array<Vec2, 2> centers = {left.center, right.center};
        const Vec2 delta = right.center - left.center;
        const std::array<double, 2> widths = {left.width, right.width};
        const std::array<double, 2> heights = {left.height, right.height};
        const double deltaNorm = delta.norm();
        if (!(deltaNorm > 1.0e-12)) {
            return std::nullopt;
        }
        const Vec2 perpendicular{-delta.y() / deltaNorm, delta.x() / deltaNorm};
        std::array<Vec2, 2> vertical{};
        std::array<Vec2, 2> horizontal{};
        for (int side = 0; side < 2; ++side) {
            const Vec2 offsets{(camera.cx - centers[static_cast<std::size_t>(side)].x()) / camera.fx,
                               (camera.cy - centers[static_cast<std::size_t>(side)].y()) / camera.fy};
            vertical[static_cast<std::size_t>(side)] =
                Vec2{offsets.x() * up.x() - up.y(), offsets.y() * up.x() - up.z()};
            const double scale = std::abs(vertical[static_cast<std::size_t>(side)].dot(perpendicular));
            if (scale < 0.55) {
                return std::nullopt;
            }
            vertical[static_cast<std::size_t>(side)] *=
                heights[static_cast<std::size_t>(side)] / (scale * kRadarPanelSizeVM);
            const double widthRatio = std::sqrt(widths[static_cast<std::size_t>(side)] /
                                                widths[static_cast<std::size_t>(1 - side)]);
            horizontal[static_cast<std::size_t>(side)] = 0.5 * delta * widthRatio;
        }

        cv::Mat map(2, kGridCount, CV_32FC2);
        for (int side = 0; side < 2; ++side) {
            const auto& center = centers[static_cast<std::size_t>(side)];
            const auto& h = horizontal[static_cast<std::size_t>(side)];
            const auto& v = vertical[static_cast<std::size_t>(side)];
            for (int index = 0; index < kGridCount; ++index) {
                const auto& point = points[static_cast<std::size_t>(index)];
                const double u = center.x() + point[0] * h.x() + point[1] * v.x();
                const double w = center.y() + point[0] * h.y() + point[1] * v.y();
                map.at<cv::Vec2f>(side, index) = cv::Vec2f(static_cast<float>(u), static_cast<float>(w));
            }
        }
        cv::Mat sample;
        cv::remap(gray, sample, map, cv::Mat(), cv::INTER_LINEAR);
        if (sample.rows != 2 || sample.cols != kGridCount || sample.type() != CV_8UC1) {
            return std::nullopt;
        }

        RadarObservation observation;
        observation.contrast = 255.0;
        for (int section = 0; section < 2; ++section) {
            const std::size_t firstDot = section == 0 ? 0U : 4U;
            const std::size_t endDot = section == 0 ? 4U : 7U;
            const auto& whiteMask = white[static_cast<std::size_t>(section)];
            const uchar* row = sample.ptr<uchar>(section);
            std::vector<double> whiteValues;
            whiteValues.reserve(static_cast<std::size_t>(kGridCount));
            for (int index = 0; index < kGridCount; ++index) {
                if (whiteMask[static_cast<std::size_t>(index)] != 0U) {
                    whiteValues.push_back(static_cast<double>(row[index]));
                }
            }
            const double whiteLevel = medianOf(std::move(whiteValues));
            std::vector<double> coreMeans;
            coreMeans.reserve(endDot - firstDot);
            for (std::size_t dot = firstDot; dot < endDot; ++dot) {
                double sum = 0.0;
                int count = 0;
                const auto& mask = core[dot];
                for (int index = 0; index < kGridCount; ++index) {
                    if (mask[static_cast<std::size_t>(index)] != 0U) {
                        sum += static_cast<double>(row[index]);
                        ++count;
                    }
                }
                coreMeans.push_back(count > 0 ? sum / static_cast<double>(count) : 0.0);
            }
            if (coreMeans.empty()) {
                return std::nullopt;
            }
            double diffMin = 1.0e9;
            double diffMax = -1.0e9;
            for (const double coreValue : coreMeans) {
                const double diff = whiteLevel - coreValue;
                diffMin = std::min(diffMin, diff);
                diffMax = std::max(diffMax, diff);
            }
            if (diffMin < std::max(27.0, 0.35 * whiteLevel) || diffMin < 0.43 * diffMax) {
                return std::nullopt;
            }
            observation.contrast = std::min(observation.contrast, diffMin);
            const double mid = medianOf(coreMeans);
            int darkWhiteCount = 0;
            int whiteCount = 0;
            for (int index = 0; index < kGridCount; ++index) {
                if (whiteMask[static_cast<std::size_t>(index)] != 0U) {
                    ++whiteCount;
                    if (static_cast<double>(row[index]) < (mid + whiteLevel) * 0.5) {
                        ++darkWhiteCount;
                    }
                }
            }
            if (whiteCount <= 0 || static_cast<double>(darkWhiteCount) / static_cast<double>(whiteCount) > 0.09) {
                return std::nullopt;
            }
            const double denominator = std::max(1.0, whiteLevel - mid);
            for (std::size_t dot = firstDot; dot < endDot; ++dot) {
                double weightSum = 0.0;
                Vec2 coordinateSum = Vec2::Zero();
                Vec2 pixelSum = Vec2::Zero();
                const auto& mask = ink[dot];
                for (int index = 0; index < kGridCount; ++index) {
                    if (mask[static_cast<std::size_t>(index)] == 0U) {
                        continue;
                    }
                    const double raw = (whiteLevel - static_cast<double>(row[index])) / denominator - 0.18;
                    const double weight = std::min(0.82, std::max(0.0, raw));
                    if (!(weight > 0.0)) {
                        continue;
                    }
                    weightSum += weight;
                    coordinateSum += weight * Vec2{points[static_cast<std::size_t>(index)][0],
                                                   points[static_cast<std::size_t>(index)][1]};
                    pixelSum += weight * Vec2{static_cast<double>(map.at<cv::Vec2f>(section, index)[0]),
                                              static_cast<double>(map.at<cv::Vec2f>(section, index)[1])};
                }
                if (weightSum < 75.0 || weightSum > 295.0) {
                    return std::nullopt;
                }
                const Vec2 coordinate = coordinateSum / weightSum;
                const Vec2 expected{local[dot][0], local[dot][1]};
                if ((coordinate - expected).norm() > 0.047) {
                    return std::nullopt;
                }
                observation.pixels[dot] = pixelSum / weightSum;
            }
        }
        observation.span = (observation.pixels[6] - observation.pixels[0]).norm();
        return observation;
    }
};

RadarDetector::RadarDetector(FrontCameraModel camera) : impl_(std::make_unique<Impl>(camera)) {}
RadarDetector::~RadarDetector() = default;

const FrontCameraModel& RadarDetector::camera() const noexcept {
    return impl_->camera;
}

std::optional<RadarObservation> RadarDetector::detect(const ImageFrame& frame, double pitchRad, double rollRad) const {
    if (!std::isfinite(pitchRad) || !std::isfinite(rollRad) || std::abs(pitchRad) > kMaxTiltRad ||
        std::abs(rollRad) > kMaxTiltRad) {
        return std::nullopt;
    }
    const std::optional<cv::Mat> gray = detail::mono8FromFrame(frame);
    if (!gray.has_value() || gray->cols != 640 || gray->rows != 480 || gray->type() != CV_8UC1) {
        return std::nullopt;
    }
    try {
        const Matrix3 rotation = rotationFromYawPitchRoll(0.0, pitchRad, rollRad);
        const Vec3 up = rotation.row(2).transpose();
        std::optional<RadarObservation> found;
        for (const int level : {112, 70, 175}) {
            cv::Mat binary;
            cv::threshold(*gray, binary, static_cast<double>(level), 255.0, cv::THRESH_BINARY);
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(binary, contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
            std::vector<Panel> panels;
            for (const auto& contour : contours) {
                const cv::Rect box = cv::boundingRect(contour);
                if (!(box.width >= 15 && box.width <= 220 && box.height >= 4 && box.height <= 150 &&
                      box.x > 0 && box.y > 0 && box.x + box.width < 640 && box.y + box.height < 480)) {
                    continue;
                }
                const cv::RotatedRect rotated = cv::minAreaRect(contour);
                const double width = std::max(rotated.size.width, rotated.size.height) + 1.0;
                const double height = std::min(rotated.size.width, rotated.size.height) + 1.0;
                if (!(height > 0.0) || !(width / height > 1.72 && width / height < 4.5) || height < 4.8) {
                    continue;
                }
                panels.push_back(Panel{Vec2{rotated.center.x, rotated.center.y}, width, height});
            }
            if (panels.size() < 2U || panels.size() > 75U) {
                continue;
            }
            std::sort(panels.begin(), panels.end(), panelLess);
            for (std::size_t first = 0; first < panels.size(); ++first) {
                const Panel& a = panels[first];
                for (std::size_t second = first + 1; second < panels.size(); ++second) {
                    const Panel& b = panels[second];
                    const double dx = b.center.x() - a.center.x();
                    const double dy = b.center.y() - a.center.y();
                    if (dx > 2.8 * a.width) {
                        break;
                    }
                    const double ratio = std::hypot(dx, dy) / std::sqrt(a.width * b.width);
                    if (dx < 1.18 * a.width || std::abs(dy) > 0.8 * dx ||
                        !(a.width / b.width > 0.57 && a.width / b.width < 1.75) ||
                        !(a.height / b.height > 0.60 && a.height / b.height < 1.67) ||
                        !(ratio > 1.5 && ratio < 2.12)) {
                        continue;
                    }
                    std::optional<RadarObservation> observation = impl_->patch(*gray, a, b, up);
                    if (!observation.has_value()) {
                        continue;
                    }
                    if (found.has_value()) {
                        double maxDelta = 0.0;
                        for (std::size_t dot = 0; dot < 7; ++dot) {
                            maxDelta = std::max(maxDelta, (found->pixels[dot] - observation->pixels[dot]).cwiseAbs().maxCoeff());
                        }
                        if (maxDelta > 2.5) {
                            return std::nullopt;
                        }
                    }
                    if (!found.has_value() || observation->contrast > found->contrast) {
                        found = std::move(observation);
                    }
                }
            }
        }
        return found;
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

}  // namespace boomBirds::front
