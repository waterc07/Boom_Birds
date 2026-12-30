#include "perception/front/PanelAppearance.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "perception/front/FrontImageInternal.hpp"

namespace boomBirds::front {

namespace {
constexpr int kPoolWidth = 12;
constexpr int kPoolHeight = 9;
constexpr std::size_t kPoolLength = 108;
constexpr std::array<double, 4> kBlockWeights = {0.35, 0.25, 0.20, 0.20};

std::array<double, kPoolLength> poolArray(const cv::Mat& input) {
    cv::Mat pooled;
    cv::resize(input, pooled, cv::Size(kPoolWidth, kPoolHeight), 0.0, 0.0, cv::INTER_AREA);
    std::array<double, kPoolLength> result{};
    for (int row = 0; row < kPoolHeight; ++row) {
        for (int column = 0; column < kPoolWidth; ++column) {
            result[static_cast<std::size_t>(row * kPoolWidth + column)] =
                static_cast<double>(pooled.at<float>(row, column));
        }
    }
    return result;
}

void appendNormalizedBlock(AppearanceDescriptor& output, std::size_t blockOffset, const std::array<double, kPoolLength>& values,
                           double weight) {
    double mean = 0.0;
    for (const double value : values) {
        mean += value;
    }
    mean /= static_cast<double>(kPoolLength);
    double squaredNorm = 0.0;
    for (const double value : values) {
        const double delta = value - mean;
        squaredNorm += delta * delta;
    }
    const double norm = std::max(std::sqrt(squaredNorm), 1.0e-5);
    const double scale = std::sqrt(weight) / norm;
    for (std::size_t index = 0; index < kPoolLength; ++index) {
        output[blockOffset + index] = (values[index] - mean) * scale;
    }
}

}  // namespace

std::optional<AppearanceDescriptor> computeAppearanceDescriptor(const ImageFrame& frame) {
    const std::optional<cv::Mat> gray = detail::mono8FromFrame(frame);
    if (!gray.has_value() || gray->empty()) {
        return std::nullopt;
    }
    try {
        cv::Mat thumb;
        if (gray->cols == static_cast<int>(kAppearanceThumbWidth) &&
            gray->rows == static_cast<int>(kAppearanceThumbHeight)) {
            thumb = *gray;
        } else {
            cv::resize(*gray, thumb, cv::Size(static_cast<int>(kAppearanceThumbWidth),
                                              static_cast<int>(kAppearanceThumbHeight)),
                       0.0, 0.0, cv::INTER_AREA);
        }
        cv::Mat pixels;
        thumb.convertTo(pixels, CV_32F);
        const auto mean = poolArray(pixels);
        cv::Mat squared;
        cv::multiply(pixels, pixels, squared);
        const auto secondMoment = poolArray(squared);
        std::array<double, kPoolLength> contrast{};
        for (std::size_t index = 0; index < kPoolLength; ++index) {
            contrast[index] = std::sqrt(std::max(0.0, secondMoment[index] - mean[index] * mean[index]));
        }
        cv::Mat gradientX;
        cv::Mat gradientY;
        cv::Sobel(pixels, gradientX, CV_32F, 1, 0);
        cv::Sobel(pixels, gradientY, CV_32F, 0, 1);
        cv::Mat absX;
        cv::Mat absY;
        cv::absdiff(gradientX, cv::Mat::zeros(gradientX.size(), gradientX.type()), absX);
        cv::absdiff(gradientY, cv::Mat::zeros(gradientY.size(), gradientY.type()), absY);
        cv::Mat blurredX;
        cv::Mat blurredY;
        cv::blur(absX, blurredX, cv::Size(5, 5));
        cv::blur(absY, blurredY, cv::Size(5, 5));
        const auto gradX = poolArray(blurredX);
        const auto gradY = poolArray(blurredY);
        AppearanceDescriptor output{};
        appendNormalizedBlock(output, 0 * kPoolLength, mean, kBlockWeights[0]);
        appendNormalizedBlock(output, 1 * kPoolLength, contrast, kBlockWeights[1]);
        appendNormalizedBlock(output, 2 * kPoolLength, gradX, kBlockWeights[2]);
        appendNormalizedBlock(output, 3 * kPoolLength, gradY, kBlockWeights[3]);
        return output;
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

double appearanceScore(const AppearanceDescriptor& first, const AppearanceDescriptor& second) noexcept {
    double dot = 0.0;
    for (std::size_t index = 0; index < first.size(); ++index) {
        dot += first[index] * second[index];
    }
    return std::min(1.0, std::max(0.0, dot));
}

std::optional<AppearanceMatch> bestAppearanceMatch(const std::vector<AppearanceReference>& references,
                                                   const AppearanceDescriptor& query, double minimumScore) {
    if (!std::isfinite(minimumScore)) {
        return std::nullopt;
    }
    std::optional<AppearanceMatch> best;
    for (const AppearanceReference& reference : references) {
        const double score = appearanceScore(reference.descriptor, query);
        if (!best.has_value() || score > best->score) {
            best = AppearanceMatch{reference.label, score};
        }
    }
    if (!best.has_value() || best->score < minimumScore) {
        return std::nullopt;
    }
    return best;
}

}  // namespace boomBirds::front
