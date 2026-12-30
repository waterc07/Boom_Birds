#pragma once

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"

namespace boomBirds::app::offline {

inline RuntimeTime readTime(const YAML::Node& node) {
    const auto stamp = node.as<std::int64_t>();
    if (stamp < 0) {
        throw std::invalid_argument("negative timestamp");
    }
    return RuntimeTime::fromNanoseconds(stamp);
}

template <int size>
Eigen::Matrix<double, size, 1> readVector(const YAML::Node& node) {
    if (!node.IsSequence() || node.size() != size) {
        throw std::invalid_argument("unexpected vector size");
    }
    Eigen::Matrix<double, size, 1> value;
    for (int i = 0; i < size; ++i) {
        value[i] = node[i].as<double>();
    }
    if (!value.allFinite()) {
        throw std::invalid_argument("non-finite vector");
    }
    return value;
}

}  // namespace boomBirds::app::offline
