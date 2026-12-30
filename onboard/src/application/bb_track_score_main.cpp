#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "application/OfflineData.hpp"
#include "simulation/evaluation/TrackScore.hpp"

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: bb_track_score <flat/frames.jsonl>\n";
        return 2;
    }
    std::size_t lineNumber = 0;
    try {
        std::ifstream input(argv[1]);
        if (!input) {
            throw std::runtime_error("cannot open input");
        }
        std::vector<boomBirds::Vec3> truth;
        std::vector<boomBirds::Vec3> estimate;
        double previous = -1;
        for (std::string line; std::getline(input, line);) {
            ++lineNumber;
            const auto row = YAML::Load(line);
            const auto time = row["t"].as<double>();
            if (!std::isfinite(time) || time < 0 || time <= previous) {
                throw std::invalid_argument("expected strictly increasing nonnegative t");
            }
            previous = time;
            truth.emplace_back(row["x"].as<double>(), row["y"].as<double>(), row["z"].as<double>());
            estimate.push_back(boomBirds::app::offline::readVector<3>(row["estimate"]));
        }
        if (input.bad()) {
            throw std::runtime_error("input read failure");
        }
        const auto stats = boomBirds::evaluation::comparePositions(truth, estimate);
        std::cout << std::setprecision(17) << "{\"schema\":\"bb.position-score.v1\",\"count\":" << stats.count
                  << ",\"xy95M\":" << stats.xy95M << ",\"z95M\":" << stats.z95M
                  << ",\"rmse3dM\":" << stats.rmse3dM << ",\"finalXyM\":" << stats.finalXyM
                  << ",\"yaw95Deg\":null}\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << argv[1] << ':' << lineNumber << ": " << error.what() << '\n';
        return 2;
    }
}
