#include "application/TagReplay.hpp"

#include <exception>
#include <iostream>
#include <string>

int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::cerr << "bb_tag_replay <mission.yaml> <sim_nadir.yaml> < ticks.jsonl > decisions.jsonl\n";
        return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 2;
    }
    try {
        return boomBirds::app::offline::runTagReplay(argv[1], argv[2]);
    } catch (const std::exception& error) {
        std::cerr << "bb_tag_replay: " << error.what() << '\n';
        return 2;
    }
}
