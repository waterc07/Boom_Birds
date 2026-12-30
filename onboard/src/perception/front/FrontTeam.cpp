#include "perception/front/FrontTeam.hpp"

#include <stdexcept>
#include <string>

namespace boomBirds::front {

const char* toString(Team team) noexcept {
    switch (team) {
        case Team::Blue: return "blue";
        case Team::Red: return "red";
    }
    return "unknown";
}

Team teamFromString(std::string_view text) {
    if (text == "blue") {
        return Team::Blue;
    }
    if (text == "red") {
        return Team::Red;
    }
    throw std::invalid_argument("expected team blue or red, got '" + std::string(text) + "'");
}

}  // namespace boomBirds::front
