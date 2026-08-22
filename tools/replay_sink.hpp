#pragma once

#include <string>
#include <vector>

namespace jsignal::replay {

    struct Publication {
        std::string mmsi;
        std::string payload;
    };

    std::vector<Publication>& sink();

}
