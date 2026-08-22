#pragma once

#include <cstdint>
#include <functional>

#include "SDRSettings.hpp"

namespace jsignal {

class SDRDevice {
public:
    using DataHandler = std::function<void(const uint8_t*, uint32_t)>;

    virtual ~SDRDevice() = default;

    virtual bool init(const SDRSettings& settings) = 0;

    virtual void startReceiving() = 0;
    virtual void stopReceiving() = 0;
};

}
