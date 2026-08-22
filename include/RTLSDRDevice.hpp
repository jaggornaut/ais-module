#pragma once

#include "SDRDevice.hpp"
#include "DataQueue.hpp"
#include <rtl-sdr.h>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>
#include <utility>

namespace jsignal {

class RTLSDRDevice : public SDRDevice {
public:
    RTLSDRDevice();
    ~RTLSDRDevice() override;

    bool init(const SDRSettings& settings) override;

    void startReceiving() override;
    void stopReceiving() override;

    void setQueue(DataQueue* queue) {
        m_queue = queue;
    }

    using DeviceLostHandler = std::function<void()>;

    void setDeviceLostHandler(DeviceLostHandler handler) {
        m_onDeviceLost = std::move(handler);
    }

private:
    void receive();
    static void callback(uint8_t* buf, uint32_t len, void* ctx);

    std::unique_ptr<rtlsdr_dev_t, decltype(&rtlsdr_close)> m_dev;
    std::thread   m_thread;
    std::atomic<bool> m_isReceiving;
    std::atomic<bool> m_stopRequested;

    DataQueue* m_queue;
    DeviceLostHandler m_onDeviceLost;

    uint32_t m_center_frequency;
    uint32_t m_sample_rate;
    int      m_tuner_gain;
};

}
