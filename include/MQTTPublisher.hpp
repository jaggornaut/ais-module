#pragma once

#include <string>
#include <memory>
#include <mqtt/client.h>

namespace jsignal {

struct MQTTSettings {
    std::string broker_address;
    std::string client_id;
    std::string topic_base;
};

class MQTTPublisher {
public:
    MQTTPublisher(const MQTTSettings& settings);

    ~MQTTPublisher();

    bool connect();

    void publish(const std::string& mmsi, const std::string& payload);

private:
    std::unique_ptr<mqtt::client> m_client;
    std::string m_topic_base;
};

}
