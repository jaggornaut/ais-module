#include "MQTTPublisher.hpp"

#include "replay_sink.hpp"

namespace jsignal {

MQTTPublisher::MQTTPublisher(const MQTTSettings& settings)
    : m_client(nullptr), m_topic_base(settings.topic_base) {}

MQTTPublisher::~MQTTPublisher() = default;

bool MQTTPublisher::connect() { return true; }

void MQTTPublisher::publish(const std::string& mmsi, const std::string& payload) {
    replay::sink().push_back({mmsi, payload});
}

}
