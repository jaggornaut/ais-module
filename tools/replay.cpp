#include "AISProcessor.hpp"
#include "MQTTPublisher.hpp"
#include "SDRSettings.hpp"

#include "replay_sink.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace jsignal::replay {

    std::vector<Publication>& sink() {
        static std::vector<Publication> publications;
        return publications;
    }

}

namespace {

    constexpr size_t BLOCK_BYTES = 262144;

    void usage(const char* program) {
        std::cerr << "Usage: " << program << " <capture.cu8> [sample_rate] [center_hz]\n"
                  << "Defaults: sample_rate 1536000, center_hz 162000000\n";
    }

}

int main(int argc, char* argv[]) {
    if (argc < 2 || argc > 4) {
        usage(argv[0]);
        return 1;
    }

    jsignal::SDRSettings sdr_settings;
    sdr_settings.device_index = 0;
    sdr_settings.sample_rate = argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 1536000;
    sdr_settings.center_frequency = argc > 3 ? std::strtoul(argv[3], nullptr, 10) : 162000000;
    sdr_settings.tuner_auto = true;
    sdr_settings.tuner_gain = 0;
    sdr_settings.rtl_agc = true;

    jsignal::VesselSettings vessel_settings;
    vessel_settings.expiry_seconds = 100000;

    jsignal::MQTTSettings mqtt_settings;
    mqtt_settings.topic_base = "ais/vessel/";

    std::FILE* file = std::fopen(argv[1], "rb");
    if (!file) {
        std::cerr << "replay: cannot open " << argv[1] << std::endl;
        return 1;
    }

    jsignal::MQTTPublisher publisher(mqtt_settings);
    jsignal::AISProcessor processor(sdr_settings, vessel_settings, publisher);

    std::vector<uint8_t> block(BLOCK_BYTES);
    size_t total_bytes = 0;
    const auto started = std::chrono::steady_clock::now();

    while (true) {
        const size_t read = std::fread(block.data(), 1, block.size(), file);
        if (read < 2) break;
        processor.processRawData(block.data(), static_cast<uint32_t>(read));
        total_bytes += read;
    }
    std::fclose(file);

    const double wall_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - started).count();
    const double signal_s = static_cast<double>(total_bytes / 2) / sdr_settings.sample_rate;

    const jsignal::AISProcessor::Counters counters = processor.counters();
    const std::vector<jsignal::replay::Publication>& published = jsignal::replay::sink();

    std::map<std::string, int> per_mmsi;
    for (const jsignal::replay::Publication& publication : published) {
        ++per_mmsi[publication.mmsi];
    }

    std::cout << "\n--- replay ---\n"
              << "signal      " << signal_s << " s in " << wall_s << " s wall ("
              << signal_s / wall_s << "x realtime)\n"
              << "bursts      " << counters.bursts << "\n"
              << "frames      " << counters.frames << "  (CRC valid)\n"
              << "messages    " << counters.messages << "  (decoded)\n"
              << "publishes   " << published.size() << "\n"
              << "vessels     " << per_mmsi.size() << std::endl;

    for (const auto& [mmsi, count] : per_mmsi) {
        std::cout << "  " << mmsi << "  x" << count << std::endl;
    }

    std::cout << "\n--- payloads ---" << std::endl;
    for (const jsignal::replay::Publication& publication : published) {
        std::cout << publication.payload << std::endl;
    }

    return 0;
}
