#pragma once

#include <array>
#include <chrono>
#include <complex>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
using json = nlohmann::json;

#include <ais/message/AisMessage.hpp>
#include <ais/types.hpp>

#include "MQTTPublisher.hpp"
#include "SDRSettings.hpp"

namespace jsignal {

    class VesselState {
    public:
        VesselState() = default;
        explicit VesselState(std::string mmsi) : m_mmsi(std::move(mmsi)) {}

        bool update_with_message(const ais::message::AisMessage& msg);

        const std::string& get_mmsi() const { return m_mmsi; }
        long long get_last_seen_ms() const { return m_last_seen_ms; }
        bool has_position() const { return m_position.has_value(); }

        json to_json() const;

    private:
        bool apply_base_station(const ais::message::AisMessage& msg);
        bool apply_class_a_position(const ais::message::AisMessage& msg);
        bool apply_class_b_position(const ais::message::AisMessage& msg);
        bool apply_static_voyage(const ais::message::AisMessage& msg);
        bool apply_static_class_b(const ais::message::AisMessage& msg);

        std::string m_mmsi;
        long long m_last_seen_ms = 0;

        std::optional<ais::types::GlobalPosition> m_position;
        std::optional<double> m_speed_over_ground;
        std::optional<double> m_course_over_ground;
        std::optional<int> m_true_heading;
        std::optional<ais::types::NavigationStatus> m_navigation_status;

        std::string m_vessel_name;
        std::string m_call_sign;
        std::string m_destination;
        std::optional<double> m_draught;
        int m_ship_type = 0;
        int m_imo_number = 0;
        bool m_has_ship_type = false;
        bool m_is_base_station = false;
    };


    struct Channel {
        std::string name;
        double nco_phase = 0.0;
        double nco_step = 0.0;

        std::vector<std::complex<float>> history;
        size_t history_pos = 0;
        size_t decimation_counter = 0;

        std::vector<std::complex<float>> iq_buffer;

        size_t scan_offset = 1;

        std::vector<std::complex<float>> history_corr;
        std::vector<float> history_power;
        size_t ring_pos = 0;
        size_t ring_filled = 0;
        double energy = 0.0;
        double peak_metric = 0.0;
        size_t peak_index = 0;
        std::vector<std::complex<float>> peak_partials;

        unsigned long bursts = 0;
        unsigned long frames = 0;

        unsigned long total_bursts = 0;
        unsigned long total_frames = 0;
        unsigned long total_messages = 0;
        size_t mute_until = 0;
    };


    class AISProcessor {
    public:
        struct Counters {
            unsigned long bursts = 0;
            unsigned long frames = 0;
            unsigned long messages = 0;
        };

        AISProcessor(const SDRSettings& sdr_settings,
                     const VesselSettings& vessel_settings,
                     MQTTPublisher& publisher);
        ~AISProcessor();

        void processRawData(const uint8_t* buf, uint32_t len);

        Counters counters() const;

    private:
        void channelize(const std::vector<std::complex<float>>& samples);
        void detect_bursts(Channel& channel);
        std::vector<int> demodulate_burst(Channel& channel, size_t offset, size_t phase,
                                          double offset_hz);

        bool handle_burst(Channel& channel, size_t offset, double offset_hz);
        void handle_message(const ais::message::AisMessage& message);
        void report_stats();
        void expire_stale_vessels();

        std::vector<std::complex<float>> m_raw_buffer;
        std::vector<float> m_taps;
        std::vector<std::complex<float>> m_preamble;
        std::vector<std::complex<float>> m_branch_waveforms;
        std::vector<std::complex<float>> m_burst_iq;
        std::vector<uint8_t> m_traceback;
        std::array<Channel, 2> m_channels;
        size_t m_decimation;

        VesselSettings m_settings;
        MQTTPublisher& m_publisher;
        std::map<std::string, VesselState> m_vessel_db;
        std::mutex m_db_mutex;
        std::chrono::steady_clock::time_point m_last_sweep;
        std::chrono::steady_clock::time_point m_last_stats;
    };

}
