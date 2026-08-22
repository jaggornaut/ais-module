#include "AISProcessor.hpp"

#include <ais/decoder.hpp>
#include <ais/message/BaseStationReport.hpp>
#include <ais/message/PositionReportClassA.hpp>
#include <ais/message/PositionReportClassB.hpp>
#include <ais/message/StaticVoyageData.hpp>
#include <ais/message/StaticDataReportClassB.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <iostream>

namespace jsignal {

namespace {

    constexpr double PI = 3.14159265358979323846;

    constexpr uint32_t CHANNEL_A_HZ = 161975000;
    constexpr uint32_t CHANNEL_B_HZ = 162025000;

    constexpr uint32_t BASEBAND_RATE = 96000;
    constexpr double CUTOFF_HZ = 12000.0;
    constexpr int TAP_COUNT = 161;

    constexpr int SPB = 10;
    constexpr int PERIOD = 4 * SPB;
    constexpr int BLOCKS = 6;
    constexpr int WINDOW = PERIOD * BLOCKS;
    constexpr int RING = 256;
    constexpr double DEVIATION_HZ = 2400.0;

    constexpr double GAUSSIAN_BT = 0.4;
    constexpr int PULSE_SPAN = 3;
    constexpr int MEMORY_STATES = 1 << (PULSE_SPAN - 1);
    constexpr int PHASE_STATES = 4;
    constexpr int TRELLIS_STATES = PHASE_STATES * MEMORY_STATES;
    constexpr int BRANCH_COUNT = 1 << PULSE_SPAN;
    constexpr int MIN_BURST_SYMBOLS = 224;
    constexpr int MAX_BURST_SYMBOLS = 576;
    constexpr float PHASE_GAIN = 0.25f;
    constexpr float DRIFT_GAIN = 0.006f;

    long long now_ms() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count();
    }

    std::vector<float> design_lowpass(double cutoff_hz, double sample_rate, int taps) {
        std::vector<float> h(taps);
        const double fc = cutoff_hz / sample_rate;
        const double middle = (taps - 1) / 2.0;
        double sum = 0.0;

        for (int i = 0; i < taps; ++i) {
            const double n = i - middle;
            const double sinc = (n == 0.0) ? 2.0 * fc
                                           : std::sin(2.0 * PI * fc * n) / (PI * n);
            const double window = 0.54 - 0.46 * std::cos(2.0 * PI * i / (taps - 1));
            h[i] = static_cast<float>(sinc * window);
            sum += h[i];
        }

        for (float& tap : h) {
            tap = static_cast<float>(tap / sum);
        }
        return h;
    }

    std::vector<double> integrate_gaussian_pulse(double bt, int span, int points_per_symbol) {
        const int points = span * points_per_symbol;
        const double edge = 2.0 * PI * bt / std::sqrt(std::log(2.0));

        std::vector<double> phase_response(points + 1);
        double previous_pulse = 0.0;

        for (int i = 0; i <= points; ++i) {
            const double t = static_cast<double>(i) / points_per_symbol - span / 2.0;
            const double leading = std::erfc(edge * (t - 0.5) / std::sqrt(2.0));
            const double trailing = std::erfc(edge * (t + 0.5) / std::sqrt(2.0));
            const double pulse = 0.25 * (leading - trailing);

            if (i > 0) {
                phase_response[i] = phase_response[i - 1]
                                  + 0.5 * (pulse + previous_pulse) / points_per_symbol;
            }
            previous_pulse = pulse;
        }

        const double full_symbol_turn = 0.5;
        for (double& value : phase_response) value *= full_symbol_turn / phase_response[points];
        return phase_response;
    }

    std::vector<std::complex<float>> design_branch_waveforms(double bt, int span, int spb) {
        constexpr int OVERSAMPLE = 32;

        const std::vector<double> phase_response =
                integrate_gaussian_pulse(bt, span, spb * OVERSAMPLE);

        const int combinations = 1 << span;
        std::vector<std::complex<float>> table(static_cast<size_t>(combinations) * spb);

        for (int combination = 0; combination < combinations; ++combination) {
            for (int k = 0; k < spb; ++k) {
                double phase = 0.0;
                for (int age = 0; age < span; ++age) {
                    const double symbol = ((combination >> age) & 1) ? 1.0 : -1.0;
                    phase += symbol * phase_response[(age * spb + k) * OVERSAMPLE];
                }
                phase *= PI;
                table[static_cast<size_t>(combination) * spb + k] = {
                        static_cast<float>(std::cos(phase)),
                        static_cast<float>(std::sin(phase))};
            }
        }
        return table;
    }

}

bool VesselState::apply_class_a_position(const ais::message::AisMessage& msg) {
    const auto& report = static_cast<const ais::message::PositionReportClassA&>(msg);

    m_position = report.get_position();
    m_speed_over_ground = report.get_speed_over_ground();
    m_course_over_ground = report.get_course_over_ground();
    m_true_heading = report.get_true_heading();
    m_navigation_status = report.get_navigation_status();
    return true;
}

bool VesselState::apply_base_station(const ais::message::AisMessage& msg) {
    const auto& report = static_cast<const ais::message::BaseStationReport&>(msg);

    m_position = report.get_position();
    m_is_base_station = true;
    return true;
}

bool VesselState::apply_class_b_position(const ais::message::AisMessage& msg) {
    const auto& report = static_cast<const ais::message::PositionReportClassB&>(msg);

    m_position = report.get_position();
    m_speed_over_ground = report.get_speed_over_ground();
    m_course_over_ground = report.get_course_over_ground();
    m_true_heading = report.get_true_heading();

    if (report.is_extended()) {
        if (!report.get_vessel_name().empty()) m_vessel_name = report.get_vessel_name();
        m_ship_type = report.get_ship_type();
        m_has_ship_type = true;
    }
    return true;
}

bool VesselState::apply_static_voyage(const ais::message::AisMessage& msg) {
    const auto& report = static_cast<const ais::message::StaticVoyageData&>(msg);

    if (!report.get_vessel_name().empty()) m_vessel_name = report.get_vessel_name();
    if (!report.get_call_sign().empty()) m_call_sign = report.get_call_sign();
    if (!report.get_destination().empty()) m_destination = report.get_destination();
    if (report.get_draught()) m_draught = report.get_draught();
    if (report.get_imo_number() > 0) m_imo_number = report.get_imo_number();

    m_ship_type = report.get_ship_type();
    m_has_ship_type = true;
    return false;
}

bool VesselState::apply_static_class_b(const ais::message::AisMessage& msg) {
    const auto& report = static_cast<const ais::message::StaticDataReportClassB&>(msg);

    if (report.is_part_a() && !report.get_vessel_name().empty()) {
        m_vessel_name = report.get_vessel_name();
    }
    if (report.is_part_b()) {
        if (!report.get_call_sign().empty()) m_call_sign = report.get_call_sign();
        m_ship_type = report.get_ship_type();
        m_has_ship_type = true;
    }
    return false;
}

bool VesselState::update_with_message(const ais::message::AisMessage& msg) {
    m_last_seen_ms = now_ms();

    switch (msg.get_message_type()) {
        case 1: case 2: case 3:
            return apply_class_a_position(msg);
        case 18: case 19:
            return apply_class_b_position(msg);
        case 4:
            return apply_base_station(msg);
        case 5:
            return apply_static_voyage(msg);
        case 24:
            return apply_static_class_b(msg);
        default:
            return false;
    }
}

json VesselState::to_json() const {
    json data;
    data["mmsi"] = m_mmsi;
    data["last_seen_ms"] = m_last_seen_ms;

    if (m_position) {
        data["latitude"] = m_position->latitude;
        data["longitude"] = m_position->longitude;
    }
    if (m_speed_over_ground) data["sog_kts"] = *m_speed_over_ground;
    if (m_course_over_ground) data["cog_deg"] = *m_course_over_ground;
    if (m_true_heading) data["heading_deg"] = *m_true_heading;
    if (m_navigation_status) data["nav_status"] = ais::types::to_string(*m_navigation_status);

    if (!m_vessel_name.empty()) data["vessel_name"] = m_vessel_name;
    if (!m_call_sign.empty()) data["call_sign"] = m_call_sign;
    if (!m_destination.empty()) data["destination"] = m_destination;
    if (m_draught) data["draught_m"] = *m_draught;
    if (m_imo_number > 0) data["imo"] = m_imo_number;
    if (m_is_base_station) data["base_station"] = true;
    if (m_has_ship_type) {
        data["ship_type"] = ais::types::ship_type_to_string(m_ship_type);
        data["ship_type_code"] = m_ship_type;
    }

    return data;
}


AISProcessor::AISProcessor(const SDRSettings& sdr_settings,
                           const VesselSettings& vessel_settings,
                           MQTTPublisher& publisher)
    : m_settings(vessel_settings), m_publisher(publisher),
      m_last_sweep(std::chrono::steady_clock::now()),
      m_last_stats(std::chrono::steady_clock::now())
{
    const double sample_rate = static_cast<double>(sdr_settings.sample_rate);
    m_decimation = sdr_settings.sample_rate / BASEBAND_RATE;

    if (m_decimation < 1 || sdr_settings.sample_rate % BASEBAND_RATE != 0) {
        throw std::runtime_error("Sample rate must be a multiple of "
                                 + std::to_string(BASEBAND_RATE)
                                 + " Hz (1536000 recommended)");
    }

    m_taps = design_lowpass(CUTOFF_HZ, sample_rate, TAP_COUNT);

    m_preamble.resize(PERIOD);
    {
        double phase = 0.0;
        const double step = 2.0 * PI * DEVIATION_HZ / BASEBAND_RATE;
        for (int n = 0; n < PERIOD; ++n) {
            m_preamble[n] = {static_cast<float>(std::cos(phase)),
                             static_cast<float>(std::sin(phase))};
            phase += (n < PERIOD / 2) ? step : -step;
        }
    }

    m_branch_waveforms = design_branch_waveforms(GAUSSIAN_BT, PULSE_SPAN, SPB);

    const uint32_t channel_hz[2] = {CHANNEL_A_HZ, CHANNEL_B_HZ};
    const char* channel_name[2] = {"A", "B"};

    for (size_t c = 0; c < m_channels.size(); ++c) {
        Channel& channel = m_channels[c];
        channel.name = channel_name[c];
        channel.history.assign(2 * TAP_COUNT, {0.0f, 0.0f});

        const double offset_hz = static_cast<double>(channel_hz[c])
                               - static_cast<double>(sdr_settings.center_frequency);
        channel.nco_step = -2.0 * PI * offset_hz / sample_rate;

        std::cout << "AISProcessor: Channel " << channel.name << " at "
                  << channel_hz[c] / 1e6 << " MHz, offset "
                  << offset_hz / 1e3 << " kHz" << std::endl;
    }

    std::cout << "AISProcessor: Baseband " << BASEBAND_RATE / 1000 << " kHz, decimation "
              << m_decimation << ", " << TAP_COUNT << " taps" << std::endl;
    std::cout << "AISProcessor: Initialized" << std::endl;
}

AISProcessor::~AISProcessor() = default;

AISProcessor::Counters AISProcessor::counters() const {
    Counters totals;
    for (const Channel& channel : m_channels) {
        totals.bursts += channel.total_bursts;
        totals.frames += channel.total_frames;
        totals.messages += channel.total_messages;
    }
    return totals;
}

void AISProcessor::processRawData(const uint8_t* buf, uint32_t len) {
    if (!buf || len < 2) return;

    const uint32_t num_samples = len / 2;
    m_raw_buffer.clear();
    m_raw_buffer.reserve(num_samples);

    for (uint32_t i = 0; i < num_samples; ++i) {
        float I = (static_cast<float>(buf[i * 2])     - 127.5f) / 127.5f;
        float Q = (static_cast<float>(buf[i * 2 + 1]) - 127.5f) / 127.5f;
        m_raw_buffer.emplace_back(I, Q);
    }

    channelize(m_raw_buffer);

    for (Channel& channel : m_channels) {
        detect_bursts(channel);
    }

    report_stats();
    expire_stale_vessels();
}

void AISProcessor::channelize(const std::vector<std::complex<float>>& samples) {
    for (Channel& channel : m_channels) {
        for (const std::complex<float>& sample : samples) {
            const std::complex<float> mixed = sample * std::complex<float>(
                    static_cast<float>(std::cos(channel.nco_phase)),
                    static_cast<float>(std::sin(channel.nco_phase)));

            channel.nco_phase += channel.nco_step;
            if (channel.nco_phase < -PI) channel.nco_phase += 2.0 * PI;
            if (channel.nco_phase > PI) channel.nco_phase -= 2.0 * PI;

            channel.history[channel.history_pos] = mixed;
            channel.history[channel.history_pos + TAP_COUNT] = mixed;
            if (++channel.history_pos == TAP_COUNT) channel.history_pos = 0;

            if (++channel.decimation_counter < m_decimation) continue;
            channel.decimation_counter = 0;

            const std::complex<float>* window = channel.history.data() + channel.history_pos;
            std::complex<float> accumulator(0.0f, 0.0f);
            for (int tap = 0; tap < TAP_COUNT; ++tap) {
                accumulator += window[tap] * m_taps[tap];
            }
            channel.iq_buffer.push_back(accumulator);
        }
    }
}

void AISProcessor::detect_bursts(Channel& channel) {
    constexpr double THRESHOLD = 0.25;
    constexpr size_t SLOT_SMP = 256 * SPB;
    constexpr size_t FRAME_MUTE_SMP = 2000;

    const size_t size = channel.iq_buffer.size();
    if (size < SLOT_SMP + WINDOW + 2) return;

    const std::complex<float>* z = channel.iq_buffer.data();
    const size_t limit = size - SLOT_SMP;
    if (channel.scan_offset < static_cast<size_t>(WINDOW)) channel.scan_offset = WINDOW;

    if (channel.history_corr.empty()) {
        channel.history_corr.assign(RING, {0.0f, 0.0f});
        channel.history_power.assign(RING, 0.0f);
    }

    for (size_t i = channel.scan_offset; i < limit; ++i) {
        std::complex<float> partial(0.0f, 0.0f);
        for (int k = 0; k < PERIOD; ++k) {
            partial += z[i - PERIOD + 1 + k] * std::conj(m_preamble[k]);
        }

        const float power = std::norm(z[i]);
        channel.energy += power - channel.history_power[channel.ring_pos];
        channel.history_power[channel.ring_pos] = power;
        channel.history_corr[channel.ring_pos] = partial;
        channel.ring_pos = (channel.ring_pos + 1) % RING;
        if (channel.ring_filled < RING) { ++channel.ring_filled; continue; }
        if (channel.energy <= 0.0) continue;

        double best_bin_energy = 0.0;
        for (int bin = 0; bin < BLOCKS; ++bin) {
            std::complex<double> bin_sum(0.0, 0.0);
            for (int m = 0; m < BLOCKS; ++m) {
                const size_t slot = (channel.ring_pos + RING - 1 - m * PERIOD) % RING;
                const double angle = 2.0 * PI * bin * m / BLOCKS;
                bin_sum += std::complex<double>(channel.history_corr[slot]) *
                           std::complex<double>(std::cos(angle), std::sin(angle));
            }
            best_bin_energy = std::max(best_bin_energy, std::norm(bin_sum));
        }

        const double metric = best_bin_energy / (static_cast<double>(WINDOW) * channel.energy);

        if (metric >= THRESHOLD) {
            if (i >= channel.mute_until && metric > channel.peak_metric) {
                channel.peak_metric = metric;
                channel.peak_index = i;
                channel.peak_partials.resize(BLOCKS);
                for (int m = 0; m < BLOCKS; ++m) {
                    const size_t slot = (channel.ring_pos + RING - 1 - m * PERIOD) % RING;
                    channel.peak_partials[BLOCKS - 1 - m] = channel.history_corr[slot];
                }
            }
            continue;
        }
        if (channel.peak_metric <= 0.0) continue;
        channel.peak_metric = 0.0;

        std::complex<double> rotation_per_period(0.0, 0.0);
        for (int m = 1; m < BLOCKS; ++m) {
            rotation_per_period += std::complex<double>(channel.peak_partials[m]) *
                                   std::conj(std::complex<double>(channel.peak_partials[m - 1]));
        }
        const double offset_hz =
                std::arg(rotation_per_period) * BASEBAND_RATE / (2.0 * PI * PERIOD);

        ++channel.bursts;
        ++channel.total_bursts;
        if (handle_burst(channel, channel.peak_index, offset_hz)) {
            channel.mute_until = channel.peak_index + FRAME_MUTE_SMP;
        }
    }

    const size_t drop = limit - WINDOW;
    channel.iq_buffer.erase(channel.iq_buffer.begin(), channel.iq_buffer.begin() + drop);
    channel.mute_until = channel.mute_until > drop ? channel.mute_until - drop : 0;
    channel.scan_offset = WINDOW;
}

std::vector<int> AISProcessor::demodulate_burst(Channel& channel, size_t offset, size_t phase,
                                                double offset_hz) {
    const size_t size = channel.iq_buffer.size();
    if (offset + 1 < static_cast<size_t>(WINDOW)) return {};

    const size_t preamble_start = offset + 1 - WINDOW + phase;
    if (preamble_start >= size) return {};

    const int symbols = static_cast<int>(std::min<size_t>((size - preamble_start) / SPB,
                                                          MAX_BURST_SYMBOLS));
    if (symbols < MIN_BURST_SYMBOLS) return {};

    m_burst_iq.resize(static_cast<size_t>(symbols) * SPB);
    {
        const std::complex<float>* z = channel.iq_buffer.data() + preamble_start;
        const double radians_per_sample = -2.0 * PI * offset_hz / BASEBAND_RATE;
        const std::complex<double> step(std::cos(radians_per_sample),
                                        std::sin(radians_per_sample));
        std::complex<double> rotator(1.0, 0.0);

        for (size_t n = 0; n < m_burst_iq.size(); ++n) {
            m_burst_iq[n] = z[n] * std::complex<float>(static_cast<float>(rotator.real()),
                                                       static_cast<float>(rotator.imag()));
            rotator *= step;
        }
    }

    m_traceback.assign(static_cast<size_t>(symbols) * TRELLIS_STATES, 0);

    std::array<double, TRELLIS_STATES> metric{}, next_metric{};
    std::array<float, TRELLIS_STATES> carrier_phase{}, next_carrier_phase{};
    std::array<float, TRELLIS_STATES> carrier_drift{}, next_carrier_drift{};

    for (int n = 0; n < symbols; ++n) {
        const std::complex<float>* received = m_burst_iq.data() + static_cast<size_t>(n) * SPB;

        std::array<std::complex<float>, BRANCH_COUNT> branch_fit;
        std::array<float, BRANCH_COUNT> branch_scale;
        for (int combination = 0; combination < BRANCH_COUNT; ++combination) {
            const std::complex<float>* shape =
                    m_branch_waveforms.data() + static_cast<size_t>(combination) * SPB;
            std::complex<float> accumulator(0.0f, 0.0f);
            for (int k = 0; k < SPB; ++k) {
                accumulator += received[k] * std::conj(shape[k]);
            }
            branch_fit[combination] = accumulator;
            branch_scale[combination] = 1.0f / (std::abs(accumulator) + 1e-12f);
        }

        next_metric.fill(-1e30);

        for (int state = 0; state < TRELLIS_STATES; ++state) {
            const int turn = state / MEMORY_STATES;
            const int memory = state % MEMORY_STATES;

            const float reference = carrier_phase[state] + turn * static_cast<float>(PI / 2.0);
            const float cosine = std::cos(reference);
            const float sine = std::sin(reference);

            const int oldest_symbol = (memory >> (PULSE_SPAN - 2)) & 1;
            const int next_turn = (turn + (oldest_symbol ? 1 : 3)) & 3;

            for (int bit = 0; bit < 2; ++bit) {
                const int combination = bit | (memory << 1);
                const std::complex<float>& fit = branch_fit[combination];

                const float in_phase = fit.real() * cosine + fit.imag() * sine;
                const double candidate = metric[state] + in_phase;

                const int next_state = next_turn * MEMORY_STATES
                                     + (((memory << 1) | bit) & (MEMORY_STATES - 1));
                if (candidate <= next_metric[next_state]) continue;

                const float phase_error = (fit.imag() * cosine - fit.real() * sine)
                                        * branch_scale[combination];
                next_metric[next_state] = candidate;
                next_carrier_phase[next_state] = carrier_phase[state] + carrier_drift[state]
                                               + PHASE_GAIN * phase_error;
                next_carrier_drift[next_state] = carrier_drift[state]
                                               + DRIFT_GAIN * phase_error;
                m_traceback[static_cast<size_t>(n) * TRELLIS_STATES + next_state] =
                        static_cast<uint8_t>(state);
            }
        }

        metric = next_metric;
        carrier_phase = next_carrier_phase;
        carrier_drift = next_carrier_drift;
    }

    int survivor = 0;
    for (int state = 1; state < TRELLIS_STATES; ++state) {
        if (metric[state] > metric[survivor]) survivor = state;
    }

    std::vector<int> bits(symbols);
    for (int n = symbols - 1; n >= 0; --n) {
        bits[n] = (survivor % MEMORY_STATES) & 1;
        survivor = m_traceback[static_cast<size_t>(n) * TRELLIS_STATES + survivor];
    }
    return bits;
}

bool AISProcessor::handle_burst(Channel& channel, size_t offset, double offset_hz) {
    for (size_t phase = 0; phase < SPB; ++phase) {
        const std::vector<int> frame_bits = demodulate_burst(channel, offset, phase, offset_hz);
        if (frame_bits.empty()) continue;

        auto payload_bits = ais::decoder::deframe(frame_bits);
        if (!payload_bits) continue;

        ++channel.frames;
        ++channel.total_frames;

        if (auto message = ais::decoder::decode(*payload_bits)) {
            ++channel.total_messages;
            handle_message(*message);
        }
        return true;
    }
    return false;
}

void AISProcessor::handle_message(const ais::message::AisMessage& message) {
    std::string payload;
    const std::string mmsi = message.get_mmsi();

    {
        std::lock_guard<std::mutex> lock(m_db_mutex);

        auto it = m_vessel_db.find(mmsi);
        if (it == m_vessel_db.end()) {
            it = m_vessel_db.emplace(mmsi, VesselState(mmsi)).first;
        }

        VesselState& vessel = it->second;
        const bool position_updated = vessel.update_with_message(message);

        if (position_updated && vessel.has_position()) {
            payload = vessel.to_json().dump();
        }
    }

    if (!payload.empty()) {
        m_publisher.publish(mmsi, payload);
    }
}

void AISProcessor::report_stats() {
    constexpr int WINDOW_S = 10;

    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - m_last_stats).count();
    if (elapsed < WINDOW_S) return;
    m_last_stats = now;

    std::cout << "AISProcessor: last " << elapsed << "s";
    for (Channel& channel : m_channels) {
        std::cout << " | " << channel.name
                  << " bursts " << channel.bursts
                  << " frames " << channel.frames;
        channel.bursts = 0;
        channel.frames = 0;
    }

    std::lock_guard<std::mutex> lock(m_db_mutex);
    std::cout << " | vessels " << m_vessel_db.size() << std::endl;
}

void AISProcessor::expire_stale_vessels() {
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::seconds>(now - m_last_sweep).count() < 60) {
        return;
    }
    m_last_sweep = now;

    const long long cutoff = now_ms() - static_cast<long long>(m_settings.expiry_seconds) * 1000;

    std::lock_guard<std::mutex> lock(m_db_mutex);
    for (auto it = m_vessel_db.begin(); it != m_vessel_db.end();) {
        it = it->second.get_last_seen_ms() < cutoff ? m_vessel_db.erase(it) : std::next(it);
    }
}

}
