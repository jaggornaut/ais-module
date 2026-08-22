#pragma once

#include <vector>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <cstdint>
#include <iostream>

namespace jsignal {

    using DataBuffer = std::vector<uint8_t>;

    class DataQueue {
    public:
        static constexpr size_t MAX_BUFFERS = 64;

        DataQueue() : m_running(true) {}

        void push(DataBuffer&& data) {
            {
                std::lock_guard<std::mutex> lock(m_mutex);

                if (m_queue.size() >= MAX_BUFFERS) {
                    m_queue.pop();
                    if (++m_dropped % 64 == 1) {
                        std::cerr << "\033[1;33mSDR: Processing cannot keep up, "
                                  << m_dropped << " buffers dropped so far.\033[0m" << std::endl;
                    }
                }
                m_queue.push(std::move(data));
            }
            m_cond.notify_one();
        }

        unsigned long dropped() const {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_dropped;
        }

        DataBuffer pop() {
            std::unique_lock<std::mutex> lock(m_mutex);

            m_cond.wait(lock, [this] {
                return !m_queue.empty() || !m_running;
            });

            if (!m_running && m_queue.empty()) {
                return {};
            }

            DataBuffer data = std::move(m_queue.front());
            m_queue.pop();
            return data;
        }

        void stop() {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_running = false;
            }
            m_cond.notify_all();
        }

    private:
        bool m_running;
        unsigned long m_dropped = 0;
        std::queue<DataBuffer> m_queue;
        mutable std::mutex m_mutex;
        std::condition_variable m_cond;
    };

}
