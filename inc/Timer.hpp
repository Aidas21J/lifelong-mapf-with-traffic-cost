#pragma once

#include <chrono>
#include <iostream>
#include <utility>

class Timer {
public:
    Timer()
        : m_Name(std::string("")),
          m_PrintOnDestruction(false),
          m_Start(std::chrono::high_resolution_clock::now()) {
    }

    explicit Timer(std::string name)
        : m_Name(std::move(name)),
          m_PrintOnDestruction(true),
          m_Start(std::chrono::high_resolution_clock::now()) {
    }

    [[nodiscard]] uint32_t millis() const {
        const auto end = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            end - m_Start).count();
    }

    [[nodiscard]] uint32_t micros() const {
        const auto end = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::microseconds>(
            end - m_Start).count();
    }

    ~Timer() {
        if (!m_PrintOnDestruction) {
            return;
        }

        const auto us = this->micros();
        std::cout
            << m_Name << ": "
            << static_cast<double>(us) * 1e-3 << " ms / "
            << us << " us\n";
    }

private:
    std::string m_Name;
    bool m_PrintOnDestruction;
    std::chrono::time_point<std::chrono::high_resolution_clock> m_Start;
};