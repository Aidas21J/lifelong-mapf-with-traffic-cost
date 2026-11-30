#pragma once

#include <chrono>
#include <iostream>
#include <utility>

class Timer {
public:
    explicit Timer(std::string name = "Elapsed")
        : m_Name(std::move(name)),
          m_Start(std::chrono::high_resolution_clock::now()) {
    }

    [[nodiscard]] uint32_t getMicros() const {
        const auto end = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            end - m_Start).count();
    }

    ~Timer() {
        const auto end = std::chrono::high_resolution_clock::now();
        const auto us = std::chrono::duration_cast<std::chrono::milliseconds>(
            end - m_Start).count();

        std::cout
            << m_Name << ": "
            << static_cast<double>(us) * 1e-3 << " ms / "
            << us << " us\n";
    }

private:
    std::string m_Name;
    std::chrono::time_point<std::chrono::high_resolution_clock> m_Start;
};