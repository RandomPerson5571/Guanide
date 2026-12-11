#pragma once
#include <cstdint>
namespace pros {
class Distance { public: std::uint8_t port; int rangeMm = 1000; int confidence = 63; mutable int reads = 0, confidenceReads = 0; explicit Distance(std::uint8_t p) : port(p) {}
    std::uint8_t get_port() const { return port; }
    int get() const { ++reads; return rangeMm; }
    int get_confidence() const { ++confidenceReads; return confidence; }
};
}
