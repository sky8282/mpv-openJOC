#pragma once
#include <complex>
#include <cstdint>
#include <span>

namespace ac4ims::detail {
using Complex = std::complex<double>;

struct Book {
    const std::int16_t (*edges)[2];
    int bias;
};
}  // namespace ac4ims::detail
