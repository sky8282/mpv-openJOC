// IMS parameter grids, 77-bin hybrid analysis and Table A room topology.
// Fixed decoder data. Preserve the original values and ordering.
#pragma once

#include "table_types.h"

namespace ac4ims::detail::tables {

inline constexpr int ends[3][19] = {
    {0, 1, 2, 3, 4, 5, 6, 8, 10, 13, 16, 19, 22, 26, 30, 35, 40, 46, 63},
    {0, 1, 3, 6, 10, 16, 19, 22, 26, 30, 35, 40, 63},
    {0, 1, 3, 6, 16, 22, 30, 63},
};

inline constexpr int counts[3] = {
    19, 13, 8,
};

inline constexpr int layouts[9][19] = {
    {2, 2, 2, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {2, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {0, 0, 0, 0, 1, 1, 1, 1},
    {3, 3, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {1, 1, 1, 1, 1, 1, 1, 1},
    {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {1, 1, 1, 1, 1, 1, 1, 1},
};

inline constexpr int source[16] = {
    0, 0, 0, 0, 0, 1, 0, 0, 1, 0,
    1, 2, 1, 2, 2, 2,
};

inline constexpr int conjugate[16] = {
    0, 1, 0, 1, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0,
};

inline constexpr int hybrid_bin[16] = {
    1, 1, 3, 3, 5, 6, 7, -7, -6, -5,
    -2, -2, 2, 2, 6, -6,
};

inline constexpr double hybrid8[7] = {
    0.00746082949812, 0.02270420949825, 0.04546865930473, 0.07266113929591, 0.09885108575264, 0.11793710567217, 0.125,
};

inline constexpr double hybrid4[7] = {
    -0.00305151927305, -0.00794862316203, 0.0, 0.04318924038756, 0.12542448210445, 0.2122780704916, 0.25,
};

inline constexpr int feedback_delays[4] = {
    25, 23, 17, 8,
};

}  // namespace ac4ims::detail::tables
