#pragma once

#include <cstdint>
#include <cstddef>

namespace crc {
    void init();

    uint32_t calculate(const void* data, size_t len_bytes, uint32_t ncrc_initial = 0);

    uint32_t calculate_mpeg2(const void* data, size_t len_bytes);
}