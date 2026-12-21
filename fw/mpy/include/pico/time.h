#ifndef NAT_TIME_H
#define NAT_TIME_H

#include "pico.h"

static inline void busy_wait_us(uint32_t us) {
    uint32_t t0 = NAT_DWT_CYCCNT, n = us * (fpga_nat_hz / 1000000u);
    while ((uint32_t)(NAT_DWT_CYCCNT - t0) < n) {
    }
}

#endif
