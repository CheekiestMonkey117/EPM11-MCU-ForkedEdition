#ifndef NAT_CLOCKS_H
#define NAT_CLOCKS_H

#include "pico.h"

#define clk_sys 0

static inline uint32_t clock_get_hz(int c) {
    (void)c;
    return fpga_nat_hz;
}

#endif
