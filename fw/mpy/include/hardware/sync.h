#ifndef NAT_SYNC_H
#define NAT_SYNC_H

#include "pico.h"

static inline __attribute__((always_inline)) uint32_t save_and_disable_interrupts(void) {
    uint32_t s;
    __asm volatile ("mrs %0, PRIMASK\n cpsid i" : "=r" (s) : : "memory");
    return s;
}

static inline __attribute__((always_inline)) void restore_interrupts(uint32_t s) {
    __asm volatile ("msr PRIMASK, %0" : : "r" (s) : "memory");
}

#endif
