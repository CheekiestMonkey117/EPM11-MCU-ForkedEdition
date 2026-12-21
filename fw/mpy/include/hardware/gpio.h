#ifndef NAT_GPIO_H
#define NAT_GPIO_H

#include "pico.h"
#include "hardware/structs/sio.h"

#define GPIO_IN                    0
#define GPIO_SLEW_RATE_FAST        1
#define GPIO_DRIVE_STRENGTH_12MA   3

#define NAT_PAD(p)  NAT_REG(NAT_PADS_BANK0 + 4u + 4u * (p))
#define NAT_CTRL(p) NAT_REG(NAT_IO_BANK0 + 4u + 8u * (p))

static inline void gpio_init(uint32_t p) {
    sio_hw->gpio_oe_clr = 1u << p;
    sio_hw->gpio_clr = 1u << p;
    NAT_PAD(p) = (NAT_PAD(p) & ~0x80u) | 0x40u;
    NAT_CTRL(p) = 5u;
    NAT_PAD(p) &= ~0x100u;
}

static inline void gpio_set_dir(uint32_t p, int out) {
    if (out) {
        sio_hw->gpio_oe_set = 1u << p;
    } else {
        sio_hw->gpio_oe_clr = 1u << p;
    }
}

static inline void gpio_set_slew_rate(uint32_t p, int fast) {
    NAT_PAD(p) = (NAT_PAD(p) & ~1u) | (fast ? 1u : 0u);
}

static inline void gpio_set_drive_strength(uint32_t p, uint32_t d) {
    NAT_PAD(p) = (NAT_PAD(p) & ~0x30u) | (d << 4);
}

static inline void gpio_set_input_enabled(uint32_t p, bool e) {
    NAT_PAD(p) = (NAT_PAD(p) & ~0x40u) | (e ? 0x40u : 0u);
}

static inline void gpio_pull_down(uint32_t p) {
    NAT_PAD(p) = (NAT_PAD(p) & ~0x0Cu) | 0x04u;
}

static inline void gpio_disable_pulls(uint32_t p) {
    NAT_PAD(p) &= ~0x0Cu;
}

#endif
