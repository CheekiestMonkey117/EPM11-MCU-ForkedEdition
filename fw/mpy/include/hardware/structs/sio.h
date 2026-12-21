#ifndef NAT_SIO_H
#define NAT_SIO_H

#include "pico.h"

typedef struct {
    io_ro_32 cpuid;
    io_ro_32 gpio_in;
    io_ro_32 gpio_hi_in;
    uint32_t _pad0;
    io_rw_32 gpio_out;
    io_rw_32 gpio_hi_out;
    io_rw_32 gpio_set;
    io_rw_32 gpio_hi_set;
    io_rw_32 gpio_clr;
    io_rw_32 gpio_hi_clr;
    io_rw_32 gpio_togl;
    io_rw_32 gpio_hi_togl;
    io_rw_32 gpio_oe;
    io_rw_32 gpio_hi_oe;
    io_rw_32 gpio_oe_set;
    io_rw_32 gpio_hi_oe_set;
    io_rw_32 gpio_oe_clr;
    io_rw_32 gpio_hi_oe_clr;
} sio_hw_t;

_Static_assert(__builtin_offsetof(sio_hw_t, gpio_togl) == 0x28, "sio");
_Static_assert(__builtin_offsetof(sio_hw_t, gpio_oe_clr) == 0x40, "sio");

#define sio_hw ((sio_hw_t *)0xd0000000u)

#endif
