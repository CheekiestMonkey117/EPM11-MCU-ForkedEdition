#ifndef NAT_PICO_H
#define NAT_PICO_H

#include <stdint.h>
#include <stdbool.h>

#define __noinline                 __attribute__((noinline))
#define __not_in_flash_func(f)     f

typedef volatile uint32_t io_rw_32;
typedef const volatile uint32_t io_ro_32;

#define NAT_REG(a) (*(volatile uint32_t *)(a))

#define NAT_IO_BANK0   0x40028000u
#define NAT_PADS_BANK0 0x40038000u

#define NAT_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004u)

extern uint32_t fpga_nat_hz;

#endif
