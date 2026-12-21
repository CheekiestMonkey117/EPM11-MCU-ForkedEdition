// fpga.c - RP2350 driver for the busv2 FPGA bus (the RP2350 is the master).
//
// Pins: 16 data pins (ms_data), m_clk (driven by the RP2350) and ms_io (shared).
//
// A message is a fixed sequence of "ticks". Each tick is one edge of m_clk:
// odd ticks are rising edges, even ticks falling edges. Every 16-bit word
// is followed by its CRC.
//
//   handshake   raise m_clk, wait for the FPGA to drive ms_io high (ack), drop m_clk
//   tick 1-4    address hi, CRC, address lo, CRC        (RP2350 -> FPGA)
//               ms_io = 1 for a write, 0 for a read     (FPGA samples it at tick 3)
//
//   write:      tick 5-8   data hi, CRC, data lo, CRC   (RP2350 -> FPGA)
//               tick 9-10  RP2350 lets go of the pins, FPGA takes them
//               tick 11    status word                  (FPGA -> RP2350)
//               tick 12    end
//
//   read:       tick 5-6   RP2350 lets go of the pins, FPGA takes them
//               (wait)     FPGA drives ms_io high when the data is ready
//               tick 7-10  data hi, CRC, data lo, CRC   (FPGA -> RP2350)
//               tick 11    status word                  (FPGA -> RP2350)
//               tick 12    end
//
// Speed: bus_write() and bus_read() run from RAM with interrupts off and change
// the pins through the SIO set/clear/toggle registers, one store per change.
// Between two m_clk edges the data changes exactly one CPU cycle before the
// edge. Do not reorder or add statements inside them.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "pico.h"
#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/structs/sio.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"
#include "fpga.h"

// ---------------------------------------------------------------------------
// Settings (can be overridden with -D at build time)
// ---------------------------------------------------------------------------

#ifndef FPGA_ACK_TIMEOUT_NS
#define FPGA_ACK_TIMEOUT_NS     2500    // handshake: how long to wait for the FPGA's ack
#endif
#ifndef FPGA_READY_TIMEOUT_NS
#define FPGA_READY_TIMEOUT_NS   10000   // read: how long to wait for the FPGA's data
#endif
#ifndef FPGA_RECOVER_US
#define FPGA_RECOVER_US         5       // after a timeout, give the FPGA time to give up too
#endif
#ifndef FPGA_GAP_EXTRA_NS
#define FPGA_GAP_EXTRA_NS       0       // extra wait between the handshake and tick 1
#endif
#ifndef FPGA_BATCH_GAP_NS
#define FPGA_BATCH_GAP_NS       150     // batches: minimum idle time between two messages
#endif
#ifndef FPGA_BATCH_CHUNK
#define FPGA_BATCH_CHUNK        16      // batches: messages prepared in one go
#endif

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------

#define DATA_PIN_COUNT          16
#define GPIO_COUNT              30          // GP0..GP29

#define WORDS_PER_VALUE         4           // a 32-bit value is sent as: hi, CRC(hi), lo, CRC(lo)
#define WRITE_WORDS             (2 * WORDS_PER_VALUE)   // address + data
#define READ_REPLY_WORDS        5           // data hi, CRC, data lo, CRC, status

// Status word: one nibble per received word, A (1010) = CRC passed, 5 (0101) = failed
#define WRITE_STATUS_OK         0xAAAAu     // write: all four CRCs passed
#define READ_STATUS_OK          0x00AAu     // read: both address CRCs passed (busv2 sends 0x00 in the high byte)

#define CRC16_POLY              0x1021u     // CRC-16/CCITT-FALSE
#define CRC16_INIT              0xFFFFu

#define POLL_LOOP_CYCLES        8           // CPU cycles per pass of a wait-for-ms_io loop

// Cortex-M33 cycle counter (DWT), used to time messages and batch gaps
#define DEMCR                   (*(volatile uint32_t *)0xE000EDFCu)
#define DEMCR_TRCENA            (1u << 24)
#define DWT_CTRL                (*(volatile uint32_t *)0xE0001000u)
#define DWT_CTRL_CYCCNTENA      (1u << 0)
#define DWT_CYCCNT              (*(volatile uint32_t *)0xE0001004u)

// ---------------------------------------------------------------------------
// Driver state
// ---------------------------------------------------------------------------

// FPGA_STATE is "static" in the firmware. The .mpy build defines it empty,
// because native modules cannot hold static data.
#ifndef FPGA_STATE
#define FPGA_STATE static
#endif

typedef struct {
    bool     initialised;
    uint32_t data_shift;        // GPIO number of data bit 0
    uint32_t data_mask;         // the 16 data pins
    uint32_t clk_mask;          // m_clk
    uint32_t io_mask;           // ms_io

    uint32_t sys_hz;            // CPU clock the cycle counts below were worked out for
    uint32_t gap_cycles;        // FPGA_GAP_EXTRA_NS
    uint32_t ack_polls;         // FPGA_ACK_TIMEOUT_NS, as passes of the wait loop
    uint32_t ready_polls;       // FPGA_READY_TIMEOUT_NS, as passes of the wait loop
    uint32_t batch_gap_cycles;  // FPGA_BATCH_GAP_NS

    uint32_t last_cycles;       // length of the last message or batch
} fpga_bus_t;

FPGA_STATE fpga_bus_t bus;
FPGA_STATE uint16_t   crc_table[256];

// ---------------------------------------------------------------------------
// Pin and timing primitives. Each one is a single register access, so the
// timed code below compiles to exactly one instruction per line.
// ---------------------------------------------------------------------------

#define ALWAYS_INLINE static inline __attribute__((always_inline))

ALWAYS_INLINE void pins_high(uint32_t mask)    { sio_hw->gpio_set = mask; }
ALWAYS_INLINE void pins_low(uint32_t mask)     { sio_hw->gpio_clr = mask; }
ALWAYS_INLINE void pins_toggle(uint32_t mask)  { sio_hw->gpio_togl = mask; }
ALWAYS_INLINE void pins_drive(uint32_t mask)   { sio_hw->gpio_oe_set = mask; }   // become outputs
ALWAYS_INLINE void pins_release(uint32_t mask) { sio_hw->gpio_oe_clr = mask; }   // become inputs
ALWAYS_INLINE uint32_t pins_read(void)         { return sio_hw->gpio_in; }

// One CPU cycle of delay: a store that changes nothing (a NOP could be dropped by the core).
ALWAYS_INLINE void delay_one_cycle(void) {
    sio_hw->gpio_togl = 0;
}

// Wait for the FPGA's reply to reach gpio_in: the RP2350's input pins pass through a
// 2-flop synchroniser, so read the pins (and throw the value away) a few times first.
ALWAYS_INLINE void wait_for_input_sync(void) {
    (void)pins_read();
    (void)pins_read();
    (void)pins_read();
    (void)pins_read();
}

// Busy-wait about `cycles` CPU cycles (each pass of the loop takes 3).
ALWAYS_INLINE void delay_cycles(uint32_t cycles) {
    __asm volatile ("1: subs %0, #3\n bcs 1b\n" : "+r" (cycles) : : "cc", "memory");
}

ALWAYS_INLINE uint32_t cycle_count(void) {
    return DWT_CYCCNT;
}

// A bus word as it sits on the data pins, and back.
ALWAYS_INLINE uint32_t word_to_pins(uint16_t word) {
    return (uint32_t)word << bus.data_shift;
}

ALWAYS_INLINE uint16_t pins_to_word(uint32_t pins) {
    return (uint16_t)(pins >> bus.data_shift);
}

// ---------------------------------------------------------------------------
// CRC
// ---------------------------------------------------------------------------

static void crc_table_init(void) {
    for (uint32_t byte = 0; byte < 256; byte++) {
        uint32_t crc = byte << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000u) ? ((crc << 1) ^ CRC16_POLY) : (crc << 1);
        }
        crc_table[byte] = (uint16_t)crc;
    }
}

uint16_t fpga_crc16(uint16_t word) {
    uint16_t crc = CRC16_INIT;
    crc = (uint16_t)((crc << 8) ^ crc_table[((crc >> 8) ^ (word >> 8)) & 0xFF]);
    crc = (uint16_t)((crc << 8) ^ crc_table[((crc >> 8) ^ word) & 0xFF]);
    return crc;
}

uint32_t fpga_last_cycles(void) {
    return bus.last_cycles;
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

// Turn the nanosecond settings into cycle counts for the current CPU clock.
// Cheap when the clock has not changed, so it runs before every message.
static void update_timing(void) {
    uint32_t hz = clock_get_hz(clk_sys);
    if (hz == bus.sys_hz) {
        return;
    }
    uint32_t mhz = hz / 1000000u;
    bus.sys_hz = hz;
    bus.gap_cycles = (FPGA_GAP_EXTRA_NS * mhz + 999u) / 1000u;
    bus.ack_polls = (FPGA_ACK_TIMEOUT_NS * mhz) / 1000u / POLL_LOOP_CYCLES + 1u;
    bus.ready_polls = (FPGA_READY_TIMEOUT_NS * mhz) / 1000u / POLL_LOOP_CYCLES + 1u;
    bus.batch_gap_cycles = (FPGA_BATCH_GAP_NS * mhz + 999u) / 1000u;
}

// One bus pin: SIO-controlled, fast edges, 12 mA, input enabled, starting as an input.
static void setup_bus_pin(uint32_t pin, bool pull_down) {
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_set_slew_rate(pin, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_input_enabled(pin, true);
    if (pull_down) {
        gpio_pull_down(pin);
    } else {
        gpio_disable_pulls(pin);
    }
}

static bool pin_in_data_range(uint32_t pin, uint32_t data_base) {
    return pin >= data_base && pin < data_base + DATA_PIN_COUNT;
}

int fpga_init(uint32_t data_base, uint32_t clk_pin, uint32_t io_pin) {
    if (data_base + DATA_PIN_COUNT > GPIO_COUNT || clk_pin >= GPIO_COUNT || io_pin >= GPIO_COUNT
        || clk_pin == io_pin || pin_in_data_range(clk_pin, data_base) || pin_in_data_range(io_pin, data_base)) {
        return FPGA_ERR_PINS;
    }

    crc_table_init();

    bus.data_shift = data_base;
    bus.data_mask = 0xFFFFu << data_base;
    bus.clk_mask = 1u << clk_pin;
    bus.io_mask = 1u << io_pin;

    for (uint32_t i = 0; i < DATA_PIN_COUNT; i++) {
        setup_bus_pin(data_base + i, false);
    }
    setup_bus_pin(clk_pin, false);
    setup_bus_pin(io_pin, true);        // ms_io idles low when nobody drives it

    pins_low(bus.data_mask | bus.clk_mask | bus.io_mask);
    pins_release(bus.data_mask | bus.io_mask);
    pins_drive(bus.clk_mask);           // m_clk is always ours, idling low

    DEMCR |= DEMCR_TRCENA;              // enable the cycle counter
    DWT_CTRL |= DWT_CTRL_CYCCNTENA;

    bus.sys_hz = 0;                     // force update_timing() to recalculate
    update_timing();
    bus.initialised = true;
    return FPGA_OK;
}

// Set up with the default pins on first use, and follow any CPU clock change.
static void ensure_ready(void) {
    if (!bus.initialised) {
        fpga_init(FPGA_DEFAULT_DATA_BASE, FPGA_DEFAULT_CLK_PIN, FPGA_DEFAULT_IO_PIN);
    }
    update_timing();
}

// ---------------------------------------------------------------------------
// The timed bus routines
//
// `word` holds the bus words already shifted onto the data pins (see
// encode_value). The data pins are low when a message starts (the previous
// message leaves them low), so setting word[0]'s 1-bits puts word 0 on the bus.
// After that each new word is one toggle of the bits that differ:
// flipN = word[N] ^ word[N-1].
// ---------------------------------------------------------------------------

static int __noinline __not_in_flash_func(bus_write)(const uint32_t *word, uint32_t *status_pins, uint32_t *cycles) {
    // Everything the timed section needs goes into registers first.
    const uint32_t clk = bus.clk_mask, io = bus.io_mask, data = bus.data_mask, gap = bus.gap_cycles;
    const uint32_t first = word[0];
    const uint32_t flip1 = word[1] ^ word[0], flip2 = word[2] ^ word[1], flip3 = word[3] ^ word[2], flip4 = word[4] ^ word[3];
    const uint32_t flip5 = word[5] ^ word[4], flip6 = word[6] ^ word[5], flip7 = word[7] ^ word[6];
    uint32_t polls_left = bus.ack_polls;

    uint32_t irq = save_and_disable_interrupts();

    // Handshake. Drive ms_io low for a moment to empty it (RP2350-E9), then let go
    // and raise m_clk. ms_io's output level is set to 1 for later (1 = write).
    pins_low(io);
    pins_drive(io);
    pins_release(io);
    pins_high(io);
    uint32_t start = cycle_count();
    pins_high(clk);
    while (!(pins_read() & io)) {               // wait for the FPGA's ack
        if (!--polls_left) {
            goto timeout;
        }
    }
    pins_low(clk);

    // Ticks 1-8: address and data, each word followed by its CRC
    pins_high(first);
    pins_drive(data);
    delay_cycles(gap);
    pins_drive(io);                             // ms_io = 1: write
    pins_toggle(clk);                           // tick 1  address hi
    pins_toggle(flip1); pins_toggle(clk);       // tick 2  CRC
    pins_toggle(flip2); pins_toggle(clk);       // tick 3  address lo
    pins_toggle(flip3); pins_toggle(clk);       // tick 4  CRC
    pins_toggle(flip4); pins_toggle(clk);       // tick 5  data hi
    pins_toggle(flip5); pins_toggle(clk);       // tick 6  CRC
    pins_toggle(flip6); pins_toggle(clk);       // tick 7  data lo
    pins_toggle(flip7); pins_toggle(clk);       // tick 8  CRC

    // Ticks 9-12: hand the pins to the FPGA and read back its status word
    pins_release(data | io);
    pins_toggle(clk);                           // tick 9
    delay_one_cycle(); pins_toggle(clk);        // tick 10 FPGA takes the pins
    delay_one_cycle(); pins_toggle(clk);        // tick 11 FPGA sends the status
    wait_for_input_sync();
    uint32_t status = pins_read();
    pins_toggle(clk);                           // tick 12 end
    uint32_t end = cycle_count();

    pins_low(data | io);
    restore_interrupts(irq);
    *status_pins = status;
    *cycles = end - start;
    return FPGA_OK;

timeout:
    pins_release(data | io);
    pins_low(data | io | clk);
    restore_interrupts(irq);
    return FPGA_ERR_ACK_TIMEOUT;
}

// reply[0..4] = data hi, CRC, data lo, CRC, status (as read from the pins)
static int __noinline __not_in_flash_func(bus_read)(const uint32_t *word, uint32_t *reply, uint32_t *cycles) {
    // Everything the timed section needs goes into registers first.
    const uint32_t clk = bus.clk_mask, io = bus.io_mask, data = bus.data_mask, gap = bus.gap_cycles;
    const uint32_t first = word[0];
    const uint32_t flip1 = word[1] ^ word[0], flip2 = word[2] ^ word[1], flip3 = word[3] ^ word[2];
    uint32_t polls_left = bus.ack_polls, ready_polls_left = bus.ready_polls;
    int result;

    uint32_t irq = save_and_disable_interrupts();

    // Handshake. Drive ms_io low for a moment to empty it (RP2350-E9), then let go
    // and raise m_clk. ms_io's output level stays 0 (0 = read).
    pins_low(io);
    pins_drive(io);
    pins_release(io);
    uint32_t start = cycle_count();
    pins_high(clk);
    while (!(pins_read() & io)) {               // wait for the FPGA's ack
        if (!--polls_left) {
            result = FPGA_ERR_ACK_TIMEOUT;
            goto timeout;
        }
    }
    pins_low(clk);

    // Ticks 1-4: address, each word followed by its CRC
    pins_high(first);
    pins_drive(data);
    delay_cycles(gap);
    pins_drive(io);                             // ms_io = 0: read
    pins_toggle(clk);                           // tick 1  address hi
    pins_toggle(flip1); pins_toggle(clk);       // tick 2  CRC
    pins_toggle(flip2); pins_toggle(clk);       // tick 3  address lo
    pins_toggle(flip3); pins_toggle(clk);       // tick 4  CRC

    // Ticks 5-6: hand the pins to the FPGA, then wait until its data is ready
    pins_release(data | io);
    pins_toggle(clk);                           // tick 5  FPGA starts fetching
    delay_one_cycle(); pins_toggle(clk);        // tick 6  FPGA takes the pins
    while (!(pins_read() & io)) {               // ms_io high = data ready
        if (!--ready_polls_left) {
            result = FPGA_ERR_READY_TIMEOUT;
            goto timeout;
        }
    }

    // Ticks 7-12: receive data hi, CRC, data lo, CRC and the status word
    pins_toggle(clk); wait_for_input_sync(); reply[0] = pins_read();    // tick 7  data hi
    pins_toggle(clk); wait_for_input_sync(); reply[1] = pins_read();    // tick 8  CRC
    pins_toggle(clk); wait_for_input_sync(); reply[2] = pins_read();    // tick 9  data lo
    pins_toggle(clk); wait_for_input_sync(); reply[3] = pins_read();    // tick 10 CRC
    pins_toggle(clk); wait_for_input_sync(); reply[4] = pins_read();    // tick 11 status
    pins_toggle(clk);                                                   // tick 12 end
    uint32_t end = cycle_count();

    pins_low(data | io);
    restore_interrupts(irq);
    *cycles = end - start;
    return FPGA_OK;

timeout:
    pins_release(data | io);
    pins_low(data | io | clk);
    restore_interrupts(irq);
    return result;
}

// ---------------------------------------------------------------------------
// Packing and checking messages (not timed)
// ---------------------------------------------------------------------------

// A 32-bit value as four bus words on the data pins: hi, CRC(hi), lo, CRC(lo).
static void encode_value(uint32_t *word, uint32_t value) {
    uint16_t hi = (uint16_t)(value >> 16), lo = (uint16_t)value;
    word[0] = word_to_pins(hi);
    word[1] = word_to_pins(fpga_crc16(hi));
    word[2] = word_to_pins(lo);
    word[3] = word_to_pins(fpga_crc16(lo));
}

// Unpack a read's reply and check its CRCs and status. *value and *status
// are filled in even when the check fails.
static int decode_read(const uint32_t *reply, uint32_t *value, uint16_t *status) {
    uint16_t hi = pins_to_word(reply[0]), hi_crc = pins_to_word(reply[1]);
    uint16_t lo = pins_to_word(reply[2]), lo_crc = pins_to_word(reply[3]);
    *status = pins_to_word(reply[4]);
    *value = ((uint32_t)hi << 16) | lo;

    if (*status != READ_STATUS_OK || fpga_crc16(hi) != hi_crc || fpga_crc16(lo) != lo_crc) {
        return FPGA_ERR_CRC;
    }
    return FPGA_OK;
}

// ---------------------------------------------------------------------------
// Single messages
// ---------------------------------------------------------------------------

int fpga_write32(uint32_t addr, uint32_t data, uint16_t *status) {
    ensure_ready();
    uint32_t word[WRITE_WORDS], status_pins, cycles;
    encode_value(&word[0], addr);
    encode_value(&word[WORDS_PER_VALUE], data);

    int result = bus_write(word, &status_pins, &cycles);
    if (result != FPGA_OK) {
        *status = 0;
        busy_wait_us(FPGA_RECOVER_US);
        return result;
    }
    bus.last_cycles = cycles;
    *status = pins_to_word(status_pins);
    return (*status == WRITE_STATUS_OK) ? FPGA_OK : FPGA_ERR_CRC;
}

int fpga_read32(uint32_t addr, uint32_t *data, uint16_t *status) {
    ensure_ready();
    uint32_t word[WORDS_PER_VALUE], reply[READ_REPLY_WORDS], cycles;
    encode_value(word, addr);

    int result = bus_read(word, reply, &cycles);
    if (result != FPGA_OK) {
        *status = 0;
        *data = 0;
        busy_wait_us(FPGA_RECOVER_US);
        return result;
    }
    bus.last_cycles = cycles;
    return decode_read(reply, data, status);
}

// Debug: one read, without any checks. words[0..4] = data hi, CRC, data lo,
// CRC, status, exactly as they were on the data pins.
int fpga_read_raw(uint32_t addr, uint16_t *words) {
    ensure_ready();
    uint32_t word[WORDS_PER_VALUE], reply[READ_REPLY_WORDS], cycles;
    encode_value(word, addr);

    int result = bus_read(word, reply, &cycles);
    if (result != FPGA_OK) {
        busy_wait_us(FPGA_RECOVER_US);
        return result;
    }
    bus.last_cycles = cycles;
    for (int i = 0; i < READ_REPLY_WORDS; i++) {
        words[i] = pins_to_word(reply[i]);
    }
    return FPGA_OK;
}

// Debug: one write, without the status check. *status = the status word as
// it was on the data pins (0xAAAA = all four CRCs passed).
int fpga_write_raw(uint32_t addr, uint32_t data, uint16_t *status) {
    ensure_ready();
    uint32_t word[WRITE_WORDS], status_pins, cycles;
    encode_value(&word[0], addr);
    encode_value(&word[WORDS_PER_VALUE], data);

    int result = bus_write(word, &status_pins, &cycles);
    if (result != FPGA_OK) {
        *status = 0;
        busy_wait_us(FPGA_RECOVER_US);
        return result;
    }
    bus.last_cycles = cycles;
    *status = pins_to_word(status_pins);
    return FPGA_OK;
}

// ---------------------------------------------------------------------------
// Batches
//
// One engine for all three batch calls. It works through the messages in
// chunks of FPGA_BATCH_CHUNK:
//   1. prepare  encode every message in the chunk first, so nothing slow
//               happens between messages
//   2. send     send them back to back, at least FPGA_BATCH_GAP_NS apart
//               (busv2 needs m_clk low for a moment between messages), and
//               check each one as soon as it is back
//
// Errors (see fpga.h):
//   - a message that fails (CRC error or timeout) is sent again, up to `tries`
//     attempts in all. Retrying a write is safe: busv2 only passes a write on
//     when all four of its CRCs passed.
//   - failed == NULL: the first message that still fails ends the batch.
//     *done = the messages before it, which all went through.
//   - failed != NULL: the failure is marked with its error code as a positive
//     number (failed[i] = -result) and the batch carries on. *done = n.
//
// is_write: one flag per message, or NULL to use all_writes for every message.
//
// run_batch is inlined into each of the three calls below, so the compiler
// sees the constant is_write/all_writes there: write_many and read_many lose
// the per-message "write or read?" check, which keeps the gap between
// messages as short as possible.
// ---------------------------------------------------------------------------

// Message i of a batch: write or read?
ALWAYS_INLINE bool batch_is_write(const uint8_t *is_write, bool all_writes, uint32_t i) {
    return is_write ? (is_write[i] != 0) : all_writes;
}

ALWAYS_INLINE int run_batch(const uint32_t *addr, const uint32_t *wdata, const uint8_t *is_write,
                            bool all_writes, uint32_t *rdata, uint32_t n, uint32_t tries,
                            uint8_t *failed, uint16_t *status, uint32_t *done) {
    ensure_ready();
    if (tries < 1) {
        tries = 1;
    }

    uint32_t word[FPGA_BATCH_CHUNK][WRITE_WORDS];       // bus words for each message

    uint32_t first_start = cycle_count();
    uint32_t last_end = first_start - bus.batch_gap_cycles;    // the first message need not wait
    bool     timing_started = false;
    int      batch_result = FPGA_OK;                    // the last failure, or FPGA_OK
    *status = 0;
    *done = n;

    for (uint32_t base = 0; base < n; base += FPGA_BATCH_CHUNK) {
        uint32_t count = (n - base > FPGA_BATCH_CHUNK) ? FPGA_BATCH_CHUNK : n - base;

        // 1. prepare
        for (uint32_t j = 0; j < count; j++) {
            encode_value(&word[j][0], addr[base + j]);
            if (batch_is_write(is_write, all_writes, base + j)) {
                encode_value(&word[j][WORDS_PER_VALUE], wdata[base + j]);
            }
        }

        // 2. send and check, retrying a failed message up to `tries` times
        for (uint32_t j = 0; j < count; j++) {
            const uint32_t i = base + j;
            const bool write = batch_is_write(is_write, all_writes, i);
            int result;
            uint32_t attempts = 0;
            do {
                while ((uint32_t)(cycle_count() - last_end) < bus.batch_gap_cycles) {
                }
                if (!timing_started) {
                    first_start = cycle_count();
                    timing_started = true;
                }
                uint32_t reply[READ_REPLY_WORDS], cycles;
                result = write ? bus_write(word[j], &reply[0], &cycles)
                               : bus_read(word[j], reply, &cycles);
                last_end = cycle_count();
                if (result != FPGA_OK) {                // timeout: let the FPGA give up too
                    *status = 0;
                    busy_wait_us(FPGA_RECOVER_US);
                    last_end = cycle_count();
                } else if (write) {
                    *status = pins_to_word(reply[0]);
                    result = (*status == WRITE_STATUS_OK) ? FPGA_OK : FPGA_ERR_CRC;
                } else {
                    result = decode_read(reply, &rdata[i], status);
                }
                attempts++;
            } while (result != FPGA_OK && attempts < tries);

            if (result != FPGA_OK) {
                batch_result = result;
                if (!failed) {                          // stop here
                    *done = i;
                    bus.last_cycles = last_end - first_start;
                    return result;
                }
                failed[i] = (uint8_t)(-result);         // note the error code and carry on
            }
        }
    }

    bus.last_cycles = last_end - first_start;
    return batch_result;
}

int __not_in_flash_func(fpga_write_many)(const uint32_t *addr, const uint32_t *data, uint32_t n,
                                          uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done) {
    return run_batch(addr, data, NULL, true, NULL, n, tries, failed, status, done);
}

int __not_in_flash_func(fpga_read_many)(const uint32_t *addr, uint32_t *data, uint32_t n,
                                         uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done) {
    return run_batch(addr, NULL, NULL, false, data, n, tries, failed, status, done);
}

int __not_in_flash_func(fpga_trans)(const uint32_t *addr, const uint32_t *wdata, const uint8_t *rw, uint32_t *rdata,
                                     uint32_t n, uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done) {
    return run_batch(addr, wdata, rw, false, rdata, n, tries, failed, status, done);
}
