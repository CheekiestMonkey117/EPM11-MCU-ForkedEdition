// fpga.h - RP2350 driver for the busv2 FPGA bus.
//
// The RP2350 is the bus master. It sends 32-bit reads and writes to the FPGA
// over 16 data pins, m_clk and ms_io (see fpga.c for the message layout).
//
// Every function returns FPGA_OK (0) or one of the negative FPGA_ERR_ codes.

#ifndef FPGA_H
#define FPGA_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Results
// ---------------------------------------------------------------------------

#define FPGA_OK                  0
#define FPGA_ERR_ACK_TIMEOUT    -1  // the FPGA did not ack the handshake (busy, in reset, or not there)
#define FPGA_ERR_READY_TIMEOUT  -2  // read: the FPGA did not have the data ready in time
#define FPGA_ERR_CRC            -3  // a CRC failed (see the status word for which one)
#define FPGA_ERR_PINS           -5  // fpga_init: pins out of range or overlapping
                                    // (-4 is unused: it was an error response, which busv2 cannot send)

// ---------------------------------------------------------------------------
// Default pins: GP0-GP15 = ms_data, GP22 = m_clk, GP21 = ms_io
// ---------------------------------------------------------------------------

#define FPGA_DEFAULT_DATA_BASE  0
#define FPGA_DEFAULT_CLK_PIN    22
#define FPGA_DEFAULT_IO_PIN     21

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

// Set up the bus pins. data_base is the GPIO of data bit 0 (16 pins from there).
// Called automatically with the default pins on first use.
int fpga_init(uint32_t data_base, uint32_t clk_pin, uint32_t io_pin);

// ---------------------------------------------------------------------------
// Single messages
// ---------------------------------------------------------------------------

// Write one 32-bit value. *status = the FPGA's status word (0xAAAA = all CRCs passed).
int fpga_write32(uint32_t addr, uint32_t data, uint16_t *status);

// Read one 32-bit value. *status = the FPGA's status word (low byte 0xAA = address CRCs passed).
int fpga_read32(uint32_t addr, uint32_t *data, uint16_t *status);

// Debug: one read with no checks. words[0..4] = data hi, CRC, data lo, CRC,
// status, as received. Returns FPGA_OK, or a timeout error.
int fpga_read_raw(uint32_t addr, uint16_t *words);

// Debug: one write with no status check. *status = the status word as received.
// Returns FPGA_OK, or a timeout error.
int fpga_write_raw(uint32_t addr, uint32_t data, uint16_t *status);

// ---------------------------------------------------------------------------
// Batches: n messages back to back, with no Python in between.
//
// tries:  attempts per message. A message that fails with a CRC error or a
//         timeout is sent again, up to `tries` times in all (1 = no retries).
// failed: NULL  -> stop at the first message that still fails. Returns its
//                  error; *done = how many messages went through before it.
//         array -> n bytes, zeroed by the caller. A message that still fails is
//                  marked with its error code as a positive number, failed[i] =
//                  -FPGA_ERR_... (1 = no ack, 2 = no read_ready, 3 = CRC), and
//                  the batch carries on. Returns the last error (FPGA_OK if none
//                  failed); *done = n.
// ---------------------------------------------------------------------------

// n writes: data[i] -> addr[i].
int fpga_write_many(const uint32_t *addr, const uint32_t *data, uint32_t n,
                    uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done);

// n reads: addr[i] -> data[i].
int fpga_read_many(const uint32_t *addr, uint32_t *data, uint32_t n,
                   uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done);

// n mixed messages: rw[i] = 1 writes wdata[i] -> addr[i], rw[i] = 0 reads addr[i] -> rdata[i].
int fpga_trans(const uint32_t *addr, const uint32_t *wdata, const uint8_t *rw, uint32_t *rdata,
               uint32_t n, uint32_t tries, uint8_t *failed, uint16_t *status, uint32_t *done);

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

// CPU cycles taken by the last message (or the last batch, first message start to last message end).
uint32_t fpga_last_cycles(void);

// The bus CRC (CRC-16/CCITT-FALSE) of one 16-bit word.
uint16_t fpga_crc16(uint16_t word);

#endif // FPGA_H
