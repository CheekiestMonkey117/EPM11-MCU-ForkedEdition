// modfpga.c - the `fpga` MicroPython module (built into the firmware).
//
// Python API:
//   fpga.init(data_base=0, clk_pin=22, io_pin=21)
//   fpga.write(data, addr, emode=1, tries=1)
//       two ints (one write), or two equal-length lists/tuples/array('I')s
//   fpga.read(addr, emode=1, tries=1)
//       an int returns an int; a list/tuple/array('I') returns a list
//   fpga.trans(addr, r_data, w_data, rd_wr, emode=1, tries=1)
//       mixed batch: rd_wr[i] 1 = write w_data[i], 0 = read into r_data[i]
//   fpga.status()                          status word of the last message
//   fpga.cycles()                          CPU cycles of the last message or batch
//   fpga.crc16(word)                       the bus CRC of a 16-bit word
//   fpga.raw_read(addr)                    debug: one read, no checks; returns the 5
//                                          received words (data hi, CRC, data lo, CRC, status)
//   fpga.raw_write(data, addr)             debug: one write, no status check; returns
//                                          the received status word
//
// Errors (emode, tries):
//   tries   attempts per message: one that fails with a CRC error or a timeout
//           is sent again, up to `tries` times in all (1 = no retries)
//   emode 1 (halt, the default): the first message that still fails stops the
//           call and raises OSError. The messages before it went through.
//           Returns as usual: None for write, the value(s) for read.
//   emode 2 (continue): a message that still fails is noted and the rest are
//           still sent. Nothing is raised; the call returns an error list
//           `elist` with two numbers per failed message, its index and its
//           error code: (i1, e1, i2, e2, ...), or () if none failed.
//           Codes: 1 = timeout, no ack; 2 = timeout, no read_ready; 3 = CRC.
//               elist = fpga.write(data, addr, 2, 3)
//               values, elist = fpga.read(addr, 2, 3)   failed reads are None
//               elist = fpga.trans(addr, r_data, w_data, rd_wr, 2, 3)
//           An empty elist is a constant, so the no-error case allocates nothing.
//
// The bus itself is in fpga.c. This file only converts Python arguments and
// raises Python exceptions.

#include <string.h>
#include "py/runtime.h"
#include "py/mperrno.h"
#include "py/objlist.h"
#include "py/objtuple.h"
#include "py/binary.h"
#include "py/objint.h"
#include "fpga.h"

static uint16_t last_status;

// ---------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------

// Single messages: raise a plain OSError (or ValueError for bad pins).
static void raise_on_error(int result) {
    if (result == FPGA_ERR_ACK_TIMEOUT || result == FPGA_ERR_READY_TIMEOUT) {
        mp_raise_OSError(MP_ETIMEDOUT);
    }
    if (result == FPGA_ERR_PINS) {
        mp_raise_ValueError(MP_ERROR_TEXT("bad pins"));
    }
    if (result != FPGA_OK) {
        mp_raise_OSError(MP_EIO);
    }
}

static const char *error_name(int result) {
    switch (result) {
        case FPGA_ERR_ACK_TIMEOUT:
            return "no ack";
        case FPGA_ERR_READY_TIMEOUT:
            return "no read_ready";
        default:
            return "CRC/status error";
    }
}

// ---------------------------------------------------------------------------
// Argument helpers
// ---------------------------------------------------------------------------

// A data or address value as 32 bits. Anything outside 0..0xFFFFFFFF raises
// ValueError (it is never cut down to fit). `name` is used in the message.
static uint32_t get_u32(mp_obj_t obj, const char *name) {
    if (mp_obj_is_small_int(obj)) {
        const mp_int_t v = MP_OBJ_SMALL_INT_VALUE(obj);
        if (v >= 0) {
            return (uint32_t)v;
        }
    #if MICROPY_LONGINT_IMPL == MICROPY_LONGINT_IMPL_MPZ && MPZ_DIG_SIZE == 16
    } else if (mp_obj_is_exact_type(obj, &mp_type_int)) {
        // 0x40000000 and up: a big int of 16-bit digits. It fits if it is
        // positive and has at most two digits.
        const mpz_t *z = &((const mp_obj_int_t *)MP_OBJ_TO_PTR(obj))->mpz;
        if (!z->neg && z->len <= 2) {
            uint32_t v = (z->len > 0) ? z->dig[0] : 0;
            if (z->len > 1) {
                v |= (uint32_t)z->dig[1] << 16;
            }
            return v;
        }
    #endif
    } else {
        const mp_int_t v = mp_obj_get_int(obj);         // TypeError if it is not an int
        if (v >= 0) {
            return (uint32_t)v;
        }
    }
    mp_raise_msg_varg(&mp_type_ValueError, MP_ERROR_TEXT("%s must be 0 to 0xFFFFFFFF"), name);
}

// A Python list/tuple of ints, or an array('I'), read one 32-bit value at a time.
typedef struct {
    mp_obj_t *items;        // list or tuple
    const uint32_t *buf;    // array('I')
    size_t len;
    const char *name;       // for error messages
} word_source_t;

static void word_source_open(mp_obj_t obj, word_source_t *src) {
    src->items = NULL;
    src->buf = NULL;
    if (mp_obj_is_type(obj, &mp_type_list) || mp_obj_is_type(obj, &mp_type_tuple)) {
        mp_obj_get_array(obj, &src->len, &src->items);
        return;
    }
    mp_buffer_info_t info;
    if (mp_get_buffer(obj, &info, MP_BUFFER_READ)) {
        if (mp_binary_get_size('@', info.typecode, NULL) != 4) {
            mp_raise_ValueError(MP_ERROR_TEXT("array must hold 32-bit values, e.g. array('I')"));
        }
        src->buf = info.buf;
        src->len = info.len / 4;
        return;
    }
    mp_raise_TypeError(MP_ERROR_TEXT("expected an int, list, tuple or array('I')"));
}

static uint32_t word_source_get(const word_source_t *src, size_t i) {
    return src->buf ? src->buf[i] : get_u32(src->items[i], src->name);
}

// Open a list/tuple/array('I') argument; an int is refused here (callers handle ints first).
static void open_list(mp_obj_t obj, word_source_t *src, const char *name) {
    if (mp_obj_is_int(obj)) {
        mp_raise_msg_varg(&mp_type_TypeError, MP_ERROR_TEXT("%s must be a list, tuple or array('I') here"), name);
    }
    word_source_open(obj, src);
    src->name = name;
}

// The first `count` values of a list/array, copied into a new C array (free with m_del).
static uint32_t *copy_words(const word_source_t *src, size_t count) {
    uint32_t *words = m_new(uint32_t, count);
    for (size_t i = 0; i < count; i++) {
        words[i] = word_source_get(src, i);
    }
    return words;
}

// copy_words for trans(): the list must hold at least `count` values.
static uint32_t *copy_at_least(mp_obj_t obj, size_t count, const char *name) {
    word_source_t src;
    open_list(obj, &src, name);
    if (src.len < count) {
        mp_raise_msg_varg(&mp_type_ValueError, MP_ERROR_TEXT("%s has %u values, rd_wr has %u"),
            name, (unsigned)src.len, (unsigned)count);
    }
    return copy_words(&src, count);
}

// trans()'s rd_wr: a list/tuple of 0/1, a str or bytes like "1101", or an array of 0/1.
// Returns one byte per message (1 = write, 0 = read), freed with m_del.
static uint8_t *copy_directions(mp_obj_t obj, size_t *count) {
    uint8_t *dirs;
    if (mp_obj_is_type(obj, &mp_type_list) || mp_obj_is_type(obj, &mp_type_tuple)) {
        mp_obj_t *items;
        mp_obj_get_array(obj, count, &items);
        dirs = m_new(uint8_t, *count ? *count : 1);
        for (size_t i = 0; i < *count; i++) {
            mp_int_t x = mp_obj_get_int(items[i]);
            dirs[i] = (x == 1) ? 1 : (x == 0) ? 0 : 2;
        }
    } else {
        mp_buffer_info_t info;
        if (!mp_get_buffer(obj, &info, MP_BUFFER_READ)) {
            mp_raise_TypeError(MP_ERROR_TEXT("rd_wr must be a list, str, bytes or array"));
        }
        size_t size = mp_binary_get_size('@', info.typecode, NULL);
        if (size != 1 && size != 4) {
            mp_raise_ValueError(MP_ERROR_TEXT("rd_wr array must hold 8- or 32-bit values"));
        }
        *count = info.len / size;
        dirs = m_new(uint8_t, *count ? *count : 1);
        for (size_t i = 0; i < *count; i++) {
            uint32_t x = (size == 1) ? ((const uint8_t *)info.buf)[i] : ((const uint32_t *)info.buf)[i];
            dirs[i] = (x == 1 || x == '1') ? 1 : (x == 0 || x == '0') ? 0 : 2;
        }
    }
    for (size_t i = 0; i < *count; i++) {
        if (dirs[i] > 1) {
            m_del(uint8_t, dirs, *count ? *count : 1);
            mp_raise_ValueError(MP_ERROR_TEXT("rd_wr values must be 0 (read) or 1 (write)"));
        }
    }
    return dirs;
}

// ---------------------------------------------------------------------------
// fpga.init(data_base=0, clk_pin=22, io_pin=21)
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_init(size_t n_args, const mp_obj_t *args) {
    uint32_t data_base = n_args > 0 ? mp_obj_get_int(args[0]) : FPGA_DEFAULT_DATA_BASE;
    uint32_t clk_pin = n_args > 1 ? mp_obj_get_int(args[1]) : FPGA_DEFAULT_CLK_PIN;
    uint32_t io_pin = n_args > 2 ? mp_obj_get_int(args[2]) : FPGA_DEFAULT_IO_PIN;
    raise_on_error(fpga_init(data_base, clk_pin, io_pin));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_fpga_init_obj, 0, 3, mod_fpga_init);

// ---------------------------------------------------------------------------
// Error options: emode and tries
// ---------------------------------------------------------------------------

#define EMODE_HALT          1       // stop at the first message that still fails, and raise
#define EMODE_CONTINUE      2       // note it, send the rest, return the error list
#define SMALL_BATCH         64      // up to this many messages, the failure flags live on the C stack

typedef struct {
    uint32_t emode;
    uint32_t tries;
} error_options_t;

// emode and tries come after the n_fixed arguments, by position or by keyword.
static error_options_t parse_error_options(size_t n_args, const mp_obj_t *args, size_t n_fixed, mp_map_t *kw_args) {
    if (n_args > n_fixed + 2) {
        mp_raise_TypeError(MP_ERROR_TEXT("too many arguments"));
    }
    mp_int_t emode = n_args > n_fixed ? mp_obj_get_int(args[n_fixed]) : EMODE_HALT;
    mp_int_t tries = n_args > n_fixed + 1 ? mp_obj_get_int(args[n_fixed + 1]) : 1;
    if (kw_args->used) {
        size_t matched = 0;
        mp_map_elem_t *elem = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_emode), MP_MAP_LOOKUP);
        if (elem) {
            if (n_args > n_fixed) {
                mp_raise_TypeError(MP_ERROR_TEXT("emode given twice"));
            }
            emode = mp_obj_get_int(elem->value);
            matched++;
        }
        elem = mp_map_lookup(kw_args, MP_OBJ_NEW_QSTR(MP_QSTR_tries), MP_MAP_LOOKUP);
        if (elem) {
            if (n_args > n_fixed + 1) {
                mp_raise_TypeError(MP_ERROR_TEXT("tries given twice"));
            }
            tries = mp_obj_get_int(elem->value);
            matched++;
        }
        if (matched != kw_args->used) {
            mp_raise_TypeError(MP_ERROR_TEXT("unknown keyword (the keywords are emode and tries)"));
        }
    }
    if (emode != EMODE_HALT && emode != EMODE_CONTINUE) {
        mp_raise_ValueError(MP_ERROR_TEXT("emode must be 1 (halt) or 2 (continue)"));
    }
    if (tries < 1) {
        mp_raise_ValueError(MP_ERROR_TEXT("tries must be 1 or more"));
    }
    error_options_t options = { (uint32_t)emode, (uint32_t)tries };
    return options;
}

// The failure flags for emode 2: on the C stack for small batches, else on the heap.
static uint8_t *failed_flags(const error_options_t *options, size_t n, uint8_t *small) {
    if (options->emode != EMODE_CONTINUE) {
        return NULL;
    }
    uint8_t *flags = (n <= SMALL_BATCH) ? small : m_new(uint8_t, n);
    memset(flags, 0, n);
    return flags;
}

static void free_failed_flags(uint8_t *flags, size_t n, const uint8_t *small) {
    if (flags && flags != small) {
        m_del(uint8_t, flags, n);
    }
}

// emode 2's error list: two numbers per failed message, its index and its error
// code: (i1, e1, i2, e2, ...). Codes: 1 = no ack, 2 = no read_ready, 3 = CRC.
// No failures gives the empty tuple, which is a constant (no allocation).
static mp_obj_t make_elist(const uint8_t *failed, size_t n) {
    size_t count = 0;
    for (size_t i = 0; i < n; i++) {
        count += (failed[i] != 0);
    }
    if (count == 0) {
        return mp_const_empty_tuple;
    }
    mp_obj_tuple_t *elist = MP_OBJ_TO_PTR(mp_obj_new_tuple(2 * count, NULL));
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
        if (failed[i]) {
            elist->items[k++] = MP_OBJ_NEW_SMALL_INT(i);
            elist->items[k++] = MP_OBJ_NEW_SMALL_INT(failed[i]);
        }
    }
    return MP_OBJ_FROM_PTR(elist);
}

// emode 1, several messages: say which one failed (and after how many tries).
static MP_NORETURN void raise_batch_failure(const char *op, uint32_t index, int result, uint32_t tries) {
    if (tries > 1) {
        mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s: message %u failed after %u tries (%s)"),
            op, (unsigned)index, (unsigned)tries, error_name(result));
    }
    mp_raise_msg_varg(&mp_type_OSError, MP_ERROR_TEXT("%s: message %u failed (%s)"),
        op, (unsigned)index, error_name(result));
}

// ---------------------------------------------------------------------------
// fpga.write(data, addr, emode=1, tries=1)
// Two ints: one write. Two lists/arrays: every pair is sent, data[i] -> addr[i],
// so the lists must be the same length (pass only what you want sent).
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_write(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 2, kw_args);
    const mp_obj_t data_obj = args[0], addr_obj = args[1];
    uint16_t status;
    uint32_t done;

    if (mp_obj_is_int(data_obj) && mp_obj_is_int(addr_obj)) {
        uint32_t addr = get_u32(addr_obj, "addr");
        uint32_t data = get_u32(data_obj, "data");

        if (options.emode == EMODE_HALT && options.tries == 1) {
            // The plain single write: the fastest path, as before.
            int result = fpga_write32(addr, data, &status);
            last_status = status;
            raise_on_error(result);
            return mp_const_none;
        }
        // Retries or emode 2: a batch of one, so retries keep the gap the FPGA needs.
        uint8_t failed = 0;
        int result = fpga_write_many(&addr, &data, 1, options.tries,
            options.emode == EMODE_CONTINUE ? &failed : NULL, &status, &done);
        last_status = status;
        if (options.emode == EMODE_HALT) {
            raise_on_error(result);
            return mp_const_none;
        }
        return make_elist(&failed, 1);
    }

    word_source_t data_src, addr_src;
    open_list(data_obj, &data_src, "data");
    open_list(addr_obj, &addr_src, "addr");
    if (data_src.len != addr_src.len) {
        mp_raise_msg_varg(&mp_type_ValueError, MP_ERROR_TEXT("data has %u values, addr has %u"),
            (unsigned)data_src.len, (unsigned)addr_src.len);
    }
    const size_t n = addr_src.len;
    if (n == 0) {
        return options.emode == EMODE_CONTINUE ? mp_const_empty_tuple : mp_const_none;
    }

    uint32_t *data = copy_words(&data_src, n);
    uint32_t *addr = copy_words(&addr_src, n);
    uint8_t small[SMALL_BATCH];
    uint8_t *failed = failed_flags(&options, n, small);
    int result = fpga_write_many(addr, data, n, options.tries, failed, &status, &done);
    m_del(uint32_t, data, n);
    m_del(uint32_t, addr, n);
    last_status = status;

    if (options.emode == EMODE_HALT) {
        if (result != FPGA_OK) {
            raise_batch_failure("write", done, result, options.tries);
        }
        return mp_const_none;
    }
    mp_obj_t elist = make_elist(failed, n);
    free_failed_flags(failed, n, small);
    return elist;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_write_obj, 2, mod_fpga_write);

// ---------------------------------------------------------------------------
// fpga.read(addr, emode=1, tries=1)
// An int: one read, returns an int. A list/array: one read per address, returns a list.
// emode 2 returns (value(s), elist); a read that failed reads back as None.
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_read(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 1, kw_args);
    const mp_obj_t addr_obj = args[0];
    uint16_t status;
    uint32_t done;

    if (mp_obj_is_int(addr_obj)) {
        uint32_t addr = get_u32(addr_obj, "addr");
        uint32_t value;

        if (options.emode == EMODE_HALT && options.tries == 1) {
            // The plain single read: the fastest path, as before.
            int result = fpga_read32(addr, &value, &status);
            last_status = status;
            raise_on_error(result);
            return mp_obj_new_int_from_uint(value);
        }
        uint8_t failed = 0;
        int result = fpga_read_many(&addr, &value, 1, options.tries,
            options.emode == EMODE_CONTINUE ? &failed : NULL, &status, &done);
        last_status = status;
        if (options.emode == EMODE_HALT) {
            raise_on_error(result);
            return mp_obj_new_int_from_uint(value);
        }
        mp_obj_t pair[2] = {
            failed ? mp_const_none : mp_obj_new_int_from_uint(value),
            make_elist(&failed, 1),
        };
        return mp_obj_new_tuple(2, pair);
    }

    word_source_t addr_src;
    open_list(addr_obj, &addr_src, "addr");
    const size_t n = addr_src.len;
    if (n == 0) {
        mp_obj_t empty = mp_obj_new_list(0, NULL);
        if (options.emode == EMODE_HALT) {
            return empty;
        }
        mp_obj_t pair[2] = { empty, mp_const_empty_tuple };
        return mp_obj_new_tuple(2, pair);
    }

    uint32_t *addr = copy_words(&addr_src, n);
    uint32_t *values = m_new(uint32_t, n);
    uint8_t small[SMALL_BATCH];
    uint8_t *failed = failed_flags(&options, n, small);
    int result = fpga_read_many(addr, values, n, options.tries, failed, &status, &done);
    last_status = status;
    m_del(uint32_t, addr, n);
    if (options.emode == EMODE_HALT && result != FPGA_OK) {
        m_del(uint32_t, values, n);
        raise_batch_failure("read", done, result, options.tries);
    }

    mp_obj_list_t *list = MP_OBJ_TO_PTR(mp_obj_new_list(n, NULL));
    for (size_t i = 0; i < n; i++) {
        list->items[i] = (failed && failed[i]) ? mp_const_none : mp_obj_new_int_from_uint(values[i]);
    }
    m_del(uint32_t, values, n);
    if (options.emode == EMODE_HALT) {
        return MP_OBJ_FROM_PTR(list);
    }
    mp_obj_t pair[2] = { MP_OBJ_FROM_PTR(list), make_elist(failed, n) };
    free_failed_flags(failed, n, small);
    return mp_obj_new_tuple(2, pair);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_read_obj, 1, mod_fpga_read);

// ---------------------------------------------------------------------------
// fpga.trans(addr, r_data, w_data, rd_wr, emode=1, tries=1)
// Message i uses addr[i]; a write sends w_data[i], a read stores into r_data[i].
// emode 2 returns elist; a read that failed is stored as None in an r_data
// list (an r_data array keeps its old value there).
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_trans(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 4, kw_args);
    size_t count, write_count = 0;
    uint8_t *dirs = copy_directions(args[3], &count);
    for (size_t i = 0; i < count; i++) {
        write_count += dirs[i];
    }
    if (count == 0) {
        m_del(uint8_t, dirs, 1);
        return options.emode == EMODE_CONTINUE ? mp_const_empty_tuple : mp_const_none;
    }

    // Where read results go: a list, or an array('I')
    mp_obj_t *r_items = NULL;
    uint32_t *r_buf = NULL;
    if (write_count < count) {
        size_t r_len;
        if (mp_obj_is_type(args[1], &mp_type_list)) {
            mp_obj_get_array(args[1], &r_len, &r_items);
        } else {
            mp_buffer_info_t info;
            if (!mp_get_buffer(args[1], &info, MP_BUFFER_WRITE) || mp_binary_get_size('@', info.typecode, NULL) != 4) {
                mp_raise_TypeError(MP_ERROR_TEXT("r_data must be a list or array('I')"));
            }
            r_buf = info.buf;
            r_len = info.len / 4;
        }
        if (r_len < count) {
            mp_raise_ValueError(MP_ERROR_TEXT("r_data is shorter than rd_wr"));
        }
    }

    uint32_t *addr = copy_at_least(args[0], count, "addr");
    uint32_t *wdata = write_count ? copy_at_least(args[2], count, "w_data") : NULL;
    uint32_t *rdata = m_new(uint32_t, count);
    uint8_t small[SMALL_BATCH];
    uint8_t *failed = failed_flags(&options, count, small);
    uint16_t status;
    uint32_t done;
    int result = fpga_trans(addr, wdata, dirs, rdata, count, options.tries, failed, &status, &done);
    last_status = status;

    // Hand back the reads that completed (emode 1: those before the failure)
    for (size_t i = 0; i < done; i++) {
        if (!dirs[i]) {
            const bool bad = failed && failed[i];
            if (r_items) {
                r_items[i] = bad ? mp_const_none : mp_obj_new_int_from_uint(rdata[i]);
            } else if (!bad) {
                r_buf[i] = rdata[i];
            }
        }
    }

    m_del(uint32_t, rdata, count);
    m_del(uint32_t, addr, count);
    if (wdata) {
        m_del(uint32_t, wdata, count);
    }
    bool failed_on_write = (result != FPGA_OK && done < count) ? dirs[done] : false;
    m_del(uint8_t, dirs, count);

    if (options.emode == EMODE_HALT) {
        if (result != FPGA_OK) {
            raise_batch_failure(failed_on_write ? "trans (write)" : "trans (read)", done, result, options.tries);
        }
        return mp_const_none;
    }
    mp_obj_t elist = make_elist(failed, count);
    free_failed_flags(failed, count, small);
    return elist;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_trans_obj, 4, mod_fpga_trans);

// ---------------------------------------------------------------------------
// fpga.status(), fpga.cycles(), fpga.crc16(word)
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_status(void) {
    return MP_OBJ_NEW_SMALL_INT(last_status);
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_fpga_status_obj, mod_fpga_status);

static mp_obj_t mod_fpga_cycles(void) {
    return mp_obj_new_int_from_uint(fpga_last_cycles());
}
static MP_DEFINE_CONST_FUN_OBJ_0(mod_fpga_cycles_obj, mod_fpga_cycles);

static mp_obj_t mod_fpga_crc16(mp_obj_t word) {
    return MP_OBJ_NEW_SMALL_INT(fpga_crc16((uint16_t)mp_obj_get_int(word)));
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_fpga_crc16_obj, mod_fpga_crc16);

// fpga.raw_read(addr): debug. One read with no CRC or status checks; returns a
// tuple of the 5 words as received: (data hi, CRC, data lo, CRC, status).
static mp_obj_t mod_fpga_raw_read(mp_obj_t addr_obj) {
    uint16_t words[5];
    int result = fpga_read_raw(get_u32(addr_obj, "addr"), words);
    if (result != FPGA_OK) {
        last_status = 0;
        raise_on_error(result);
    }
    last_status = words[4];
    mp_obj_t items[5];
    for (int i = 0; i < 5; i++) {
        items[i] = MP_OBJ_NEW_SMALL_INT(words[i]);
    }
    return mp_obj_new_tuple(5, items);
}
static MP_DEFINE_CONST_FUN_OBJ_1(mod_fpga_raw_read_obj, mod_fpga_raw_read);

// fpga.raw_write(data, addr): debug. One write with no status check; returns
// the status word as received (0xAAAA = all four CRCs passed).
static mp_obj_t mod_fpga_raw_write(mp_obj_t data_obj, mp_obj_t addr_obj) {
    uint16_t status;
    int result = fpga_write_raw(get_u32(addr_obj, "addr"), get_u32(data_obj, "data"), &status);
    last_status = status;
    if (result != FPGA_OK) {
        raise_on_error(result);
    }
    return MP_OBJ_NEW_SMALL_INT(status);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_fpga_raw_write_obj, mod_fpga_raw_write);

// ---------------------------------------------------------------------------
// Module
// ---------------------------------------------------------------------------

static const mp_rom_map_elem_t fpga_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_fpga) },
    { MP_ROM_QSTR(MP_QSTR_init), MP_ROM_PTR(&mod_fpga_init_obj) },
    { MP_ROM_QSTR(MP_QSTR_write), MP_ROM_PTR(&mod_fpga_write_obj) },
    { MP_ROM_QSTR(MP_QSTR_read), MP_ROM_PTR(&mod_fpga_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_trans), MP_ROM_PTR(&mod_fpga_trans_obj) },
    { MP_ROM_QSTR(MP_QSTR_status), MP_ROM_PTR(&mod_fpga_status_obj) },
    { MP_ROM_QSTR(MP_QSTR_cycles), MP_ROM_PTR(&mod_fpga_cycles_obj) },
    { MP_ROM_QSTR(MP_QSTR_crc16), MP_ROM_PTR(&mod_fpga_crc16_obj) },
    { MP_ROM_QSTR(MP_QSTR_raw_read), MP_ROM_PTR(&mod_fpga_raw_read_obj) },
    { MP_ROM_QSTR(MP_QSTR_raw_write), MP_ROM_PTR(&mod_fpga_raw_write_obj) },
};
static MP_DEFINE_CONST_DICT(fpga_module_globals, fpga_module_globals_table);

const mp_obj_module_t fpga_user_cmodule = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&fpga_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_fpga, fpga_user_cmodule);
