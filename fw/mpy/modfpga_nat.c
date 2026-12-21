// modfpga_nat.c - the `fpga` module as a native .mpy (no firmware rebuild needed).
//
// Same Python API as fpga/modfpga.c:
//   fpga.init(data_base=0, clk_pin=22, io_pin=21)
//   fpga.write(data, addr, emode=1, tries=1)
//   fpga.read(addr, emode=1, tries=1)
//   fpga.trans(addr, r_data, w_data, rd_wr, emode=1, tries=1)
//   (emode 2 returns an error list: see fpga/modfpga.c)
//   fpga.raw_read(addr)        debug: the 5 received words, no checks
//   fpga.raw_write(data, addr) debug: one write, returns the received status word
//   fpga.status(), fpga.cycles(), fpga.crc16(word)
//
// Differences from the firmware version, all because native modules only get
// the dynruntime API:
//   - the CPU clock comes from machine.freq() (fpga_nat_hz, read by the
//     clock_get_hz() stub in include/), not from the SDK clock driver
//   - batch error messages are built by hand, as mp_raise_msg_varg is missing

#include "py/dynruntime.h"
#include "py/objtuple.h"
#include "fpga.h"

uint32_t fpga_nat_hz;           // CPU clock in Hz, used by the clock_get_hz() stub
uint16_t nat_last_status;       // status word of the last message (not static: no static data in a .mpy)

// Ask machine.freq() for the CPU clock.
static void refresh_cpu_hz(void) {
    mp_obj_t machine = mp_import_name(MP_QSTR_machine, mp_const_none, MP_OBJ_NEW_SMALL_INT(0));
    mp_obj_t freq = mp_load_attr(machine, MP_QSTR_freq);
    fpga_nat_hz = mp_obj_get_int_truncated(mp_call_function_n_kw(freq, 0, 0, NULL));
}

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

// Copy `text` to *pos, stopping at `end`.
static void append_text(char **pos, const char *end, const char *text) {
    while (*text && *pos < end) {
        *(*pos)++ = *text++;
    }
}

// `value` in decimal, written into number[11]; returns where the digits start.
static const char *decimal(char *number, uint32_t value) {
    char *digits = number + 11;
    *--digits = '\0';
    do {
        *--digits = (char)('0' + value % 10);
        value /= 10;
    } while (value);
    return digits;
}

// Batches: raise OSError("<op>: message <index> failed [after <tries> tries] (<reason>)").
static MP_NORETURN void raise_batch_error(const char *op, uint32_t index, int result, uint32_t tries) {
    char number[11];
    char message[80];
    char *pos = message;
    const char *end = message + sizeof(message);
    append_text(&pos, end, op);
    append_text(&pos, end, ": message ");
    append_text(&pos, end, decimal(number, index));
    append_text(&pos, end, " failed");
    if (tries > 1) {
        append_text(&pos, end, " after ");
        append_text(&pos, end, decimal(number, tries));
        append_text(&pos, end, " tries");
    }
    append_text(&pos, end, " (");
    append_text(&pos, end, error_name(result));
    append_text(&pos, end, ")");

    mp_obj_t arg = mp_obj_new_str(message, (size_t)(pos - message));
    nlr_raise(mp_call_function_n_kw(mp_load_global(MP_QSTR_OSError), 1, 0, &arg));
}

// ---------------------------------------------------------------------------
// Argument helpers
// ---------------------------------------------------------------------------

// The firmware's big-int layout (rp2: MPZ with 16-bit digits), read directly.
typedef struct {
    mp_obj_base_t base;
    size_t neg : 1;
    size_t fixed_dig : 1;
    size_t alloc : (8 * sizeof(size_t) - 2);
    size_t len;
    const uint16_t *dig;
} nat_mpz_int_t;

const mp_obj_type_t *nat_type_int;      // set on import (not static: no static data in a .mpy)

// A data or address value as 32 bits. Anything outside 0..0xFFFFFFFF raises
// ValueError (it is never cut down to fit). `name` is used in the message.
static uint32_t get_u32(mp_obj_t obj, const char *name) {
    if (mp_obj_is_small_int(obj)) {
        const mp_int_t v = MP_OBJ_SMALL_INT_VALUE(obj);
        if (v >= 0) {
            return (uint32_t)v;
        }
    } else if (mp_obj_is_obj(obj) && ((mp_obj_base_t *)MP_OBJ_TO_PTR(obj))->type == nat_type_int) {
        const nat_mpz_int_t *z = MP_OBJ_TO_PTR(obj);
        if (!z->neg && z->len <= 2) {
            uint32_t v = (z->len > 0) ? z->dig[0] : 0;
            if (z->len > 1) {
                v |= (uint32_t)z->dig[1] << 16;
            }
            return v;
        }
    } else {
        const mp_int_t v = mp_obj_get_int(obj);         // TypeError if it is not an int
        if (v >= 0) {
            return (uint32_t)v;
        }
    }
    char message[40];
    char *pos = message;
    const char *end = message + sizeof(message);
    append_text(&pos, end, name);
    append_text(&pos, end, " must be 0 to 0xFFFFFFFF");
    mp_obj_t arg = mp_obj_new_str(message, (size_t)(pos - message));
    nlr_raise(mp_call_function_n_kw(mp_load_global(MP_QSTR_ValueError), 1, 0, &arg));
    __builtin_unreachable();
}

// A Python list/tuple of ints, or an array('I'), read one 32-bit value at a time.
typedef struct {
    mp_obj_t *items;        // list or tuple
    const uint32_t *buf;    // array('I')
    size_t len;
    const char *name;       // for error messages
} word_source_t;

// Returns false if `obj` is not a list, tuple or array (e.g. a plain int).
static bool word_source_open(mp_obj_t obj, word_source_t *src, const char *name) {
    src->items = NULL;
    src->buf = NULL;
    src->name = name;
    if (mp_obj_is_small_int(obj)) {
        return false;
    }
    const mp_obj_type_t *type = mp_obj_get_type(obj);
    if (type == &mp_type_list || type == &mp_type_tuple) {
        mp_obj_get_array(obj, &src->len, &src->items);
        return true;
    }
    mp_buffer_info_t info;
    if (mp_get_buffer(obj, &info, MP_BUFFER_READ)) {
        if (mp_binary_get_size('@', info.typecode, NULL) != 4) {
            mp_raise_ValueError("array must hold 32-bit values, e.g. array('I')");
        }
        src->buf = info.buf;
        src->len = info.len / 4;
        return true;
    }
    return false;
}

static uint32_t word_source_get(const word_source_t *src, size_t i) {
    return src->buf ? src->buf[i] : get_u32(src->items[i], src->name);
}

// The first `count` values of a list/array, copied into a new C array (free with m_free).
static uint32_t *copy_words(const word_source_t *src, size_t count) {
    uint32_t *words = m_malloc(count * sizeof(uint32_t));
    for (size_t i = 0; i < count; i++) {
        words[i] = word_source_get(src, i);
    }
    return words;
}

// copy_words for trans(): obj must be a list/array with at least `count` values.
static uint32_t *copy_at_least(mp_obj_t obj, size_t count, const char *name, const char *too_short_message) {
    word_source_t src;
    if (!word_source_open(obj, &src, name)) {
        mp_raise_TypeError("trans: addr and w_data must be lists or arrays");
    }
    if (src.len < count) {
        mp_raise_ValueError(too_short_message);
    }
    return copy_words(&src, count);
}

// trans()'s rd_wr: a list/tuple of 0/1, a str or bytes like "1101", or an array of 0/1.
// Returns one byte per message (1 = write, 0 = read), freed with m_free.
static uint8_t *copy_directions(mp_obj_t obj, size_t *count) {
    uint8_t *dirs;
    const mp_obj_type_t *type = mp_obj_get_type(obj);
    if (type == &mp_type_list || type == &mp_type_tuple) {
        mp_obj_t *items;
        mp_obj_get_array(obj, count, &items);
        dirs = m_malloc(*count ? *count : 1);
        for (size_t i = 0; i < *count; i++) {
            mp_int_t x = mp_obj_get_int(items[i]);
            dirs[i] = (x == 1) ? 1 : (x == 0) ? 0 : 2;
        }
    } else {
        mp_buffer_info_t info;
        if (!mp_get_buffer(obj, &info, MP_BUFFER_READ)) {
            mp_raise_TypeError("rd_wr must be a list, str, bytes or array");
        }
        size_t size = mp_binary_get_size('@', info.typecode, NULL);
        if (size != 1 && size != 4) {
            mp_raise_ValueError("rd_wr array must hold 8- or 32-bit values");
        }
        *count = info.len / size;
        dirs = m_malloc(*count ? *count : 1);
        for (size_t i = 0; i < *count; i++) {
            uint32_t x = (size == 1) ? ((const uint8_t *)info.buf)[i] : ((const uint32_t *)info.buf)[i];
            dirs[i] = (x == 1 || x == '1') ? 1 : (x == 0 || x == '0') ? 0 : 2;
        }
    }
    for (size_t i = 0; i < *count; i++) {
        if (dirs[i] > 1) {
            m_free(dirs);
            mp_raise_ValueError("rd_wr values must be 0 (read) or 1 (write)");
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
    refresh_cpu_hz();
    raise_on_error(fpga_init(data_base, clk_pin, io_pin));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(mod_fpga_init_obj, 0, 3, mod_fpga_init);

// ---------------------------------------------------------------------------
// Error options: emode and tries (see fpga/modfpga.c)
// ---------------------------------------------------------------------------

#define EMODE_HALT          1
#define EMODE_CONTINUE      2
#define SMALL_BATCH         64

typedef struct {
    uint32_t emode;
    uint32_t tries;
} error_options_t;

static error_options_t parse_error_options(size_t n_args, const mp_obj_t *args, size_t n_fixed, mp_map_t *kw_args) {
    if (n_args > n_fixed + 2) {
        mp_raise_TypeError("too many arguments");
    }
    mp_int_t emode = n_args > n_fixed ? mp_obj_get_int(args[n_fixed]) : EMODE_HALT;
    mp_int_t tries = n_args > n_fixed + 1 ? mp_obj_get_int(args[n_fixed + 1]) : 1;
    for (size_t i = 0; i < kw_args->alloc; i++) {
        if (!mp_map_slot_is_filled(kw_args, i)) {
            continue;
        }
        const mp_obj_t key = kw_args->table[i].key;
        if (key == MP_OBJ_NEW_QSTR(MP_QSTR_emode)) {
            if (n_args > n_fixed) {
                mp_raise_TypeError("emode given twice");
            }
            emode = mp_obj_get_int(kw_args->table[i].value);
        } else if (key == MP_OBJ_NEW_QSTR(MP_QSTR_tries)) {
            if (n_args > n_fixed + 1) {
                mp_raise_TypeError("tries given twice");
            }
            tries = mp_obj_get_int(kw_args->table[i].value);
        } else {
            mp_raise_TypeError("unknown keyword (the keywords are emode and tries)");
        }
    }
    if (emode != EMODE_HALT && emode != EMODE_CONTINUE) {
        mp_raise_ValueError("emode must be 1 (halt) or 2 (continue)");
    }
    if (tries < 1) {
        mp_raise_ValueError("tries must be 1 or more");
    }
    error_options_t options = { (uint32_t)emode, (uint32_t)tries };
    return options;
}

// Zero n bytes. (Kept as a plain loop: a .mpy has no memset to call.)
static void __attribute__((optimize("no-tree-loop-distribute-patterns"))) zero_bytes(uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; i++) {
        p[i] = 0;
    }
}

static uint8_t *failed_flags(const error_options_t *options, size_t n, uint8_t *small) {
    if (options->emode != EMODE_CONTINUE) {
        return NULL;
    }
    uint8_t *flags = (n <= SMALL_BATCH) ? small : m_malloc(n);
    zero_bytes(flags, n);
    return flags;
}

static void free_failed_flags(uint8_t *flags, const uint8_t *small) {
    if (flags && flags != small) {
        m_free(flags);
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

// ---------------------------------------------------------------------------
// fpga.write(data, addr, emode=1, tries=1)
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_write(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 2, kw_args);
    const mp_obj_t data_obj = args[0], addr_obj = args[1];
    uint16_t status;
    uint32_t done;
    word_source_t data_src, addr_src;
    const bool data_is_list = word_source_open(data_obj, &data_src, "data");
    const bool addr_is_list = word_source_open(addr_obj, &addr_src, "addr");

    if (!data_is_list && !addr_is_list) {
        uint32_t addr = get_u32(addr_obj, "addr");
        uint32_t data = get_u32(data_obj, "data");
        if (options.emode == EMODE_HALT && options.tries == 1) {
            int result = fpga_write32(addr, data, &status);
            nat_last_status = status;
            raise_on_error(result);
            return mp_const_none;
        }
        uint8_t failed = 0;
        int result = fpga_write_many(&addr, &data, 1, options.tries,
            options.emode == EMODE_CONTINUE ? &failed : NULL, &status, &done);
        nat_last_status = status;
        if (options.emode == EMODE_HALT) {
            raise_on_error(result);
            return mp_const_none;
        }
        return make_elist(&failed, 1);
    }
    if (!data_is_list || !addr_is_list) {
        mp_raise_TypeError("data and addr must both be ints, or both lists/arrays");
    }
    if (data_src.len != addr_src.len) {
        mp_raise_ValueError("data and addr must be the same length");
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
    m_free(data);
    m_free(addr);
    nat_last_status = status;

    if (options.emode == EMODE_HALT) {
        if (result != FPGA_OK) {
            raise_batch_error("write", done, result, options.tries);
        }
        return mp_const_none;
    }
    mp_obj_t elist = make_elist(failed, n);
    free_failed_flags(failed, small);
    return elist;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_write_obj, 2, mod_fpga_write);

// ---------------------------------------------------------------------------
// fpga.read(addr, emode=1, tries=1)
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_read(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 1, kw_args);
    const mp_obj_t addr_obj = args[0];
    uint16_t status;
    uint32_t done;
    word_source_t addr_src;

    if (!word_source_open(addr_obj, &addr_src, "addr")) {
        uint32_t addr = get_u32(addr_obj, "addr");
        uint32_t value;
        if (options.emode == EMODE_HALT && options.tries == 1) {
            int result = fpga_read32(addr, &value, &status);
            nat_last_status = status;
            raise_on_error(result);
            return mp_obj_new_int_from_uint(value);
        }
        uint8_t failed = 0;
        int result = fpga_read_many(&addr, &value, 1, options.tries,
            options.emode == EMODE_CONTINUE ? &failed : NULL, &status, &done);
        nat_last_status = status;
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
    uint32_t *values = m_malloc(n * sizeof(uint32_t));
    uint8_t small[SMALL_BATCH];
    uint8_t *failed = failed_flags(&options, n, small);
    int result = fpga_read_many(addr, values, n, options.tries, failed, &status, &done);
    nat_last_status = status;
    m_free(addr);
    if (options.emode == EMODE_HALT && result != FPGA_OK) {
        m_free(values);
        raise_batch_error("read", done, result, options.tries);
    }

    mp_obj_list_t *list = MP_OBJ_TO_PTR(mp_obj_new_list(n, NULL));
    for (size_t i = 0; i < n; i++) {
        list->items[i] = (failed && failed[i]) ? mp_const_none : mp_obj_new_int_from_uint(values[i]);
    }
    m_free(values);
    if (options.emode == EMODE_HALT) {
        return MP_OBJ_FROM_PTR(list);
    }
    mp_obj_t pair[2] = { MP_OBJ_FROM_PTR(list), make_elist(failed, n) };
    free_failed_flags(failed, small);
    return mp_obj_new_tuple(2, pair);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_read_obj, 1, mod_fpga_read);

// ---------------------------------------------------------------------------
// fpga.trans(addr, r_data, w_data, rd_wr, emode=1, tries=1)
// Message i uses addr[i]; a write sends w_data[i], a read stores into r_data[i].
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_trans(size_t n_args, const mp_obj_t *args, mp_map_t *kw_args) {
    const error_options_t options = parse_error_options(n_args, args, 4, kw_args);
    size_t count, write_count = 0;
    uint8_t *dirs = copy_directions(args[3], &count);
    for (size_t i = 0; i < count; i++) {
        write_count += dirs[i];
    }
    if (count == 0) {
        m_free(dirs);
        return options.emode == EMODE_CONTINUE ? mp_const_empty_tuple : mp_const_none;
    }

    // Where read results go: a list, or an array('I')
    mp_obj_t *r_items = NULL;
    uint32_t *r_buf = NULL;
    if (write_count < count) {
        size_t r_len;
        mp_buffer_info_t info;
        if (mp_obj_get_type(args[1]) == &mp_type_list) {
            mp_obj_get_array(args[1], &r_len, &r_items);
        } else if (mp_get_buffer(args[1], &info, MP_BUFFER_WRITE) && mp_binary_get_size('@', info.typecode, NULL) == 4) {
            r_buf = info.buf;
            r_len = info.len / 4;
        } else {
            mp_raise_TypeError("r_data must be a list or array('I')");
        }
        if (r_len < count) {
            mp_raise_ValueError("r_data is shorter than rd_wr");
        }
    }

    uint32_t *addr = copy_at_least(args[0], count, "addr", "addr is shorter than rd_wr");
    uint32_t *wdata = write_count ? copy_at_least(args[2], count, "w_data", "w_data is shorter than rd_wr") : NULL;
    uint32_t *rdata = m_malloc(count * sizeof(uint32_t));
    uint8_t small[SMALL_BATCH];
    uint8_t *failed = failed_flags(&options, count, small);
    uint16_t status;
    uint32_t done;
    int result = fpga_trans(addr, wdata, dirs, rdata, count, options.tries, failed, &status, &done);
    nat_last_status = status;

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

    m_free(rdata);
    m_free(addr);
    if (wdata) {
        m_free(wdata);
    }
    bool failed_on_write = (result != FPGA_OK && done < count) ? dirs[done] : false;
    m_free(dirs);

    if (options.emode == EMODE_HALT) {
        if (result != FPGA_OK) {
            raise_batch_error(failed_on_write ? "trans (write)" : "trans (read)", done, result, options.tries);
        }
        return mp_const_none;
    }
    mp_obj_t elist = make_elist(failed, count);
    free_failed_flags(failed, small);
    return elist;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(mod_fpga_trans_obj, 4, mod_fpga_trans);

// ---------------------------------------------------------------------------
// fpga.status(), fpga.cycles(), fpga.crc16(word)
// ---------------------------------------------------------------------------

static mp_obj_t mod_fpga_status(void) {
    return MP_OBJ_NEW_SMALL_INT(nat_last_status);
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
        nat_last_status = 0;
        raise_on_error(result);
    }
    nat_last_status = words[4];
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
    nat_last_status = status;
    if (result != FPGA_OK) {
        raise_on_error(result);
    }
    return MP_OBJ_NEW_SMALL_INT(status);
}
static MP_DEFINE_CONST_FUN_OBJ_2(mod_fpga_raw_write_obj, mod_fpga_raw_write);

// ---------------------------------------------------------------------------
// Module entry point (runs on import)
// ---------------------------------------------------------------------------

mp_obj_t mpy_init(mp_obj_fun_bc_t *self, size_t n_args, size_t n_kw, mp_obj_t *args) {
    MP_DYNRUNTIME_INIT_ENTRY

    nat_type_int = mp_obj_get_type(MP_OBJ_NEW_SMALL_INT(0));

    refresh_cpu_hz();

    mp_store_global(MP_QSTR_init, MP_OBJ_FROM_PTR(&mod_fpga_init_obj));
    mp_store_global(MP_QSTR_write, MP_OBJ_FROM_PTR(&mod_fpga_write_obj));
    mp_store_global(MP_QSTR_read, MP_OBJ_FROM_PTR(&mod_fpga_read_obj));
    mp_store_global(MP_QSTR_trans, MP_OBJ_FROM_PTR(&mod_fpga_trans_obj));
    mp_store_global(MP_QSTR_status, MP_OBJ_FROM_PTR(&mod_fpga_status_obj));
    mp_store_global(MP_QSTR_cycles, MP_OBJ_FROM_PTR(&mod_fpga_cycles_obj));
    mp_store_global(MP_QSTR_crc16, MP_OBJ_FROM_PTR(&mod_fpga_crc16_obj));
    mp_store_global(MP_QSTR_raw_read, MP_OBJ_FROM_PTR(&mod_fpga_raw_read_obj));
    mp_store_global(MP_QSTR_raw_write, MP_OBJ_FROM_PTR(&mod_fpga_raw_write_obj));

    MP_DYNRUNTIME_INIT_EXIT
}
