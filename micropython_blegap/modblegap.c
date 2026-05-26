/**
 * modblegap.c – MicroPython C extension module: blegap
 *
 * Exposes:
 *   blegap.set_rand_addr(addr_bytes)
 *       Set NimBLE random static address via ble_hs_id_set_rnd().
 *       addr_bytes: 6-byte bytes/bytearray, MSB-first (sniffer/air order).
 *
 *   blegap.gap_advertise(interval_us, adv_data)
 *       Start non-connectable undirected advertising via ble_gap_adv_start()
 *       with own_addr_type=BLE_OWN_ADDR_RANDOM (1), bypassing MicroPython's
 *       gap_advertise() which may not honour the random address type.
 *
 *   blegap.gap_advertise_stop()
 *       Stop advertising via ble_gap_adv_stop().
 *
 * Call sequence in Python:
 *   ble.active(True)
 *   ble.config(addr_mode=0x01)
 *   ble.active(False)
 *   ble.active(True)
 *   blegap.set_rand_addr(rnd_addr)
 *   blegap.gap_advertise(20_000, bytes(adv_data))
 *   time.sleep_ms(100)
 *   blegap.gap_advertise_stop()
 *   ble.active(False)
 */

#include <string.h>
#include <stdint.h>

#include "py/runtime.h"
#include "py/obj.h"
#include "py/mperrno.h"

/* --------------------------------------------------------------------------
 * Forward declarations – avoids pulling in NimBLE headers that require
 * sdkconfig-generated MYNEWT_VAL macros unavailable in user-module context.
 * Struct layout must match nimble/host/include/host/ble_gap.h exactly.
 * ------------------------------------------------------------------------ */
extern int ble_hs_id_set_rnd(const uint8_t *rnd_addr);
extern int ble_gap_adv_set_data(const uint8_t *data, int data_len);
extern int ble_gap_adv_stop(void);

/* ble_addr_t – matches nimble/include/nimble/ble.h */
typedef struct {
    uint8_t type;
    uint8_t val[6];
} blegap_addr_t;

/* ble_gap_adv_params – matches nimble/host/include/host/ble_gap.h */
struct blegap_adv_params {
    uint8_t  conn_mode;
    uint8_t  disc_mode;
    uint16_t itvl_min;
    uint16_t itvl_max;
    uint8_t  channel_map;
    uint8_t  filter_policy;
    uint8_t  high_duty_cycle;
};

extern int ble_gap_adv_start(uint8_t own_addr_type,
                              const blegap_addr_t *direct_addr,
                              int32_t duration_ms,
                              const struct blegap_adv_params *params,
                              void *cb,
                              void *cb_arg);

#define BLEGAP_OWN_ADDR_RANDOM    1   /* BLE_OWN_ADDR_RANDOM */
#define BLEGAP_CONN_MODE_NON      0   /* BLE_GAP_CONN_MODE_NON */
#define BLEGAP_DISC_MODE_NON      0   /* BLE_GAP_DISC_MODE_NON */

/* --------------------------------------------------------------------------
 * blegap.set_rand_addr(addr_bytes)
 * ------------------------------------------------------------------------ */
static mp_obj_t blegap_set_rand_addr(mp_obj_t addr_obj) {
    mp_buffer_info_t bufinfo;
    mp_get_buffer_raise(addr_obj, &bufinfo, MP_BUFFER_READ);

    if (bufinfo.len != 6) {
        mp_raise_ValueError(MP_ERROR_TEXT("addr must be exactly 6 bytes"));
    }

    /* NimBLE stores addresses little-endian (LSB first); reverse the
       MSB-first bytes the Python caller provides. */
    uint8_t addr_le[6];
    const uint8_t *src = (const uint8_t *)bufinfo.buf;
    for (int i = 0; i < 6; i++) {
        addr_le[i] = src[5 - i];
    }

    int rc = ble_hs_id_set_rnd(addr_le);
    if (rc != 0) {
        mp_raise_OSError(rc);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(blegap_set_rand_addr_obj, blegap_set_rand_addr);

/* --------------------------------------------------------------------------
 * blegap.gap_advertise(interval_us, adv_data)
 * Calls ble_gap_adv_start with own_addr_type=BLE_OWN_ADDR_RANDOM.
 * ------------------------------------------------------------------------ */
static mp_obj_t blegap_gap_advertise(mp_obj_t interval_us_obj, mp_obj_t adv_data_obj) {
    mp_int_t interval_us = mp_obj_get_int(interval_us_obj);

    mp_buffer_info_t bufinfo;
    mp_get_buffer_raise(adv_data_obj, &bufinfo, MP_BUFFER_READ);

    /* Set raw advertising data */
    int rc = ble_gap_adv_set_data((const uint8_t *)bufinfo.buf, (int)bufinfo.len);
    if (rc != 0) {
        mp_raise_OSError(rc);
    }

    /* Convert interval µs → 0.625 ms units; enforce 20 ms minimum */
    uint16_t itvl = (uint16_t)(interval_us / 625);
    if (itvl < 0x0020) {
        itvl = 0x0020;
    }

    struct blegap_adv_params params;
    memset(&params, 0, sizeof(params));
    params.conn_mode   = BLEGAP_CONN_MODE_NON;
    params.disc_mode   = BLEGAP_DISC_MODE_NON;
    params.itvl_min    = itvl;
    params.itvl_max    = itvl;
    params.channel_map = 0x07;  /* advertise on all 3 channels */

    /* INT32_MAX = advertise indefinitely until stopped */
    rc = ble_gap_adv_start(BLEGAP_OWN_ADDR_RANDOM, NULL, INT32_MAX, &params, NULL, NULL);
    if (rc != 0) {
        mp_raise_OSError(rc);
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_2(blegap_gap_advertise_obj, blegap_gap_advertise);

/* --------------------------------------------------------------------------
 * blegap.gap_advertise_stop()
 * ------------------------------------------------------------------------ */
static mp_obj_t blegap_gap_advertise_stop(void) {
    ble_gap_adv_stop();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(blegap_gap_advertise_stop_obj, blegap_gap_advertise_stop);

/* --------------------------------------------------------------------------
 * Module definition
 * ------------------------------------------------------------------------ */
static const mp_rom_map_elem_t blegap_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),           MP_ROM_QSTR(MP_QSTR_blegap) },
    { MP_ROM_QSTR(MP_QSTR_set_rand_addr),      MP_ROM_PTR(&blegap_set_rand_addr_obj) },
    { MP_ROM_QSTR(MP_QSTR_gap_advertise),      MP_ROM_PTR(&blegap_gap_advertise_obj) },
    { MP_ROM_QSTR(MP_QSTR_gap_advertise_stop), MP_ROM_PTR(&blegap_gap_advertise_stop_obj) },
};
static MP_DEFINE_CONST_DICT(blegap_module_globals, blegap_module_globals_table);

const mp_obj_module_t blegap_module = {
    .base    = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&blegap_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_blegap, blegap_module);

