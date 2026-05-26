/**
 * machine_can.c
 * Provides `machine_can_type` (i.e. `machine.CAN`) for the ESP32 MicroPython port.
 *
 * This file satisfies the linker reference to `machine_can_type` that is emitted
 * by MicroPython's built-in module table when MICROPY_PY_MACHINE_CAN is enabled.
 *
 * API (mirrors other MicroPython ports):
 *
 *   from machine import CAN
 *
 *   can = CAN(tx=5, rx=4, baudrate=500000, mode=CAN.LISTEN_ONLY)
 *   frame = can.recv(timeout=5000)   # -> (id, data, is_extended, is_rtr) or None
 *   can.send(data, id, extframe=False, rtr=False, timeout=1000)
 *   can.deinit()
 *
 *   # Context manager
 *   with CAN(tx=5, rx=4, baudrate=500000) as can:
 *       ...
 *
 * baudrate values (bps): 25000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000
 */

#include "py/obj.h"
#include "py/runtime.h"
#include "py/mperrno.h"

#include "driver/twai.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

/* -------------------------------------------------------------------------- */
/*  Stale-handle registry                                                      */
/*                                                                             */
/*  In MicroPython a Ctrl-C or runtime error can leave the TWAI driver in an  */
/*  installed-but-not-running state.  The next constructor call would then     */
/*  fail with ESP_ERR_INVALID_STATE.  We keep a module-level handle so we can */
/*  clean up before re-installing.                                             */
/* -------------------------------------------------------------------------- */

static twai_handle_t s_machine_can_handle = NULL;

/* -------------------------------------------------------------------------- */
/*  Error helper                                                               */
/* -------------------------------------------------------------------------- */

static NORETURN void machine_can_raise_esp_err(esp_err_t err) {
    switch (err) {
        case ESP_ERR_INVALID_ARG:   mp_raise_OSError(MP_EINVAL);  break;
        case ESP_ERR_INVALID_STATE: mp_raise_OSError(MP_EBUSY);   break;
        case ESP_ERR_NO_MEM:        mp_raise_OSError(MP_ENOMEM);  break;
        default:                    mp_raise_OSError(MP_EIO);      break;
    }
}

/* -------------------------------------------------------------------------- */
/*  Mode constants                                                             */
/* -------------------------------------------------------------------------- */

#define MACHINE_CAN_MODE_NORMAL      (0)
#define MACHINE_CAN_MODE_LISTEN_ONLY (1)
#define MACHINE_CAN_MODE_LOOPBACK    (2)   /* TWAI_MODE_NO_ACK */

/* -------------------------------------------------------------------------- */
/*  Helper: baudrate (bps) → TWAI timing config                               */
/* -------------------------------------------------------------------------- */

static bool machine_can_get_timing(int baudrate, twai_timing_config_t *t_config) {
    switch (baudrate) {
        case 25000:   { twai_timing_config_t c = TWAI_TIMING_CONFIG_25KBITS();  *t_config = c; return true; }
        case 50000:   { twai_timing_config_t c = TWAI_TIMING_CONFIG_50KBITS();  *t_config = c; return true; }
        case 100000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_100KBITS(); *t_config = c; return true; }
        case 125000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_125KBITS(); *t_config = c; return true; }
        case 250000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_250KBITS(); *t_config = c; return true; }
        case 500000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_500KBITS(); *t_config = c; return true; }
        case 800000:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_800KBITS(); *t_config = c; return true; }
        case 1000000: { twai_timing_config_t c = TWAI_TIMING_CONFIG_1MBITS();   *t_config = c; return true; }
        default:      return false;
    }
}

/* -------------------------------------------------------------------------- */
/*  Object                                                                     */
/* -------------------------------------------------------------------------- */

typedef struct _machine_can_obj_t {
    mp_obj_base_t base;
    twai_handle_t twai_handle;
    int tx_pin;
    int rx_pin;
    int mode;
    int baudrate;
    bool initialized;
} machine_can_obj_t;

/* -------------------------------------------------------------------------- */
/*  Constructor: CAN(tx, rx, baudrate=500000, mode=CAN.NORMAL)                */
/* -------------------------------------------------------------------------- */

static mp_obj_t machine_can_make_new(const mp_obj_type_t *type,
                                     size_t n_args, size_t n_kw,
                                     const mp_obj_t *all_args) {
    enum { ARG_tx, ARG_rx, ARG_baudrate, ARG_mode };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_tx,       MP_ARG_REQUIRED | MP_ARG_INT, {.u_int = -1}      },
        { MP_QSTR_rx,       MP_ARG_REQUIRED | MP_ARG_INT, {.u_int = -1}      },
        { MP_QSTR_baudrate, MP_ARG_KW_ONLY  | MP_ARG_INT, {.u_int = 500000}  },
        { MP_QSTR_mode,     MP_ARG_KW_ONLY  | MP_ARG_INT, {.u_int = MACHINE_CAN_MODE_NORMAL} },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args,
                              MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    machine_can_obj_t *self = mp_obj_malloc(machine_can_obj_t, type);
    self->tx_pin      = (int)args[ARG_tx].u_int;
    self->rx_pin      = (int)args[ARG_rx].u_int;
    self->baudrate    = (int)args[ARG_baudrate].u_int;
    self->mode        = (int)args[ARG_mode].u_int;
    self->initialized = false;
    self->twai_handle = NULL;

    if (self->tx_pin < 0 || self->rx_pin < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("tx and rx pin numbers must be >= 0"));
    }

    twai_timing_config_t t_config;
    if (!machine_can_get_timing(self->baudrate, &t_config)) {
        mp_raise_ValueError(
            MP_ERROR_TEXT("invalid baudrate; use: 25000,50000,100000,125000,250000,500000,800000,1000000"));
    }

    twai_mode_t twai_mode;
    switch (self->mode) {
        case MACHINE_CAN_MODE_LISTEN_ONLY: twai_mode = TWAI_MODE_LISTEN_ONLY; break;
        case MACHINE_CAN_MODE_LOOPBACK:    twai_mode = TWAI_MODE_NO_ACK;      break;
        default:                           twai_mode = TWAI_MODE_NORMAL;       break;
    }

    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)self->tx_pin,
                                    (gpio_num_t)self->rx_pin,
                                    twai_mode);
    g_config.controller_id = 0; /* Must be explicit for the v2 multi-controller API */
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    /* Auto-cleanup any stale driver left by a previously crashed session */
    if (s_machine_can_handle != NULL) {
        twai_stop_v2(s_machine_can_handle);
        twai_driver_uninstall_v2(s_machine_can_handle);
        s_machine_can_handle = NULL;
    }
    err = twai_driver_install_v2(&g_config, &t_config, &f_config, &self->twai_handle);
    if (err != ESP_OK) { machine_can_raise_esp_err(err); }
    err = twai_start_v2(self->twai_handle);
    if (err != ESP_OK) {
        twai_driver_uninstall_v2(self->twai_handle);
        self->twai_handle = NULL;
        machine_can_raise_esp_err(err);
    }
    s_machine_can_handle = self->twai_handle;
#else
    err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK) { machine_can_raise_esp_err(err); }
    err = twai_start();
    if (err != ESP_OK) { twai_driver_uninstall(); machine_can_raise_esp_err(err); }
#endif

    self->initialized = true;
    return MP_OBJ_FROM_PTR(self);
}

/* -------------------------------------------------------------------------- */
/*  recv([timeout]) -> (id, data, is_extended, is_rtr)  or  None              */
/* -------------------------------------------------------------------------- */

static mp_obj_t machine_can_recv(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_timeout, MP_ARG_INT, {.u_int = 5000} },
    };
    machine_can_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (!self->initialized) { mp_raise_OSError(MP_EPERM); }

    int timeout_ms = (int)args[0].u_int;
    TickType_t ticks = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);

    twai_message_t msg;
    esp_err_t err;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    err = twai_receive_v2(self->twai_handle, &msg, ticks);
#else
    err = twai_receive(&msg, ticks);
#endif

    if (err == ESP_ERR_TIMEOUT) { return mp_const_none; }
    if (err != ESP_OK) { mp_raise_OSError(MP_EIO); }

    bool is_ext = (msg.flags & TWAI_MSG_FLAG_EXTD) != 0;
    bool is_rtr = (msg.flags & TWAI_MSG_FLAG_RTR)  != 0;
    uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;

    mp_obj_t tuple[4] = {
        mp_obj_new_int_from_uint(msg.identifier),
        mp_obj_new_bytes(is_rtr ? NULL : msg.data, is_rtr ? 0 : dlc),
        mp_obj_new_bool(is_ext),
        mp_obj_new_bool(is_rtr),
    };
    return mp_obj_new_tuple(4, tuple);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(machine_can_recv_obj, 1, machine_can_recv);

/* -------------------------------------------------------------------------- */
/*  send(data, id, *, extframe=False, rtr=False, timeout=1000)                */
/* -------------------------------------------------------------------------- */

static mp_obj_t machine_can_send(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_data,     MP_ARG_REQUIRED | MP_ARG_OBJ,  {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_id,       MP_ARG_REQUIRED | MP_ARG_INT,  {.u_int = 0}           },
        { MP_QSTR_extframe, MP_ARG_KW_ONLY  | MP_ARG_BOOL, {.u_bool = false}       },
        { MP_QSTR_rtr,      MP_ARG_KW_ONLY  | MP_ARG_BOOL, {.u_bool = false}       },
        { MP_QSTR_timeout,  MP_ARG_KW_ONLY  | MP_ARG_INT,  {.u_int = 1000}        },
    };
    machine_can_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (!self->initialized) { mp_raise_OSError(MP_EPERM); }
    if (self->mode == MACHINE_CAN_MODE_LISTEN_ONLY) { mp_raise_OSError(MP_EACCES); }

    mp_buffer_info_t bufinfo;
    mp_get_buffer_raise(args[0].u_obj, &bufinfo, MP_BUFFER_READ);
    if (bufinfo.len > 8) { mp_raise_ValueError(MP_ERROR_TEXT("CAN data max 8 bytes")); }

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.flags            = TWAI_MSG_FLAG_NONE;
    msg.identifier       = (uint32_t)args[1].u_int;
    msg.data_length_code = (uint8_t)bufinfo.len;
    if (args[2].u_bool) { msg.flags |= TWAI_MSG_FLAG_EXTD; }
    if (args[3].u_bool) { msg.flags |= TWAI_MSG_FLAG_RTR;  }
    /* In loopback mode the TWAI controller must self-receive the frame */
    if (self->mode == MACHINE_CAN_MODE_LOOPBACK) { msg.flags |= TWAI_MSG_FLAG_SELF; }
    memcpy(msg.data, bufinfo.buf, bufinfo.len);

    TickType_t ticks = pdMS_TO_TICKS((int)args[4].u_int);
    esp_err_t err;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    err = twai_transmit_v2(self->twai_handle, &msg, ticks);
#else
    err = twai_transmit(&msg, ticks);
#endif

    if (err == ESP_ERR_TIMEOUT) { mp_raise_OSError(MP_ETIMEDOUT); }
    if (err != ESP_OK) { mp_raise_OSError(MP_EIO); }

    /* In loopback mode twai_transmit only enqueues the frame; the self-
     * reception copy is written to the RX queue only after the frame has
     * been physically serialised onto the bus.  Poll msgs_to_tx (the same
     * technique used in the official ESP-IDF twai_self_test example) so
     * that recv() called right after send() is guaranteed to find the frame.
     */
    if (self->mode == MACHINE_CAN_MODE_LOOPBACK) {
        twai_status_info_t status;
        TickType_t deadline = xTaskGetTickCount() + ticks;
        do {
            vTaskDelay(1);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
            twai_get_status_info_v2(self->twai_handle, &status);
#else
            twai_get_status_info(&status);
#endif
        } while (status.msgs_to_tx > 0 && xTaskGetTickCount() < deadline);
    }

    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_KW(machine_can_send_obj, 3, machine_can_send);

/* -------------------------------------------------------------------------- */
/*  deinit()                                                                   */
/* -------------------------------------------------------------------------- */

static mp_obj_t machine_can_deinit(mp_obj_t self_in) {
    machine_can_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (self->initialized) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
        twai_stop_v2(self->twai_handle);
        twai_driver_uninstall_v2(self->twai_handle);
        s_machine_can_handle = NULL;
#else
        twai_stop();
        twai_driver_uninstall();
#endif
        self->initialized = false;
        self->twai_handle = NULL;
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_can_deinit_obj, machine_can_deinit);

static mp_obj_t machine_can_enter(mp_obj_t self_in) { return self_in; }
static MP_DEFINE_CONST_FUN_OBJ_1(machine_can_enter_obj, machine_can_enter);

static mp_obj_t machine_can_exit(size_t n_args, const mp_obj_t *args) {
    (void)n_args;
    return machine_can_deinit(args[0]);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(machine_can_exit_obj, 4, 4, machine_can_exit);

/* -------------------------------------------------------------------------- */
/*  Class locals table                                                         */
/* -------------------------------------------------------------------------- */

static const mp_rom_map_elem_t machine_can_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_recv),      MP_ROM_PTR(&machine_can_recv_obj)   },
    { MP_ROM_QSTR(MP_QSTR_send),      MP_ROM_PTR(&machine_can_send_obj)   },
    { MP_ROM_QSTR(MP_QSTR_deinit),    MP_ROM_PTR(&machine_can_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR___enter__), MP_ROM_PTR(&machine_can_enter_obj)  },
    { MP_ROM_QSTR(MP_QSTR___exit__),  MP_ROM_PTR(&machine_can_exit_obj)   },
    /* Mode constants */
    { MP_ROM_QSTR(MP_QSTR_NORMAL),      MP_ROM_INT(MACHINE_CAN_MODE_NORMAL)      },
    { MP_ROM_QSTR(MP_QSTR_LISTEN_ONLY), MP_ROM_INT(MACHINE_CAN_MODE_LISTEN_ONLY) },
    { MP_ROM_QSTR(MP_QSTR_LOOPBACK),    MP_ROM_INT(MACHINE_CAN_MODE_LOOPBACK)    },
};
static MP_DEFINE_CONST_DICT(machine_can_locals_dict, machine_can_locals_dict_table);

/* -------------------------------------------------------------------------- */
/*  Type — symbol name must be exactly `machine_can_type`                     */
/* -------------------------------------------------------------------------- */

MP_DEFINE_CONST_OBJ_TYPE(
    machine_can_type,
    MP_QSTR_CAN,
    MP_TYPE_FLAG_NONE,
    make_new, machine_can_make_new,
    locals_dict, &machine_can_locals_dict
);
