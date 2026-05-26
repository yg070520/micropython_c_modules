/**
 * esp32_can_module.c
 * MicroPython user module — ESP32 CAN (TWAI) driver wrapper
 *
 * Exposes the ESP-IDF TWAI driver to MicroPython as the `esp32_can` module.
 * Ported from the ESPHome esp32_can component (uses twai_*_v2 API, ESP-IDF >= 5.2).
 * Falls back to the legacy twai_* API on older ESP-IDF versions.
 *
 * Usage in MicroPython:
 *   import esp32_can
 *   can = esp32_can.ESP32CAN(tx=5, rx=4, bitrate=500, mode=esp32_can.MODE_LISTEN_ONLY)
 *   frame = can.recv(timeout_ms=5000)   # -> (id, data_bytes, is_extended, is_rtr) or None
 *   can.deinit()
 */

#include "py/obj.h"
#include "py/runtime.h"
#include "py/builtin.h"
#include "py/mperrno.h"
#include "py/mphal.h"

#include "driver/twai.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

/* -------------------------------------------------------------------------- */
/*  Stale-handle registry (see machine_can.c for rationale)                   */
/* -------------------------------------------------------------------------- */

static twai_handle_t s_esp32_can_handle = NULL;

/* -------------------------------------------------------------------------- */
/*  Error helper                                                               */
/* -------------------------------------------------------------------------- */

static NORETURN void esp32_can_raise_esp_err(esp_err_t err) {
    switch (err) {
        case ESP_ERR_INVALID_ARG:   mp_raise_OSError(MP_EINVAL);  break;
        case ESP_ERR_INVALID_STATE: mp_raise_OSError(MP_EBUSY);   break;
        case ESP_ERR_NO_MEM:        mp_raise_OSError(MP_ENOMEM);  break;
        default:                    mp_raise_OSError(MP_EIO);      break;
    }
}

/* -------------------------------------------------------------------------- */
/*  Constants                                                                  */
/* -------------------------------------------------------------------------- */

#define ESP32CAN_MODE_NORMAL      (0)
#define ESP32CAN_MODE_LISTEN_ONLY (1)
#define ESP32CAN_MODE_LOOPBACK    (2)   /* TWAI_MODE_NO_ACK + TWAI_MSG_FLAG_SELF */

/* -------------------------------------------------------------------------- */
/*  Helper: map kbps integer to TWAI timing config                             */
/* -------------------------------------------------------------------------- */

static bool get_timing_config(int kbps, twai_timing_config_t *t_config) {
    switch (kbps) {
        case 25:   { twai_timing_config_t c = TWAI_TIMING_CONFIG_25KBITS();  *t_config = c; return true; }
        case 50:   { twai_timing_config_t c = TWAI_TIMING_CONFIG_50KBITS();  *t_config = c; return true; }
        case 100:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_100KBITS(); *t_config = c; return true; }
        case 125:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_125KBITS(); *t_config = c; return true; }
        case 250:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_250KBITS(); *t_config = c; return true; }
        case 500:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_500KBITS(); *t_config = c; return true; }
        case 800:  { twai_timing_config_t c = TWAI_TIMING_CONFIG_800KBITS(); *t_config = c; return true; }
        case 1000: { twai_timing_config_t c = TWAI_TIMING_CONFIG_1MBITS();   *t_config = c; return true; }
        default:   return false;
    }
}

/* -------------------------------------------------------------------------- */
/*  Object type definition                                                     */
/* -------------------------------------------------------------------------- */

typedef struct _esp32_can_obj_t {
    mp_obj_base_t base;
    twai_handle_t twai_handle;   /* NULL when using legacy (single-instance) API */
    int rx_pin;
    int tx_pin;
    int mode;
    int bitrate_kbps;
    bool initialized;
    bool use_v2_api;             /* true when ESP-IDF >= 5.2 */
} esp32_can_obj_t;

/* -------------------------------------------------------------------------- */
/*  Constructor: ESP32CAN(tx, rx, bitrate=500, mode=MODE_NORMAL)               */
/* -------------------------------------------------------------------------- */

static mp_obj_t esp32_can_make_new(const mp_obj_type_t *type,
                                   size_t n_args, size_t n_kw,
                                   const mp_obj_t *all_args) {
    enum { ARG_tx, ARG_rx, ARG_bitrate, ARG_mode };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_tx,      MP_ARG_REQUIRED | MP_ARG_INT, {.u_int = -1}  },
        { MP_QSTR_rx,      MP_ARG_REQUIRED | MP_ARG_INT, {.u_int = -1}  },
        { MP_QSTR_bitrate, MP_ARG_KW_ONLY  | MP_ARG_INT, {.u_int = 500} },
        { MP_QSTR_mode,    MP_ARG_KW_ONLY  | MP_ARG_INT, {.u_int = ESP32CAN_MODE_NORMAL} },
    };

    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all_kw_array(n_args, n_kw, all_args,
                              MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    esp32_can_obj_t *self = mp_obj_malloc(esp32_can_obj_t, type);
    self->tx_pin       = (int)args[ARG_tx].u_int;
    self->rx_pin       = (int)args[ARG_rx].u_int;
    self->bitrate_kbps = (int)args[ARG_bitrate].u_int;
    self->mode         = (int)args[ARG_mode].u_int;
    self->initialized  = false;
    self->twai_handle  = NULL;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    self->use_v2_api = true;
#else
    self->use_v2_api = false;
#endif

    /* Validate bitrate */
    twai_timing_config_t t_config;
    if (!get_timing_config(self->bitrate_kbps, &t_config)) {
        mp_raise_ValueError(
            MP_ERROR_TEXT("invalid bitrate; supported: 25,50,100,125,250,500,800,1000 kbps"));
    }

    /* Validate pins */
    if (self->tx_pin < 0 || self->rx_pin < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("tx and rx pin numbers must be >= 0"));
    }

    /* Select TWAI operating mode */
    twai_mode_t twai_mode;
    switch (self->mode) {
        case ESP32CAN_MODE_LISTEN_ONLY: twai_mode = TWAI_MODE_LISTEN_ONLY; break;
        case ESP32CAN_MODE_LOOPBACK:    twai_mode = TWAI_MODE_NO_ACK;      break;
        default:                        twai_mode = TWAI_MODE_NORMAL;       break;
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
    if (s_esp32_can_handle != NULL) {
        twai_stop_v2(s_esp32_can_handle);
        twai_driver_uninstall_v2(s_esp32_can_handle);
        s_esp32_can_handle = NULL;
    }
    err = twai_driver_install_v2(&g_config, &t_config, &f_config, &self->twai_handle);
    if (err != ESP_OK) { esp32_can_raise_esp_err(err); }
    err = twai_start_v2(self->twai_handle);
    if (err != ESP_OK) {
        twai_driver_uninstall_v2(self->twai_handle);
        self->twai_handle = NULL;
        esp32_can_raise_esp_err(err);
    }
    s_esp32_can_handle = self->twai_handle;
#else
    err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK) { esp32_can_raise_esp_err(err); }
    err = twai_start();
    if (err != ESP_OK) { twai_driver_uninstall(); esp32_can_raise_esp_err(err); }
#endif

    self->initialized = true;
    return MP_OBJ_FROM_PTR(self);
}

/* -------------------------------------------------------------------------- */
/*  recv([timeout_ms]) -> (can_id, data, is_extended, is_rtr)  or  None       */
/*                                                                             */
/*  timeout_ms: milliseconds to wait for a frame.                             */
/*              0  = non-blocking (return None immediately if no frame)       */
/*             -1  = block indefinitely                                       */
/*  default: 1000 ms                                                           */
/* -------------------------------------------------------------------------- */

static mp_obj_t esp32_can_recv(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_timeout_ms, MP_ARG_INT, {.u_int = 1000} },
    };

    esp32_can_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (!self->initialized) {
        mp_raise_OSError(MP_EPERM);
    }

    int timeout_ms = (int)args[0].u_int;
    TickType_t timeout_ticks = (timeout_ms < 0)
                               ? portMAX_DELAY
                               : pdMS_TO_TICKS(timeout_ms);

    twai_message_t msg;
    esp_err_t err;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    err = twai_receive_v2(self->twai_handle, &msg, timeout_ticks);
#else
    err = twai_receive(&msg, timeout_ticks);
#endif

    if (err == ESP_ERR_TIMEOUT) {
        return mp_const_none;
    }
    if (err != ESP_OK) {
        mp_raise_OSError(MP_EIO);
    }

    /* Build return tuple: (can_id, data_bytes, is_extended, is_rtr) */
    bool is_extended = (msg.flags & TWAI_MSG_FLAG_EXTD) != 0;
    bool is_rtr      = (msg.flags & TWAI_MSG_FLAG_RTR)  != 0;

    uint8_t dlc = (msg.data_length_code > 8) ? 8 : msg.data_length_code;
    mp_obj_t data_bytes = mp_obj_new_bytes(is_rtr ? NULL : msg.data, is_rtr ? 0 : dlc);

    mp_obj_t tuple[4] = {
        mp_obj_new_int_from_uint(msg.identifier),
        data_bytes,
        mp_obj_new_bool(is_extended),
        mp_obj_new_bool(is_rtr),
    };
    return mp_obj_new_tuple(4, tuple);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(esp32_can_recv_obj, 1, esp32_can_recv);

/* -------------------------------------------------------------------------- */
/*  send(can_id, data, *, extended=False, rtr=False, timeout_ms=1000)         */
/*  Raises OSError(EACCES) in LISTEN_ONLY mode.                               */
/* -------------------------------------------------------------------------- */

static mp_obj_t esp32_can_send(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_can_id,     MP_ARG_REQUIRED | MP_ARG_INT,  {.u_int = 0}            },
        { MP_QSTR_data,       MP_ARG_REQUIRED | MP_ARG_OBJ,  {.u_obj = MP_OBJ_NULL}  },
        { MP_QSTR_extended,   MP_ARG_KW_ONLY  | MP_ARG_BOOL, {.u_bool = false}        },
        { MP_QSTR_rtr,        MP_ARG_KW_ONLY  | MP_ARG_BOOL, {.u_bool = false}        },
        { MP_QSTR_timeout_ms, MP_ARG_KW_ONLY  | MP_ARG_INT,  {.u_int = 1000}         },
    };

    esp32_can_obj_t *self = MP_OBJ_TO_PTR(pos_args[0]);
    mp_arg_val_t args[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, pos_args + 1, kw_args,
                     MP_ARRAY_SIZE(allowed_args), allowed_args, args);

    if (!self->initialized) {
        mp_raise_OSError(MP_EPERM);
    }
    if (self->mode == ESP32CAN_MODE_LISTEN_ONLY) {
        mp_raise_OSError(MP_EACCES); /* Cannot transmit in listen-only mode */
    }

    mp_buffer_info_t bufinfo;
    mp_get_buffer_raise(args[1].u_obj, &bufinfo, MP_BUFFER_READ);
    if (bufinfo.len > 8) {
        mp_raise_ValueError(MP_ERROR_TEXT("CAN data payload must be <= 8 bytes"));
    }

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.flags            = TWAI_MSG_FLAG_NONE;
    msg.identifier       = (uint32_t)args[0].u_int;
    msg.data_length_code = (uint8_t)bufinfo.len;

    if (args[2].u_bool) { msg.flags |= TWAI_MSG_FLAG_EXTD; }
    if (args[3].u_bool) { msg.flags |= TWAI_MSG_FLAG_RTR;  }
    /* In loopback mode the TWAI controller must self-receive the frame */
    if (self->mode == ESP32CAN_MODE_LOOPBACK) { msg.flags |= TWAI_MSG_FLAG_SELF; }

    memcpy(msg.data, bufinfo.buf, bufinfo.len);

    TickType_t timeout_ticks = pdMS_TO_TICKS((int)args[4].u_int);
    esp_err_t err;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    err = twai_transmit_v2(self->twai_handle, &msg, timeout_ticks);
#else
    err = twai_transmit(&msg, timeout_ticks);
#endif

    if (err == ESP_ERR_TIMEOUT) { mp_raise_OSError(MP_ETIMEDOUT); }
    if (err != ESP_OK) { mp_raise_OSError(MP_EIO); }

    /* In loopback mode twai_transmit only enqueues the frame; the self-
     * reception copy reaches the RX queue only after physical serialisation.
     * Poll msgs_to_tx (same technique as the official twai_self_test example)
     * so that recv() immediately after send() is guaranteed to find the frame.
     */
    if (self->mode == ESP32CAN_MODE_LOOPBACK) {
        twai_status_info_t status;
        TickType_t deadline = xTaskGetTickCount() + timeout_ticks;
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
static MP_DEFINE_CONST_FUN_OBJ_KW(esp32_can_send_obj, 3, esp32_can_send);

/* -------------------------------------------------------------------------- */
/*  deinit() — stop and uninstall the TWAI driver                             */
/* -------------------------------------------------------------------------- */

static mp_obj_t esp32_can_deinit(mp_obj_t self_in) {
    esp32_can_obj_t *self = MP_OBJ_TO_PTR(self_in);
    if (self->initialized) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
        twai_stop_v2(self->twai_handle);
        twai_driver_uninstall_v2(self->twai_handle);
        s_esp32_can_handle = NULL;
#else
        twai_stop();
        twai_driver_uninstall();
#endif
        self->initialized = false;
        self->twai_handle = NULL;
    }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(esp32_can_deinit_obj, esp32_can_deinit);

/* ---- __enter__ / __exit__ for use as a context manager ---- */

static mp_obj_t esp32_can_enter(mp_obj_t self_in) {
    return self_in;
}
static MP_DEFINE_CONST_FUN_OBJ_1(esp32_can_enter_obj, esp32_can_enter);

static mp_obj_t esp32_can_exit(size_t n_args, const mp_obj_t *args) {
    (void)n_args;
    return esp32_can_deinit(args[0]);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(esp32_can_exit_obj, 4, 4, esp32_can_exit);

/* -------------------------------------------------------------------------- */
/*  Class method/attribute table                                               */
/* -------------------------------------------------------------------------- */

static const mp_rom_map_elem_t esp32_can_locals_dict_table[] = {
    { MP_ROM_QSTR(MP_QSTR_recv),    MP_ROM_PTR(&esp32_can_recv_obj)   },
    { MP_ROM_QSTR(MP_QSTR_send),    MP_ROM_PTR(&esp32_can_send_obj)   },
    { MP_ROM_QSTR(MP_QSTR_deinit),  MP_ROM_PTR(&esp32_can_deinit_obj) },
    { MP_ROM_QSTR(MP_QSTR___enter__), MP_ROM_PTR(&esp32_can_enter_obj)  },
    { MP_ROM_QSTR(MP_QSTR___exit__),  MP_ROM_PTR(&esp32_can_exit_obj)   },
};
static MP_DEFINE_CONST_DICT(esp32_can_locals_dict, esp32_can_locals_dict_table);

/* -------------------------------------------------------------------------- */
/*  Type object                                                                */
/* -------------------------------------------------------------------------- */

MP_DEFINE_CONST_OBJ_TYPE(
    esp32_can_type,
    MP_QSTR_ESP32CAN,
    MP_TYPE_FLAG_NONE,
    make_new, esp32_can_make_new,
    locals_dict, &esp32_can_locals_dict
);

/* -------------------------------------------------------------------------- */
/*  Module globals                                                             */
/* -------------------------------------------------------------------------- */

static const mp_rom_map_elem_t esp32_can_module_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__),        MP_ROM_QSTR(MP_QSTR_esp32_can)     },
    { MP_ROM_QSTR(MP_QSTR_ESP32CAN),        MP_ROM_PTR(&esp32_can_type)         },
    /* Mode constants */
    { MP_ROM_QSTR(MP_QSTR_MODE_NORMAL),      MP_ROM_INT(ESP32CAN_MODE_NORMAL)      },
    { MP_ROM_QSTR(MP_QSTR_MODE_LISTEN_ONLY), MP_ROM_INT(ESP32CAN_MODE_LISTEN_ONLY) },
    { MP_ROM_QSTR(MP_QSTR_MODE_LOOPBACK),    MP_ROM_INT(ESP32CAN_MODE_LOOPBACK)    },
};
static MP_DEFINE_CONST_DICT(esp32_can_module_globals, esp32_can_module_globals_table);

const mp_obj_module_t esp32_can_user_module = {
    .base    = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&esp32_can_module_globals,
};

MP_REGISTER_MODULE(MP_QSTR_esp32_can, esp32_can_user_module);
