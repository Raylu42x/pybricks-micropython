// SPDX-License-Identifier: MIT
// Copyright (c) 2018-2021 The Pybricks Authors

#include "py/mpconfig.h"

#if PYBRICKS_PY_EXPERIMENTAL

#include "py/mphal.h"
#include "py/obj.h"
#include "py/objstr.h"
#include "py/runtime.h"
#include "py/mperrno.h"

#include <pbio/util.h>

#include <pybricks/util_mp/pb_obj_helper.h>
#include <pybricks/util_mp/pb_kwarg_helper.h>

#include <pybricks/util_pb/pb_error.h>

#include <pybricks/robotics.h>

// pybricks.experimental.hello_world
static mp_obj_t experimental_hello_world(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    PB_PARSE_ARGS_FUNCTION(n_args, pos_args, kw_args,
        // Add up to 8 arguments below, all separated by one comma.
        // You can choose from:
        //  PB_ARG_REQUIRED(name), This is a required argument.
        //  PB_ARG_DEFAULT_INT(name, value), Keyword argument with default int value.
        //  PB_ARG_DEFAULT_OBJ(name, value), Keyword argument with default MicroPython object.
        //  PB_ARG_DEFAULT_QSTR(name, value), Keyword argument with default string value, without quotes.
        //  PB_ARG_DEFAULT_FALSE(name), Keyword argument with default False value.
        //  PB_ARG_DEFAULT_TRUE(name), Keyword argument with default True value.
        //  PB_ARG_DEFAULT_NONE(name), Keyword argument with default None value.
        PB_ARG_REQUIRED(foo),
        PB_ARG_DEFAULT_NONE(bar));

    // This function can be used in the following ways:
    // from pybricks.experimental import hello_world
    // y = hello_world(5)
    // y = hello_world(foo=5)
    // y = hello_world(5, 6)
    // y = hello_world(foo=5, bar=6)

    // All input arguments are available as MicroPython objects with _in post-fixed to the name.
    // Use MicroPython functions or Pybricks helper functions to unpack them into C types:
    mp_int_t foo = pb_obj_get_int(foo_in);

    // You can check if an argument is none.
    if (bar_in == mp_const_none) {
        // Example of how to print.
        mp_printf(&mp_plat_print, "Bar was not given. Foo is: %d\n", foo);
    }

    // Example of returning an object. Here we return the square of the input argument.
    return mp_obj_new_int(foo * foo);
}
// See also experimental_globals_table below. This function object is added there to make it importable.
static MP_DEFINE_CONST_FUN_OBJ_KW(experimental_hello_world_obj, 0, experimental_hello_world);

#if PBDRV_CONFIG_BLUETOOTH_BTSTACK

#include <pbdrv/bluetooth.h>

// Converts milliseconds to Bluetooth time units of 0.625 ms, within limits.
static uint16_t ble_ms_to_units(mp_obj_t ms_in, uint16_t min_units, uint16_t max_units) {
    mp_int_t units = (mp_int_t)(mp_obj_get_float(ms_in) / 0.625f + 0.5f);
    if (units < min_units || units > max_units) {
        mp_raise_ValueError(MP_ERROR_TEXT("timing out of range"));
    }
    return units;
}

// pybricks.experimental.ble_timing
//
// Gets or sets the broadcast and observe radio timing in ms. Settings apply
// the next time broadcasting or observing starts, so call this before
// creating a BLERadio. Returns the (new) settings as a tuple.
//
//   ble_timing()                                        # read settings
//   ble_timing(broadcast_ms=20)                         # advertise every 20 ms
//   ble_timing(scan_interval_ms=30, scan_window_ms=30)  # scan all the time
static mp_obj_t experimental_ble_timing(size_t n_args, const mp_obj_t *pos_args, mp_map_t *kw_args) {
    PB_PARSE_ARGS_FUNCTION(n_args, pos_args, kw_args,
        PB_ARG_DEFAULT_NONE(broadcast_ms),
        PB_ARG_DEFAULT_NONE(scan_interval_ms),
        PB_ARG_DEFAULT_NONE(scan_window_ms));

    uint16_t adv, scan_int, scan_win;
    pbdrv_bluetooth_get_radio_timing(&adv, &scan_int, &scan_win);

    // BLE limits: advertising 20 ms to 10.24 s, scanning 2.5 ms to 10.24 s.
    if (broadcast_ms_in != mp_const_none) {
        adv = ble_ms_to_units(broadcast_ms_in, 0x20, 0x4000);
    }
    if (scan_interval_ms_in != mp_const_none) {
        scan_int = ble_ms_to_units(scan_interval_ms_in, 0x4, 0x4000);
    }
    if (scan_window_ms_in != mp_const_none) {
        scan_win = ble_ms_to_units(scan_window_ms_in, 0x4, 0x4000);
    }
    if (scan_win > scan_int) {
        mp_raise_ValueError(MP_ERROR_TEXT("scan window must not exceed scan interval"));
    }

    pbdrv_bluetooth_set_radio_timing(adv, scan_int, scan_win);

    mp_obj_t ret[] = {
        mp_obj_new_float_from_f(adv * 0.625f),
        mp_obj_new_float_from_f(scan_int * 0.625f),
        mp_obj_new_float_from_f(scan_win * 0.625f),
    };
    return mp_obj_new_tuple(MP_ARRAY_SIZE(ret), ret);
}
static MP_DEFINE_CONST_FUN_OBJ_KW(experimental_ble_timing_obj, 0, experimental_ble_timing);

#endif // PBDRV_CONFIG_BLUETOOTH_BTSTACK

static const mp_rom_map_elem_t experimental_globals_table[] = {
    { MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_experimental) },
    { MP_ROM_QSTR(MP_QSTR_hello_world), MP_ROM_PTR(&experimental_hello_world_obj) },
    #if PBDRV_CONFIG_BLUETOOTH_BTSTACK
    { MP_ROM_QSTR(MP_QSTR_ble_timing), MP_ROM_PTR(&experimental_ble_timing_obj) },
    #endif
};
static MP_DEFINE_CONST_DICT(pb_module_experimental_globals, experimental_globals_table);

const mp_obj_module_t pb_module_experimental = {
    .base = { &mp_type_module },
    .globals = (mp_obj_dict_t *)&pb_module_experimental_globals,
};

#if !MICROPY_MODULE_BUILTIN_SUBPACKAGES
MP_REGISTER_MODULE(MP_QSTR_pybricks_dot_experimental, pb_module_experimental);
#endif

#endif // PYBRICKS_PY_EXPERIMENTAL
