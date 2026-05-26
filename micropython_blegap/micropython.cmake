# micropython.cmake – CMake build integration for the blegap user module.
#
# Usage (from micropython/ports/esp32/):
#   idf.py -DUSER_C_MODULES=/abs/path/to/micropython_modules/blegap/micropython.cmake build

add_library(usermod_blegap INTERFACE)

target_sources(usermod_blegap INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/modblegap.c
)

target_include_directories(usermod_blegap INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
)

# ble_hs_id_set_rnd() is resolved at link time from MicroPython's bt component;
# no need to re-declare the dependency here (avoids MYNEWT_VAL header issues).

# Register with MicroPython's usermod target
target_link_libraries(usermod INTERFACE usermod_blegap)
