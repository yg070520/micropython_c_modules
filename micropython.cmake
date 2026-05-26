# micropython_modules/micropython.cmake
# Top-level wrapper that registers ALL user C modules in one pass.
# Pass this file to idf.py via -D USER_C_MODULES=".../micropython_modules/micropython.cmake"

# --- blegap: set BLE random address via NimBLE ble_hs_id_set_rnd() ---
include(${CMAKE_CURRENT_LIST_DIR}/micropython_blegap/micropython.cmake)

# --- micropython_can (or any other modules): uncomment and adjust path ---
include(${CMAKE_CURRENT_LIST_DIR}/micropython_can/micropython.cmake)
