# micropython.cmake — Register the esp32_can user module with MicroPython's build system.
#
# Pass this file to the MicroPython build via the USER_C_MODULES variable:
#
#   cmake -DUSER_C_MODULES=/path/to/micropython_can/micropython.cmake ...
#
# or in mpconfigboard.cmake / mpconfigport.cmake:
#   include(/path/to/micropython_can/micropython.cmake)

add_library(usermod_esp32_can INTERFACE)

target_sources(usermod_esp32_can INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/esp32_can_module.c
    ${CMAKE_CURRENT_LIST_DIR}/machine_can.c
)

target_include_directories(usermod_esp32_can INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}
)

# Link the ESP-IDF TWAI driver component
target_link_libraries(usermod_esp32_can INTERFACE idf::driver)

# Attach to the MicroPython usermod target
target_link_libraries(usermod INTERFACE usermod_esp32_can)
