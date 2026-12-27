# Copyright (c) 2024 The ZMK Contributors
# SPDX-License-Identifier: MIT

zephyr_linker_sources(DATA_SECTIONS ../../include/linker/zmk-rpc-subsystems.ld)
zephyr_linker_sources(SECTIONS ../../include/linker/zmk-rpc-subsystem-handlers.ld)
zephyr_linker_sources(SECTIONS ../../include/linker/zmk-rpc-subsystem-settings-reset.ld)
zephyr_linker_sources(SECTIONS ../../include/linker/zmk-rpc-event-mappers.ld)
zephyr_linker_sources(SECTIONS ../../include/linker/zmk-rpc-transport.ld)
zephyr_linker_sources(SECTIONS ../../include/linker/zmk-rpc-custom-subsystems.ld)

target_sources(app PRIVATE msg_framing.c)
target_sources(app PRIVATE rpc.c)
target_sources(app PRIVATE core.c)
target_sources(app PRIVATE behavior_subsystem.c)
target_sources(app PRIVATE core_subsystem.c)
target_sources(app PRIVATE keymap_subsystem.c)
target_sources(app PRIVATE custom_subsystem.c)
target_sources_ifdef(CONFIG_ZMK_STUDIO_TRANSPORT_UART app PRIVATE uart_rpc_transport.c)
target_sources_ifdef(CONFIG_ZMK_STUDIO_TRANSPORT_BLE app PRIVATE gatt_rpc_transport.c)
if(ZMK_TEST_CUSTOM_RESPONSES)
  set(test_dir ${CMAKE_CURRENT_SOURCE_DIR}/../../tests/studio/custom-response)
  target_sources(app PRIVATE ${test_dir}/test.c)
  add_custom_target(check_custom_response_storage ALL
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME}
            -P ${test_dir}/check-storage.cmake
    DEPENDS ${ZEPHYR_BINARY_DIR}/${KERNEL_ELF_NAME})
endif()
