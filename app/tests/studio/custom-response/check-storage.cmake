# Copyright (c) 2026 The ZMK Contributors
# SPDX-License-Identifier: MIT

execute_process(COMMAND "${NM}" -S "${ELF}" OUTPUT_VARIABLE symbols COMMAND_ERROR_IS_FATAL ANY)

# Both small types share one buffer. Only the oversized type needs a private one.
set(prefix "zmk_rpc_custom_subsystem_response_buffer_")
if(symbols MATCHES "[bB] ${prefix}(first|second)" OR NOT symbols MATCHES "[bB] ${prefix}large")
  message(FATAL_ERROR "Unexpected private Studio response storage in ${ELF}")
endif()
