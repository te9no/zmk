---
title: ZMK Studio Configuration
sidebar_label: ZMK Studio
---

The following settings affect the ZMK Studio portions of ZMK. See the [ZMK Studio feature](../features/studio.md) for more information on enabling and building with ZMK Studio enabled.

See [Configuration Overview](index.md) for instructions on how to change these settings.

## Kconfig

Definition file: [zmk/app/src/studio/Kconfig](https://github.com/zmkfirmware/zmk/blob/main/app/src/studio/Kconfig)

### Keymaps

| Config                                 | Type | Description                             | Default |
| -------------------------------------- | ---- | --------------------------------------- | ------- |
| `CONFIG_ZMK_KEYMAP_LAYER_NAME_MAX_LEN` | int  | Max allowable keymap layer display name | 20      |

### Locking

| Config                                    | Type | Description                                                                         | Default |
| ----------------------------------------- | ---- | ----------------------------------------------------------------------------------- | ------- |
| `CONFIG_ZMK_STUDIO_LOCKING`               | bool | Enable/disable locking for ZMK Studio                                               | y       |
| `CONFIG_ZMK_STUDIO_LOCK_IDLE_TIMEOUT_SEC` | int  | Seconds of inactivity in ZMK Studio before automatically locking                    | 500     |
| `CONFIG_ZMK_STUDIO_LOCK_ON_DISCONNECT`    | bool | Whether to automatically lock again whenever ZMK Studio disconnects from the device | y       |

### Transport/Protocol Details

| Config                                                             | Type | Description                                                                   | Default                             |
| ------------------------------------------------------------------ | ---- | ----------------------------------------------------------------------------- | ----------------------------------- |
| `CONFIG_ZMK_STUDIO_TRANSPORT_BLE_PREF_LATENCY`                     | int  | Lower latency to request while ZMK Studio is active to improve responsiveness | 10                                  |
| `CONFIG_ZMK_STUDIO_RPC_THREAD_STACK_SIZE`                          | int  | Stack size for the dedicated RPC thread                                       | 1800                                |
| `CONFIG_ZMK_STUDIO_RPC_RX_BUF_SIZE`                                | int  | Number of bytes available for buffering incoming messages                     | 30                                  |
| `CONFIG_ZMK_STUDIO_RPC_TX_BUF_SIZE`                                | int  | Number of bytes available for buffering outgoing messages                     | 64                                  |
| `CONFIG_ZMK_STUDIO_RPC_CUSTOM_SUBSYSTEM_REQUEST_PAYLOAD_MAX_BYTES` | int  | Max bytes for custom subsystem request payloads                               | `CONFIG_ZMK_STUDIO_RPC_RX_BUF_SIZE` |
| `CONFIG_ZMK_STUDIO_RPC_CUSTOM_SUBSYSTEM_SHARED_RESPONSE_SIZE`      | int  | Bytes shared by custom subsystem call responses                               | 0                                   |

### Sharing custom subsystem response storage

The Studio thread sends each response before processing the next request.
If several modules use `ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER`, they can
reuse one buffer. Set the size to the largest in-memory response struct you
want to share. For example, `768` lets response structs of 256, 512, and
768 bytes share 768 bytes. Larger structs keep their own storage. The
default of `0` keeps all response buffers separate.

This option does not change the wire format, notification storage, or
request size limit. Only use the response allocation macro from synchronous
call handlers. Keep notification and background work buffers independent.

Check the result of `ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER_ALLOCATE`
before filling in a response. Return `false` from the handler if it is
`NULL`. Accessing shared storage from an interrupt or another thread logs
an error and triggers an assertion when assertions are enabled. With
assertions disabled, allocation returns `NULL` and encoding returns
`false` without changing the current response. The check does not apply
to private buffers.
