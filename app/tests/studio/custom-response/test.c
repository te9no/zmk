/*
 * Copyright (c) 2026 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#include <string.h>
#include <zephyr/init.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <pb_encode.h>
#include <zmk/studio/custom.h>

ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER(first, zmk_custom_CallResponse)
ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER(second, zmk_custom_CallResponse)
ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER(large, zmk_custom_CallRequest)

static bool encode(const zmk_custom_CallResponse *response, uint8_t expected_index) {
    uint8_t wire[4];
    pb_ostream_t stream = pb_ostream_from_buffer(wire, sizeof(wire));
    const uint8_t expected[] = {0x12, 2, 0x08, expected_index};
    size_t size;
    return pb_get_encoded_size(&size, zmk_custom_CallResponse_fields, response) &&
           size == sizeof(expected) &&
           pb_encode(&stream, zmk_custom_CallResponse_fields, response) &&
           stream.bytes_written == size && !memcmp(wire, expected, size);
}

static struct zmk_rpc_custom_subsystem_meta meta = {.security = ZMK_STUDIO_RPC_HANDLER_UNSECURED};
ZMK_RPC_CUSTOM_SUBSYSTEM(test, &meta, test_responses)

static zmk_custom_CallResponse active = zmk_custom_CallResponse_init_zero;
static unsigned int assertions;

#ifdef CONFIG_ASSERT
/* CONFIG_ASSERT_TEST lets the guard return after an expected assertion. */
void assert_post_action(const char *file, unsigned int line) { assertions++; }
#endif

static bool rejected(void) {
    size_t size;
    pb_callback_t cb = active.payload;
    return !ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER_ALLOCATE(second, &cb) &&
           cb.funcs.encode == active.payload.funcs.encode && cb.arg == active.payload.arg &&
           !pb_get_encoded_size(&size, zmk_custom_CallResponse_fields, &active);
}

static bool worker_rejected;
static bool isr_rejected;

static void worker(struct k_work *work) { worker_rejected = rejected(); }
static K_WORK_DEFINE(attempt, worker);

static void interrupt(const void *arg) { isr_rejected = k_is_in_isr() && rejected(); }

static bool test_responses(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    zmk_custom_CallResponse b = zmk_custom_CallResponse_init_zero;
    zmk_custom_CallResponse c = zmk_custom_CallResponse_init_zero;
    zmk_custom_CallResponse *first =
        ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER_ALLOCATE(first, &active.payload);
    if (!first) {
        return false;
    }
    first->subsystem_index = 1;
    struct k_work_sync sync;
    k_work_submit(&attempt);
    k_work_flush(&attempt, &sync);
    irq_offload(interrupt, NULL);
    /* Allocation and encoding must each fail in both contexts. */
    if (!worker_rejected || !isr_rejected || assertions != (IS_ENABLED(CONFIG_ASSERT) ? 4 : 0)) {
        return false;
    }
    if (!encode(&active, 1) || !encode(&active, 1)) {
        return false;
    }

    zmk_custom_CallRequest *large =
        ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER_ALLOCATE(large, &c.payload);
    if (!large) {
        return false;
    }
    large->subsystem_index = 3;
    if (!encode(&active, 1) || !encode(&c, 3)) {
        return false;
    }

    zmk_custom_CallResponse *second =
        ZMK_RPC_CUSTOM_SUBSYSTEM_RESPONSE_BUFFER_ALLOCATE(second, &b.payload);
    if (first != second || second->subsystem_index != 0) {
        return false;
    }
    second->subsystem_index = 2;
    size_t size;
    if (pb_get_encoded_size(&size, zmk_custom_CallResponse_fields, &active) || !encode(&b, 2) ||
        !encode(&c, 3)) {
        return false;
    }
    printk("PASS: shared custom responses\n");
    *res = b.payload;
    return true;
}

/* Dispatch a custom call to subsystem zero on the real Studio RPC thread. */
static int send_request(void) {
    const uint8_t frame[] = {0xab, 0xa2, 0x06, 2, 0x12, 0, 0xad};
    ring_buf_put(zmk_rpc_get_rx_buf(), frame, sizeof(frame));
    zmk_rpc_rx_notify();
    return 0;
}
SYS_INIT(send_request, APPLICATION, 99);
