/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdatomic.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_async_crc.h"
#include "esp_async_crc_priv.h"

ESP_LOG_ATTR_TAG(TAG, "async_crc");

#if SOC_HAS(AHB_GDMA)
esp_err_t esp_async_crc_install_gdma_ahb(const async_crc_config_t *config, async_crc_handle_t *crc_hdl)
{
    ESP_RETURN_ON_FALSE(config && crc_hdl, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    return esp_async_crc_install_gdma_template(config, crc_hdl, gdma_new_ahb_channel, SOC_GDMA_BUS_AHB);
}
#endif // SOC_HAS(AHB_GDMA)

#if SOC_HAS(AXI_GDMA)
esp_err_t esp_async_crc_install_gdma_axi(const async_crc_config_t *config, async_crc_handle_t *crc_hdl)
{
    ESP_RETURN_ON_FALSE(config && crc_hdl, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    return esp_async_crc_install_gdma_template(config, crc_hdl, gdma_new_axi_channel, SOC_GDMA_BUS_AXI);
}
#endif // SOC_HAS(AXI_GDMA)

esp_err_t esp_async_crc_uninstall(async_crc_handle_t crc_hdl)
{
    ESP_RETURN_ON_FALSE(crc_hdl, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    return crc_hdl->del(crc_hdl);
}

esp_err_t esp_async_crc_calc(async_crc_handle_t crc_hdl, const void *data, size_t size,
                             const async_crc_params_t *params, async_crc_isr_cb_t cb_isr, void *cb_args)
{
    ESP_RETURN_ON_FALSE(crc_hdl && data && size && params, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    return crc_hdl->calc(crc_hdl, data, size, params, cb_isr, cb_args);
}

typedef struct {
    uint32_t *result;
    SemaphoreHandle_t semaphore;
    // Set to true by the waiter on timeout, before it blocks again on the
    // semaphore. The callback always gives the semaphore so cleanup happens
    // from task context (vSemaphoreDelete/free cannot run from a GDMA ISR).
    // If `abandoned` is true the callback skips writing through `result`,
    // since the waiter has already returned ESP_ERR_TIMEOUT to its caller.
    atomic_bool abandoned;
} crc_blocking_context_t;

static bool crc_blocking_callback(async_crc_handle_t crc_hdl, async_crc_event_data_t *event, void *user_data)
{
    BaseType_t task_woken = pdFALSE;
    crc_blocking_context_t *ctx = (crc_blocking_context_t *)user_data;

    if (!atomic_load(&ctx->abandoned)) {
        *(ctx->result) = event->crc_result;
    }

    // Always signal the semaphore: the waiting task is responsible for the
    // final vSemaphoreDelete/free on both the success and timeout paths,
    // because those calls are not safe from ISR context.
    xSemaphoreGiveFromISR(ctx->semaphore, &task_woken);

    return (task_woken == pdTRUE); // Yield if a higher priority task was woken
}

esp_err_t esp_crc_calc_blocking(async_crc_handle_t crc_hdl, const void *data, size_t size,
                                const async_crc_params_t *params, int32_t timeout_ms, uint32_t *result)
{
    ESP_RETURN_ON_FALSE(crc_hdl && data && size && params && result, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(!xPortInIsrContext(), ESP_ERR_INVALID_STATE, TAG, "called from ISR context is not allowed");

    // The context must outlive this stack frame: the DMA engine has no cancel
    // API, so a queued transaction will eventually invoke the callback with
    // this pointer even after a timeout. Heap-allocate so the waiter can hold
    // it through the post-timeout wait.
    crc_blocking_context_t *ctx = calloc(1, sizeof(*ctx));
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_NO_MEM, TAG, "no mem for blocking context");
    ctx->result = result;
    ctx->semaphore = xSemaphoreCreateBinary();
    if (ctx->semaphore == NULL) {
        free(ctx);
        ESP_RETURN_ON_FALSE(false, ESP_ERR_NO_MEM, TAG, "create semaphore failed");
    }
    atomic_init(&ctx->abandoned, false);

    esp_err_t ret = esp_async_crc_calc(crc_hdl, data, size, params, crc_blocking_callback, ctx);
    if (ret != ESP_OK) {
        // Transaction was not queued, callback will not fire: safe to free.
        vSemaphoreDelete(ctx->semaphore);
        free(ctx);
        return ret;
    }

    // Wait for completion with timeout (<0 means wait forever)
    TickType_t ticks = (timeout_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    if (xSemaphoreTake(ctx->semaphore, ticks) != pdTRUE) {
        // The transaction is still in flight inside the DMA engine and there
        // is no way to cancel it. Mark the result write as no-op for when the
        // callback eventually runs, then block until the callback gives the
        // semaphore. Only after that signal can we safely delete the
        // semaphore and free the context from task context.
        atomic_store(&ctx->abandoned, true);
        // A hung DMA is an unrelated fault that will surface elsewhere; using
        // portMAX_DELAY here is correct because we cannot leave the context
        // alive without an owner.
        xSemaphoreTake(ctx->semaphore, portMAX_DELAY);
        vSemaphoreDelete(ctx->semaphore);
        free(ctx);
        return ESP_ERR_TIMEOUT;
    }

    vSemaphoreDelete(ctx->semaphore);
    free(ctx);
    return ESP_OK;
}
