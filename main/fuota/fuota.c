#include "fuota.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>

#include "esp_app_format.h"
#include "esp_app_desc.h"
#include "esp_delta_ota.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "psa/crypto.h"
#include "systime.h"

#include "LmHandler.h"
#include "LmhpClockSync.h"
#include "LmhpFragmentation.h"
#include "LmhpRemoteMcastSetup.h"

#include "fuota_trace.h"
#include "patch_storage.h"
#include "nvs_secure/nvs_secure.h"

#define FUOTA_HEADER_SIZE          128U
#define FUOTA_ANSWER_QUEUE_LEN     4U
#define FUOTA_ANSWER_MAX_SIZE      64U
#define FUOTA_ANSWER_RETRY_DELAY   pdMS_TO_TICKS(2000)
#define FUOTA_ANSWER_MAX_ATTEMPTS  30U
#define FUOTA_ANSWER_TX_TIMEOUT    pdMS_TO_TICKS(15000)
#define FUOTA_PATCH_MAGIC          "DELT"
#define FUOTA_IO_BUFFER_SIZE       1024U
/* Long enough for an OTAA join plus many confirmed uplinks: a few missed ACKs
 * (e.g. gateway busy) must not roll back a good image. */
#define FUOTA_BOOT_VERIFY_TIMEOUT  pdMS_TO_TICKS(15UL * 60UL * 1000UL)
#define FUOTA_SESSION_IDLE_TIMEOUT pdMS_TO_TICKS(30UL * 60UL * 1000UL)

/* After a verified update the device stays on the old image until the server
 * has finished the deployment, so its FragSessionStatusReq gets an answer:
 *  - FragSessionStatusAns transmitted, or FragSessionDeleteReq -> reboot soon
 *  - multicast session ended -> wait for the status request, then reboot
 *  - otherwise reboot after the hard cap. */
#define FUOTA_REBOOT_AFTER_STATUS   pdMS_TO_TICKS(5000)
#define FUOTA_REBOOT_AFTER_MC_END   pdMS_TO_TICKS(10UL * 60UL * 1000UL)
#define FUOTA_REBOOT_MAX_WAIT       pdMS_TO_TICKS(120UL * 60UL * 1000UL)
#define FUOTA_REBOOT_ANSWER_GRACE   pdMS_TO_TICKS(60UL * 1000UL)

#define FRAG_STATUS_ANS_CID         0x01U
#define FRAG_STATUS_ANS_SIZE        5U

#define BOOT_TEST_RADIO_READY      BIT0
#define BOOT_TEST_UPLINK_ACK       BIT1
#define UPDATE_READY_TO_APPLY      BIT0

static const char *TAG = "FUOTA";

static EventGroupHandle_t s_boot_test_events;
static EventGroupHandle_t s_update_events;
static bool s_boot_test_pending;
static uint32_t s_prepared_file_size;
static uint32_t s_prepared_transfer_size;
static uint32_t s_completed_file_size;
static volatile bool s_fuota_session_active = false;
static volatile bool s_update_apply_pending;
static uint8_t *s_fragment_staging;
static uint8_t s_fragmentation_session_index;
static TickType_t s_last_fragment_tick;
static volatile bool s_reboot_pending;      /* new image verified, boot set */
static volatile TickType_t s_reboot_deadline;

static void fragmentation_release_staging(void);
static void fuota_restore_unicast_class_c(void);
static void fuota_retry_pending_answers(void);
static void fuota_answer_on_mcps_confirm(const McpsConfirm_t *confirm);

static LmhPackage_t *s_clock_sync_package;
static LmhPackage_t *s_multicast_package;
static LmhPackage_t *s_fragmentation_package;
static uint8_t s_package_data_buffer[255];

/* FUOTA answer uplinks (TS003/TS004/TS005).
 *
 * The packages build their answers inside the McpsIndication callback. A TX
 * started there is aborted when LoRaMacProcess reopens the Class C window
 * right after the callback returns (seen as McpsConfirm TX_TIMEOUT), so every
 * answer is queued here and transmitted later from fuota_lorawan_process().
 * Each answer stays at the head of the queue until LoRaMac confirms the
 * transmission, and is retried on failure, because a lost answer stalls the
 * ChirpStack deployment. */
typedef struct {
    uint8_t port;
    bool confirmed;
    bool in_flight;
    uint8_t size;
    uint8_t attempts;
    TickType_t next_try;
    TickType_t sent_tick;
    uint8_t data[FUOTA_ANSWER_MAX_SIZE];
} fuota_pending_answer_t;

static fuota_pending_answer_t s_answer_queue[FUOTA_ANSWER_QUEUE_LEN];
static uint8_t s_answer_head;
static uint8_t s_answer_count;

/* Set when a multicast session ends; cleared once unicast Class C is back. */
static bool s_restore_unicast_class_c;

typedef struct {
    esp_ota_handle_t ota_handle;
    uint8_t image_header[sizeof(esp_image_header_t)];
    size_t image_header_size;
    bool image_header_written;
} delta_output_context_t;

static esp_err_t delta_source_read(uint8_t *buffer, size_t size, int offset)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL || buffer == NULL || offset < 0 ||
        (size_t)offset > running->size || size > running->size - (size_t)offset) {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_partition_read(running, (uint32_t)offset, buffer, size);
}

static esp_err_t delta_target_write(const uint8_t *buffer, size_t size,
                                    void *user_data)
{
    delta_output_context_t *context = user_data;
    if (buffer == NULL || size == 0 || context == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t consumed = 0;
    if (!context->image_header_written) {
        size_t remaining = sizeof(context->image_header) - context->image_header_size;
        size_t copied = size < remaining ? size : remaining;
        memcpy(context->image_header + context->image_header_size, buffer, copied);
        context->image_header_size += copied;
        consumed += copied;

        if (context->image_header_size < sizeof(context->image_header)) {
            return ESP_OK;
        }

        const esp_image_header_t *header =
            (const esp_image_header_t *)context->image_header;
        if (header->chip_id != ESP_CHIP_ID_ESP32S3) {
            ESP_LOGE(TAG, "Delta produced image for unsupported chip id %u",
                     (unsigned)header->chip_id);
            return ESP_ERR_INVALID_VERSION;
        }

        esp_err_t err = esp_ota_write(context->ota_handle,
                                      context->image_header,
                                      sizeof(context->image_header));
        if (err != ESP_OK) {
            return err;
        }
        context->image_header_written = true;
    }

    if (consumed < size) {
        return esp_ota_write(context->ota_handle, buffer + consumed,
                             size - consumed);
    }
    return ESP_OK;
}

static esp_err_t sha256_partition_range(const esp_partition_t *partition,
                                        uint32_t offset, uint32_t size,
                                        uint8_t digest[32])
{
    uint8_t buffer[FUOTA_IO_BUFFER_SIZE];
    psa_hash_operation_t operation = PSA_HASH_OPERATION_INIT;
    psa_status_t psa_status = psa_hash_setup(&operation, PSA_ALG_SHA_256);
    if (psa_status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "SHA-256 setup failed: %d", (int)psa_status);
        return ESP_FAIL;
    }

    esp_err_t err = ESP_OK;
    uint32_t processed = 0;
    while (processed < size) {
        size_t chunk_size = size - processed;
        if (chunk_size > sizeof(buffer)) {
            chunk_size = sizeof(buffer);
        }

        err = esp_partition_read(partition, offset + processed, buffer, chunk_size);
        if (err != ESP_OK) {
            break;
        }

        psa_status = psa_hash_update(&operation, buffer, chunk_size);
        if (psa_status != PSA_SUCCESS) {
            ESP_LOGE(TAG, "SHA-256 update failed: %d", (int)psa_status);
            err = ESP_FAIL;
            break;
        }
        processed += (uint32_t)chunk_size;
    }

    if (err == ESP_OK) {
        size_t digest_size = 0;
        psa_status = psa_hash_finish(&operation, digest, 32, &digest_size);
        if (psa_status != PSA_SUCCESS || digest_size != 32) {
            ESP_LOGE(TAG, "SHA-256 finish failed: status=%d size=%u",
                     (int)psa_status, (unsigned)digest_size);
            err = ESP_FAIL;
        }
    }
    psa_hash_abort(&operation);
    return err;
}

static esp_err_t verify_patch_header(const esp_partition_t *patch,
                                     uint32_t received_size,
                                     uint32_t *payload_size,
                                     uint8_t target_digest[32])
{
    uint8_t header[FUOTA_HEADER_SIZE];
    if (received_size < sizeof(header)) {
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t err = esp_partition_read(patch, 0, header, sizeof(header));
    if (err != ESP_OK) {
        return err;
    }
    if (memcmp(header, FUOTA_PATCH_MAGIC, 4) != 0) {
        ESP_LOGE(TAG, "Invalid delta patch magic");
        return ESP_ERR_INVALID_RESPONSE;
    }

    uint32_t patch_size = (uint32_t)header[4] |
                         ((uint32_t)header[5] << 8) |
                         ((uint32_t)header[6] << 16) |
                         ((uint32_t)header[7] << 24);
    if (patch_size == 0 || patch_size > patch->size - FUOTA_HEADER_SIZE ||
        patch_size != received_size - FUOTA_HEADER_SIZE) {
        ESP_LOGE(TAG, "Invalid delta patch size: header=%lu received=%lu",
                 (unsigned long)patch_size,
                 (unsigned long)(received_size - FUOTA_HEADER_SIZE));
        return ESP_ERR_INVALID_SIZE;
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    uint8_t running_digest[32];
    if (running == NULL) {
        return ESP_ERR_NOT_FOUND;
    }
    err = esp_partition_get_sha256(running, running_digest);
    if (err != ESP_OK) {
        return err;
    }
    if (memcmp(running_digest, header + 8, sizeof(running_digest)) != 0) {
        ESP_LOGE(TAG, "Patch base digest does not match the running firmware");
        return ESP_ERR_INVALID_VERSION;
    }

    uint8_t patch_digest[32];
    err = sha256_partition_range(patch, FUOTA_HEADER_SIZE, patch_size,
                                 patch_digest);
    if (err != ESP_OK) {
        return err;
    }
    if (memcmp(patch_digest, header + 72, sizeof(patch_digest)) != 0) {
        ESP_LOGE(TAG, "Delta patch digest verification failed");
        return ESP_ERR_INVALID_CRC;
    }

    memcpy(target_digest, header + 40, 32);
    *payload_size = patch_size;
    return ESP_OK;
}

static esp_err_t apply_staged_delta(uint32_t received_size)
{
    const esp_partition_t *patch = patch_storage_partition();
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    uint8_t expected_target_digest[32];
    uint32_t patch_size = 0;
    if (patch == NULL || target == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t err = verify_patch_header(patch, received_size, &patch_size,
                                        expected_target_digest);
    if (err != ESP_OK) {
        return err;
    }

    esp_ota_handle_t ota_handle = 0;
    err = esp_ota_begin(target, OTA_SIZE_UNKNOWN, &ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        return err;
    }

    delta_output_context_t output_context = {
        .ota_handle = ota_handle,
    };
    esp_delta_ota_cfg_t config = {
        .user_data = &output_context,
        .read_cb = delta_source_read,
        .write_cb_with_user_data = delta_target_write,
    };
    esp_delta_ota_handle_t delta_handle = esp_delta_ota_init(&config);
    if (delta_handle == NULL) {
        ESP_LOGE(TAG, "esp_delta_ota_init failed");
        esp_ota_abort(ota_handle);
        return ESP_FAIL;
    }

    uint8_t buffer[FUOTA_IO_BUFFER_SIZE];
    uint32_t processed = 0;
    while (processed < patch_size) {
        size_t chunk_size = patch_size - processed;
        if (chunk_size > sizeof(buffer)) {
            chunk_size = sizeof(buffer);
        }

        err = esp_partition_read(patch, FUOTA_HEADER_SIZE + processed,
                                 buffer, chunk_size);
        if (err != ESP_OK) {
            break;
        }
        err = esp_delta_ota_feed_patch(delta_handle, buffer, (int)chunk_size);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Delta patch processing failed: %s",
                     esp_err_to_name(err));
            break;
        }
        processed += (uint32_t)chunk_size;
    }

    if (err == ESP_OK) {
        err = esp_delta_ota_finalize(delta_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_delta_ota_finalize failed: %s",
                     esp_err_to_name(err));
        }
    }

    esp_err_t deinit_err = esp_delta_ota_deinit(delta_handle);
    if (err == ESP_OK && deinit_err != ESP_OK) {
        err = deinit_err;
    }
    if (err != ESP_OK) {
        esp_ota_abort(ota_handle);
        return err;
    }
    if (!output_context.image_header_written) {
        esp_ota_abort(ota_handle);
        return ESP_ERR_INVALID_SIZE;
    }

    err = esp_ota_end(ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        return err;
    }

    uint8_t actual_target_digest[32];
    err = esp_partition_get_sha256(target, actual_target_digest);
    if (err != ESP_OK) {
        return err;
    }
    if (memcmp(actual_target_digest, expected_target_digest,
               sizeof(actual_target_digest)) != 0) {
        ESP_LOGE(TAG, "Reconstructed firmware digest mismatch");
        return ESP_ERR_INVALID_CRC;
    }

    err = esp_ota_set_boot_partition(target);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "Verified delta image in %s; boot partition set", target->label);
    return ESP_OK;
}

/* Bring the pending reboot forward to at most `delay` from now. */
static void fuota_reboot_soon(TickType_t delay, const char *reason)
{
    if (!s_reboot_pending) {
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if ((int32_t)(s_reboot_deadline - now) > (int32_t)delay) {
        s_reboot_deadline = now + delay;
        ESP_LOGI(TAG, "FUOTA reboot in %lu s: %s",
                 (unsigned long)(delay / configTICK_RATE_HZ), reason);
    }
}

/* Runs in delta_update_task. The LoRaWAN task keeps running (and answering
 * the server) on the old image until the deadline. */
static void wait_then_reboot(void)
{
    ESP_LOGW(TAG, "Update ready. Rebooting after the server's fragmentation status "
                  "request is answered, 10 min after the multicast session ends, "
                  "or in %lu min at the latest",
             (unsigned long)(FUOTA_REBOOT_MAX_WAIT / configTICK_RATE_HZ / 60U));

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        TickType_t now = xTaskGetTickCount();
        int32_t overdue = (int32_t)(now - s_reboot_deadline);
        if (overdue < 0) {
            continue;
        }
        /* Let queued FUOTA answers (e.g. FragSessionDeleteAns) go out first. */
        if (s_answer_count > 0 && overdue < (int32_t)FUOTA_REBOOT_ANSWER_GRACE) {
            continue;
        }
        break;
    }

    ESP_LOGW(TAG, "Rebooting into the new firmware");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static void delta_update_task(void *arg)
{
    (void)arg;
    for (;;) {
        xEventGroupWaitBits(s_update_events, UPDATE_READY_TO_APPLY,
                            pdTRUE, pdFALSE, portMAX_DELAY);

        uint32_t file_size = s_completed_file_size;
        esp_err_t err = s_fragment_staging == NULL
            ? ESP_ERR_INVALID_STATE
            : patch_storage_commit(s_fragment_staging, file_size);
        if (err == ESP_OK) {
            err = apply_staged_delta(file_size);
        }
        fragmentation_release_staging();
        if (err == ESP_OK) {
            /* Set before clearing apply_pending so no new session slips in. */
            s_reboot_deadline = xTaskGetTickCount() + FUOTA_REBOOT_MAX_WAIT;
            s_reboot_pending = true;
            s_update_apply_pending = false;
            wait_then_reboot();  /* does not return */
        }
        ESP_LOGE(TAG, "Staged delta update failed: %s", esp_err_to_name(err));
        s_update_apply_pending = false;
    }
}

static void boot_rollback_guard_task(void *arg)
{
    (void)arg;
    EventBits_t bits = xEventGroupWaitBits(
        s_boot_test_events, BOOT_TEST_RADIO_READY | BOOT_TEST_UPLINK_ACK,
        pdFALSE, pdTRUE, FUOTA_BOOT_VERIFY_TIMEOUT);

    if ((bits & (BOOT_TEST_RADIO_READY | BOOT_TEST_UPLINK_ACK)) ==
        (BOOT_TEST_RADIO_READY | BOOT_TEST_UPLINK_ACK)) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Boot self-test passed; rollback cancelled");
            if (nvs_secure_storage_migration_pending()) {
                ESP_LOGW(TAG, "Image confirmed; NVS will be encrypted on the next "
                              "reboot (send safe reboot to finish)");
            }
            s_boot_test_pending = false;
            vTaskDelete(NULL);
            return;
        }
        ESP_LOGE(TAG, "Unable to mark firmware valid: %s", esp_err_to_name(err));
    } else {
        ESP_LOGE(TAG, "Boot self-test timed out; rolling back firmware");
    }

    esp_err_t err = esp_ota_mark_app_invalid_rollback_and_reboot();
    ESP_LOGE(TAG, "Rollback request failed: %s; restarting to let bootloader recover",
             esp_err_to_name(err));
    esp_restart();
    vTaskDelete(NULL);
}

esp_err_t fuota_boot_guard_init(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    esp_ota_img_states_t state;
    esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err == ESP_ERR_NOT_SUPPORTED || err == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    if (state != ESP_OTA_IMG_PENDING_VERIFY) {
        return ESP_OK;
    }

    s_boot_test_events = xEventGroupCreate();
    if (s_boot_test_events == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_boot_test_pending = true;
    if (xTaskCreate(boot_rollback_guard_task, "fuota_boot_guard", 4096, NULL,
                    5, NULL) != pdPASS) {
        s_boot_test_pending = false;
        vEventGroupDelete(s_boot_test_events);
        s_boot_test_events = NULL;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGW(TAG, "Pending OTA image; need radio health and one confirmed uplink ACK within %lu min",
             (unsigned long)(FUOTA_BOOT_VERIFY_TIMEOUT / configTICK_RATE_HZ / 60U));
    return ESP_OK;
}

void fuota_mark_radio_ready(void)
{
    if (s_boot_test_pending && s_boot_test_events != NULL) {
        xEventGroupSetBits(s_boot_test_events, BOOT_TEST_RADIO_READY);
    }
}

void fuota_mark_confirmed_uplink_ack(void)
{
    if (s_boot_test_pending && s_boot_test_events != NULL) {
        xEventGroupSetBits(s_boot_test_events, BOOT_TEST_UPLINK_ACK);
    }
}

static void fragmentation_release_staging(void)
{
    if (s_fragment_staging != NULL) {
        heap_caps_free(s_fragment_staging);
        s_fragment_staging = NULL;
    }
    s_prepared_file_size = 0;
    s_prepared_transfer_size = 0;
}

static void fragmentation_abort(uint8_t session_index, const char *reason)
{
    if (session_index != s_fragmentation_session_index ||
        (!s_fuota_session_active && s_fragment_staging == NULL)) {
        return;
    }

    LmhpFragmentationAbortSession(session_index);
    s_fuota_session_active = false;
    s_last_fragment_tick = 0;
    fragmentation_release_staging();
    ESP_LOGW(TAG, "FUOTA fragmentation session %u aborted: %s",
             (unsigned)session_index, reason);
}

static bool fragmentation_session_setup(uint8_t session_index,
                                        uint16_t fragment_count,
                                        uint8_t fragment_size,
                                        uint8_t padding)
{
    if (s_fuota_session_active) {
        ESP_LOGW(TAG, "Rejecting overlapping FUOTA fragmentation session");
        return false;
    }
    if (s_update_apply_pending || s_fragment_staging != NULL || s_reboot_pending) {
        ESP_LOGW(TAG, "Rejecting FUOTA session: a completed update is %s",
                 s_reboot_pending ? "waiting to reboot" : "applying");
        return false;
    }

    if (!patch_storage_prepare(fragment_count, fragment_size, padding,
                               &s_prepared_file_size)) {
        return false;
    }

    s_prepared_transfer_size = (uint32_t)fragment_count * fragment_size;
    s_fragment_staging = heap_caps_malloc(
        s_prepared_transfer_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_fragment_staging == NULL) {
        ESP_LOGE(TAG, "Unable to allocate %lu bytes of PSRAM for FUOTA staging",
                 (unsigned long)s_prepared_transfer_size);
        fragmentation_release_staging();
        return false;
    }

    fuota_trace_reset_fragment_count();
    s_fragmentation_session_index = session_index;
    s_last_fragment_tick = xTaskGetTickCount();
    s_fuota_session_active = true;
    ESP_LOGI(TAG, "FUOTA session active: %u fragments x %u bytes (%lu bytes)",
             (unsigned)fragment_count, (unsigned)fragment_size,
             (unsigned long)s_prepared_file_size);
    return true;
}

static int8_t fragmentation_write(uint32_t address, uint8_t *data,
                                  uint32_t size)
{
    if (!s_fuota_session_active || s_fragment_staging == NULL || data == NULL ||
        address > s_prepared_transfer_size ||
        size > s_prepared_transfer_size - address) {
        return -1;
    }
    memcpy(s_fragment_staging + address, data, size);
    return 0;
}

static int8_t fragmentation_read(uint32_t address, uint8_t *data,
                                 uint32_t size)
{
    if (!s_fuota_session_active || s_fragment_staging == NULL || data == NULL ||
        address > s_prepared_transfer_size ||
        size > s_prepared_transfer_size - address) {
        return -1;
    }
    memcpy(data, s_fragment_staging + address, size);
    return 0;
}

static void fragmentation_progress(uint16_t received, uint16_t total,
                                   uint8_t fragment_size, uint16_t lost)
{
    if (s_fuota_session_active) {
        s_last_fragment_tick = xTaskGetTickCount();
    }
    if (total != 0 && (received == total || received % 100U == 0)) {
        ESP_LOGI(TAG, "Fragment progress %u/%u (%u bytes), lost=%u",
                 (unsigned)received, (unsigned)total,
                 (unsigned)(received * fragment_size), (unsigned)lost);
    }
}

static void fragmentation_done(int32_t status, uint32_t size)
{
    if (!s_fuota_session_active) {
        return;
    }

    FragDecoderStatus_t decoder_status = FragDecoderGetStatus();
    bool recovered = status == FRAG_SESSION_FINISHED ||
                     (status > 0 && status <= FRAG_MAX_REDUNDANCY);
    if (!recovered || decoder_status.MatrixError != 0 || size == 0 ||
        size != s_prepared_file_size || s_update_events == NULL) {
        ESP_LOGE(TAG, "Fragment session failed (status=%ld size=%lu expected=%lu)",
                 (long)status, (unsigned long)size,
                 (unsigned long)s_prepared_file_size);
        fragmentation_abort(s_fragmentation_session_index, "decoder failure");
        return;
    }

    ESP_LOGI(TAG, "All fragments recovered (%lu bytes); verifying and applying patch",
             (unsigned long)size);
    s_fuota_session_active = false;
    s_last_fragment_tick = 0;
    s_update_apply_pending = true;
    s_completed_file_size = size;
    xEventGroupSetBits(s_update_events, UPDATE_READY_TO_APPLY);
}

static void fragmentation_session_delete(uint8_t session_index)
{
    /* The server only deletes the session once it is done with it. */
    fuota_reboot_soon(FUOTA_REBOOT_AFTER_STATUS, "FragSessionDeleteReq received");
    fragmentation_abort(session_index, "TS005 session deleted");
}

bool fuota_is_session_active(void)
{
    return s_fuota_session_active;
}

bool fuota_is_busy(void)
{
    return s_fuota_session_active || s_update_apply_pending;
}

bool fuota_boot_test_pending(void)
{
    return s_boot_test_pending;
}

static LmHandlerErrorStatus_t fuota_device_time_request(void)
{
    MlmeReq_t request = {0};
    request.Type = MLME_DEVICE_TIME;
    return LoRaMacMlmeRequest(&request) == LORAMAC_STATUS_OK
        ? LORAMAC_HANDLER_SUCCESS
        : LORAMAC_HANDLER_ERROR;
}

static void fuota_time_updated(bool is_synchronized, int32_t correction)
{
    ESP_LOGI(TAG, "TS003 clock sync: %s, correction=%ld s",
             is_synchronized ? "synchronized" : "corrected", (long)correction);
    SysTime_t system_time = SysTimeGet();
    struct timeval time_value = {
        .tv_sec = (time_t)system_time.Seconds - LORAWAN_GPS_UTC_LEAP_SECONDS,
        .tv_usec = 0,
    };
    settimeofday(&time_value, NULL);
}

esp_err_t fuota_lorawan_init(void)
{
    psa_status_t psa_status = psa_crypto_init();
    if (psa_status != PSA_SUCCESS) {
        ESP_LOGE(TAG, "PSA crypto initialization failed: %d", (int)psa_status);
        return ESP_FAIL;
    }

    esp_err_t err = patch_storage_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Patch partition unavailable: %s", esp_err_to_name(err));
        return err;
    }

    s_update_events = xEventGroupCreate();
    if (s_update_events == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(delta_update_task, "fuota_delta_apply", 8192, NULL,
                    5, NULL) != pdPASS) {
        vEventGroupDelete(s_update_events);
        s_update_events = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_clock_sync_package = LmphClockSyncPackageFactory();
    s_multicast_package = LmhpRemoteMcastSetupPackageFactory();
    s_fragmentation_package = LmhpFragmentationPackageFactory();
    if (s_clock_sync_package == NULL || s_multicast_package == NULL ||
        s_fragmentation_package == NULL) {
        return ESP_FAIL;
    }

    s_clock_sync_package->OnDeviceTimeRequest = fuota_device_time_request;
    s_clock_sync_package->OnSysTimeUpdate = fuota_time_updated;
    s_clock_sync_package->Init(NULL, s_package_data_buffer,
                               sizeof(s_package_data_buffer));
    s_multicast_package->Init(NULL, s_package_data_buffer,
                              sizeof(s_package_data_buffer));

    static LmhpFragmentationParams_t fragmentation_params = {
        .OnSessionSetup = fragmentation_session_setup,
        .OnSessionDelete = fragmentation_session_delete,
        .DecoderCallbacks = {
            .FragDecoderWrite = fragmentation_write,
            .FragDecoderRead = fragmentation_read,
        },
        .OnProgress = fragmentation_progress,
        .OnDone = fragmentation_done,
    };
    s_fragmentation_package->Init(&fragmentation_params,
                                  s_package_data_buffer,
                                  sizeof(s_package_data_buffer));

    if (!s_clock_sync_package->IsInitialized() ||
        !s_multicast_package->IsInitialized() ||
        !s_fragmentation_package->IsInitialized()) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "FUOTA packages initialized: TS003, TS004, TS005");
    return ESP_OK;
}

void fuota_lorawan_process(void)
{
    if (s_fuota_session_active &&
        (TickType_t)(xTaskGetTickCount() - s_last_fragment_tick) >=
            FUOTA_SESSION_IDLE_TIMEOUT) {
        fragmentation_abort(s_fragmentation_session_index, "inactivity timeout");
    }

    LmhPackage_t *packages[] = {
        s_clock_sync_package,
        s_multicast_package,
        s_fragmentation_package,
    };

    for (size_t i = 0; i < sizeof(packages) / sizeof(packages[0]); ++i) {
        if (packages[i] != NULL && packages[i]->Process != NULL &&
            packages[i]->IsInitialized()) {
            packages[i]->Process();
        }
    }

    fuota_restore_unicast_class_c();
    fuota_retry_pending_answers();
}

void fuota_lorawan_on_mcps_confirm(McpsConfirm_t *confirm)
{
    fuota_answer_on_mcps_confirm(confirm);

    if (s_clock_sync_package != NULL &&
        s_clock_sync_package->OnMcpsConfirmProcess != NULL) {
        s_clock_sync_package->OnMcpsConfirmProcess(confirm);
    }
    if (s_multicast_package != NULL &&
        s_multicast_package->OnMcpsConfirmProcess != NULL) {
        s_multicast_package->OnMcpsConfirmProcess(confirm);
    }
    if (s_fragmentation_package != NULL &&
        s_fragmentation_package->OnMcpsConfirmProcess != NULL) {
        s_fragmentation_package->OnMcpsConfirmProcess(confirm);
    }
}

void fuota_lorawan_on_mcps_indication(McpsIndication_t *indication)
{
    if (indication == NULL || !fuota_is_fuota_port(indication->Port)) {
        return;
    }

    /* Validate the frame before the LoRaMac-node packages see it: they do not
     * check command lengths and read past the end of truncated frames. Only
     * well-formed, supported commands are passed on. */
    static uint8_t sanitized[256];
    int length = fuota_trace_downlink(indication, sanitized, sizeof(sanitized));
    if (length <= 0) {
        return;
    }
    McpsIndication_t validated = *indication;
    validated.Buffer = sanitized;
    validated.BufferSize = (uint8_t)length;
    indication = &validated;

    if (s_clock_sync_package != NULL &&
        s_clock_sync_package->OnMcpsIndicationProcess != NULL) {
        s_clock_sync_package->OnMcpsIndicationProcess(indication);
    }
    if (s_multicast_package != NULL &&
        s_multicast_package->OnMcpsIndicationProcess != NULL) {
        s_multicast_package->OnMcpsIndicationProcess(indication);
    }
    if (s_fragmentation_package != NULL &&
        s_fragmentation_package->OnMcpsIndicationProcess != NULL) {
        s_fragmentation_package->OnMcpsIndicationProcess(indication);
    }
}

void fuota_lorawan_on_mlme_confirm(MlmeConfirm_t *confirm)
{
    if (s_clock_sync_package != NULL &&
        s_clock_sync_package->OnMlmeConfirmProcess != NULL) {
        s_clock_sync_package->OnMlmeConfirmProcess(confirm);
    }
    if (s_multicast_package != NULL &&
        s_multicast_package->OnMlmeConfirmProcess != NULL) {
        s_multicast_package->OnMlmeConfirmProcess(confirm);
    }
    if (s_fragmentation_package != NULL &&
        s_fragmentation_package->OnMlmeConfirmProcess != NULL) {
        s_fragmentation_package->OnMlmeConfirmProcess(confirm);
    }
}

void fuota_lorawan_on_mlme_indication(MlmeIndication_t *indication)
{
    if (s_clock_sync_package != NULL &&
        s_clock_sync_package->OnMlmeIndicationProcess != NULL) {
        s_clock_sync_package->OnMlmeIndicationProcess(indication);
    }
    if (s_multicast_package != NULL &&
        s_multicast_package->OnMlmeIndicationProcess != NULL) {
        s_multicast_package->OnMlmeIndicationProcess(indication);
    }
    if (s_fragmentation_package != NULL &&
        s_fragmentation_package->OnMlmeIndicationProcess != NULL) {
        s_fragmentation_package->OnMlmeIndicationProcess(indication);
    }
}

static bool get_device_class(DeviceClass_t *device_class)
{
    MibRequestConfirm_t request = {0};
    request.Type = MIB_DEVICE_CLASS;
    if (LoRaMacMibGetRequestConfirm(&request) != LORAMAC_STATUS_OK) {
        return false;
    }
    *device_class = request.Param.Class;
    return true;
}

static LoRaMacStatus_t set_device_class(DeviceClass_t device_class)
{
    MibRequestConfirm_t request = {0};
    request.Type = MIB_DEVICE_CLASS;
    request.Param.Class = device_class;
    return LoRaMacMibSetRequestConfirm(&request);
}

static void log_class_c_channel(const char *what)
{
    MibRequestConfirm_t request = {0};
    request.Type = MIB_RXC_CHANNEL;
    if (LoRaMacMibGetRequestConfirm(&request) == LORAMAC_STATUS_OK) {
        ESP_LOGI(TAG, "%s: Class C listening on %lu Hz DR%u", what,
                 (unsigned long)request.Param.RxCChannel.Frequency,
                 (unsigned)request.Param.RxCChannel.Datarate);
    } else {
        ESP_LOGI(TAG, "%s", what);
    }
}

/* This device runs unicast Class C all the time. When a TS004 multicast
 * session ends the package asks for Class A; instead we return to unicast
 * Class C on the RX2 channel.
 *
 * LoRaMac prefers a Class C multicast group's frequency/DR whenever it enters
 * Class C, so first point every multicast group at the RX2 channel. The groups
 * and their keys are kept, so later unicast status requests still work. */
static void fuota_restore_unicast_class_c(void)
{
    if (!s_restore_unicast_class_c || LoRaMacIsBusy()) {
        return;  /* nothing to do, or retry on the next process call */
    }

    MibRequestConfirm_t rx2 = {0};
    rx2.Type = MIB_RX2_CHANNEL;
    if (LoRaMacMibGetRequestConfirm(&rx2) != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG, "Class C restore: unable to read RX2 channel");
        return;
    }

    for (uint8_t id = 0; id < LORAMAC_MAX_MC_CTX; ++id) {
        McRxParams_t params = {0};
        params.Class = CLASS_C;
        params.Params.ClassC.Frequency = rx2.Param.Rx2Channel.Frequency;
        params.Params.ClassC.Datarate = (int8_t)rx2.Param.Rx2Channel.Datarate;
        uint8_t status = 0;
        LoRaMacStatus_t result = LoRaMacMcChannelSetupRxParams(
            (AddressIdentifier_t)id, &params, &status);
        if (result == LORAMAC_STATUS_BUSY) {
            return;
        }
    }

    DeviceClass_t current = CLASS_A;
    if (!get_device_class(&current)) {
        return;
    }
    /* C -> A, then A -> A (resets the Class C channel to RX2), then A -> C. */
    if ((current == CLASS_C && set_device_class(CLASS_A) != LORAMAC_STATUS_OK) ||
        set_device_class(CLASS_A) != LORAMAC_STATUS_OK) {
        return;
    }
    LoRaMacStatus_t status = set_device_class(CLASS_C);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG, "Class C restore failed: %s", lorawan_status_to_string(status));
        return;
    }

    s_restore_unicast_class_c = false;
    log_class_c_channel("Multicast session ended, unicast Class C restored");
}

LmHandlerErrorStatus_t LmHandlerRequestClass(DeviceClass_t new_class)
{
    if (new_class == CLASS_A) {
        ESP_LOGI(TAG, "Multicast session timeout reached; returning to unicast Class C");
        fuota_reboot_soon(FUOTA_REBOOT_AFTER_MC_END, "multicast session ended");
        s_restore_unicast_class_c = true;
        fuota_restore_unicast_class_c();
        return LORAMAC_HANDLER_SUCCESS;
    }
    if (new_class != CLASS_C) {
        ESP_LOGW(TAG, "Class %c requested by FUOTA package; not supported",
                 new_class == CLASS_B ? 'B' : '?');
        return LORAMAC_HANDLER_ERROR;
    }

    DeviceClass_t current = CLASS_A;
    if (!get_device_class(&current) || current == CLASS_B) {
        return LORAMAC_HANDLER_ERROR;
    }
    s_restore_unicast_class_c = false;

    /* Already in Class C: drop to A and back so LoRaMac reopens the continuous
     * window with the multicast group's frequency and data rate. */
    if (current == CLASS_C && set_device_class(CLASS_A) != LORAMAC_STATUS_OK) {
        return LORAMAC_HANDLER_ERROR;
    }
    LoRaMacStatus_t status = set_device_class(CLASS_C);
    if (status != LORAMAC_STATUS_OK) {
        ESP_LOGE(TAG, "Multicast Class C session start failed: %s",
                 lorawan_status_to_string(status));
        return LORAMAC_HANDLER_ERROR;
    }
    log_class_c_channel("Multicast Class C session started");
    return LORAMAC_HANDLER_SUCCESS;
}

static bool answer_status_retryable(LoRaMacStatus_t status)
{
    return status == LORAMAC_STATUS_BUSY ||
           status == LORAMAC_STATUS_DUTYCYCLE_RESTRICTED ||
           status == LORAMAC_STATUS_NO_CHANNEL_FOUND ||
           status == LORAMAC_STATUS_NO_FREE_CHANNEL_FOUND ||
           status == LORAMAC_STATUS_BUSY_UPLINK_COLLISION;
}

static fuota_pending_answer_t *answer_head(void)
{
    return s_answer_count > 0 ? &s_answer_queue[s_answer_head] : NULL;
}

static void answer_pop(const char *outcome)
{
    fuota_pending_answer_t *answer = answer_head();
    if (answer == NULL) {
        return;
    }
    fuota_trace_answer(answer->port, answer->data, answer->size, outcome);
    s_answer_head = (uint8_t)((s_answer_head + 1U) % FUOTA_ANSWER_QUEUE_LEN);
    s_answer_count--;
}

static void answer_failed(const char *reason)
{
    fuota_pending_answer_t *answer = answer_head();
    if (answer == NULL) {
        return;
    }
    answer->in_flight = false;
    if (answer->attempts >= FUOTA_ANSWER_MAX_ATTEMPTS) {
        char outcome[80];
        snprintf(outcome, sizeof(outcome), "DROPPED after %u attempts: %s",
                 (unsigned)answer->attempts, reason);
        answer_pop(outcome);
        return;
    }
    ESP_LOGW(TAG, "FUOTA uplink port %u attempt %u failed (%s); retrying",
             answer->port, (unsigned)answer->attempts, reason);
    answer->next_try = xTaskGetTickCount() + FUOTA_ANSWER_RETRY_DELAY;
}

static bool queue_answer(const LmHandlerAppData_t *app_data, bool confirmed)
{
    if (s_answer_count >= FUOTA_ANSWER_QUEUE_LEN ||
        app_data->BufferSize > FUOTA_ANSWER_MAX_SIZE) {
        return false;
    }
    uint8_t slot = (uint8_t)((s_answer_head + s_answer_count) %
                             FUOTA_ANSWER_QUEUE_LEN);
    fuota_pending_answer_t *answer = &s_answer_queue[slot];
    memset(answer, 0, sizeof(*answer));
    answer->port = app_data->Port;
    answer->confirmed = confirmed;
    answer->size = app_data->BufferSize;
    answer->next_try = xTaskGetTickCount();  /* send on the next process call */
    if (app_data->BufferSize > 0) {
        memcpy(answer->data, app_data->Buffer, app_data->BufferSize);
    }
    s_answer_count++;
    return true;
}

/* Runs from fuota_lorawan_process(), i.e. outside LoRaMac callbacks. */
static void fuota_retry_pending_answers(void)
{
    fuota_pending_answer_t *answer = answer_head();
    if (answer == NULL) {
        return;
    }

    TickType_t now = xTaskGetTickCount();
    if (answer->in_flight) {
        if ((TickType_t)(now - answer->sent_tick) >= FUOTA_ANSWER_TX_TIMEOUT) {
            answer_failed("no McpsConfirm");
        }
        return;
    }
    if ((int32_t)(now - answer->next_try) < 0) {
        return;
    }

    answer->attempts++;
    LoRaMacStatus_t status = lorawan_send_fuota_payload(
        answer->port, answer->data, answer->size, answer->confirmed);
    if (status == LORAMAC_STATUS_OK) {
        answer->in_flight = true;
        answer->sent_tick = now;
        ESP_LOGI(TAG, "FUOTA uplink port %u transmitting (attempt %u)",
                 answer->port, (unsigned)answer->attempts);
    } else if (answer_status_retryable(status)) {
        /* MAC busy (e.g. a periodic uplink); not a radio failure. */
        if (answer->attempts >= FUOTA_ANSWER_MAX_ATTEMPTS) {
            answer_failed(lorawan_status_to_string(status));
        } else {
            answer->next_try = now + FUOTA_ANSWER_RETRY_DELAY;
        }
    } else {
        char outcome[80];
        snprintf(outcome, sizeof(outcome), "DROPPED: %s",
                 lorawan_status_to_string(status));
        answer_pop(outcome);
    }
}

static void fuota_answer_on_mcps_confirm(const McpsConfirm_t *confirm)
{
    fuota_pending_answer_t *answer = answer_head();
    if (answer == NULL || !answer->in_flight || confirm == NULL) {
        return;
    }
    if (confirm->Status == LORAMAC_EVENT_INFO_STATUS_OK) {
        bool status_answer = answer->port == FUOTA_PORT_FRAGMENTATION &&
                             answer->size >= 1 &&
                             answer->data[0] == FRAG_STATUS_ANS_CID;
        char outcome[48];
        snprintf(outcome, sizeof(outcome), "transmitted (attempt %u)",
                 (unsigned)answer->attempts);
        answer_pop(outcome);
        if (status_answer) {
            fuota_reboot_soon(FUOTA_REBOOT_AFTER_STATUS,
                              "FragSessionStatusAns transmitted");
        }
    } else {
        answer_failed(lorawan_event_status_to_string(confirm->Status));
    }
}

LmHandlerErrorStatus_t LmHandlerSend(LmHandlerAppData_t *app_data,
                                     LmHandlerMsgTypes_t confirmed)
{
    if (app_data == NULL || (app_data->BufferSize > 0 && app_data->Buffer == NULL)) {
        return LORAMAC_HANDLER_ERROR;
    }

    /* TS005 FragSessionStatusAns: byte 3 is "MissingFrag", the number of
     * fragments still needed to finish the file. LoRaMac-node reports the
     * number of fragments that were lost on the way, even when redundancy
     * fragments recovered them, and ChirpStack marks the device failed when
     * it is non-zero. Once the image is rebuilt and verified nothing is
     * missing, so report 0. */
    uint8_t patched[FRAG_STATUS_ANS_SIZE];
    LmHandlerAppData_t status_answer;
    if (s_reboot_pending && app_data->Port == FUOTA_PORT_FRAGMENTATION &&
        app_data->BufferSize == FRAG_STATUS_ANS_SIZE &&
        app_data->Buffer[0] == FRAG_STATUS_ANS_CID &&
        ((app_data->Buffer[2] >> 6) & 0x03U) == s_fragmentation_session_index) {
        memcpy(patched, app_data->Buffer, sizeof(patched));
        if (patched[3] != 0) {
            ESP_LOGI(TAG, "FragSessionStatusAns: %u lost fragments were recovered; "
                          "reporting MissingFrag=0", (unsigned)patched[3]);
            patched[3] = 0;
        }
        status_answer = *app_data;
        status_answer.Buffer = patched;
        app_data = &status_answer;
    }

    /* Never transmit here: this is usually called from inside the LoRaMac
     * McpsIndication callback (see fuota_pending_answer_t). */
    if (!queue_answer(app_data, confirmed == LORAMAC_HANDLER_CONFIRMED_MSG)) {
        fuota_trace_answer(app_data->Port, app_data->Buffer,
                           app_data->BufferSize, "FAILED: answer queue full");
        return LORAMAC_HANDLER_ERROR;
    }
    return LORAMAC_HANDLER_SUCCESS;
}
