#include "fuota.h"

#include <stddef.h>
#include <string.h>
#include <sys/time.h>

#include "esp_app_format.h"
#include "esp_app_desc.h"
#include "esp_delta_ota.h"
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

#include "patch_storage.h"

#define FUOTA_HEADER_SIZE          128U
#define FUOTA_PATCH_MAGIC          "DELT"
#define FUOTA_IO_BUFFER_SIZE       1024U
#define FUOTA_BOOT_VERIFY_TIMEOUT  pdMS_TO_TICKS(120000)

#define BOOT_TEST_RADIO_READY      BIT0
#define BOOT_TEST_UPLINK_ACK       BIT1
#define UPDATE_READY_TO_APPLY      BIT0

static const char *TAG = "FUOTA";

static EventGroupHandle_t s_boot_test_events;
static EventGroupHandle_t s_update_events;
static bool s_boot_test_pending;
static uint32_t s_prepared_file_size;
static uint32_t s_completed_file_size;
static volatile bool s_fuota_session_active = false;

static LmhPackage_t *s_clock_sync_package;
static LmhPackage_t *s_multicast_package;
static LmhPackage_t *s_fragmentation_package;
static uint8_t s_package_data_buffer[255];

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

    ESP_LOGI(TAG, "Verified delta image; rebooting into %s", target->label);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
    return ESP_OK;
}

static void delta_update_task(void *arg)
{
    (void)arg;
    for (;;) {
        xEventGroupWaitBits(s_update_events, UPDATE_READY_TO_APPLY,
                            pdTRUE, pdFALSE, portMAX_DELAY);

        uint32_t file_size = s_completed_file_size;
        esp_err_t err = apply_staged_delta(file_size);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Staged delta was rejected: %s", esp_err_to_name(err));
        }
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

    ESP_LOGW(TAG, "Pending OTA image; requiring radio health and confirmed uplink ACK");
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

static bool fragmentation_session_setup(uint16_t fragment_count,
                                        uint8_t fragment_size,
                                        uint8_t padding)
{
    bool ok = patch_storage_prepare(fragment_count, fragment_size, padding,
                                    &s_prepared_file_size);
    s_fuota_session_active = ok;
    if (ok) {
        ESP_LOGI(TAG, "FUOTA session active: %u fragments x %u bytes (%lu bytes total)",
                 (unsigned)fragment_count, (unsigned)fragment_size,
                 (unsigned long)s_prepared_file_size);
    }
    return ok;
}

static int8_t fragmentation_write(uint32_t address, uint8_t *data,
                                  uint32_t size)
{
    return patch_storage_write(address, data, size) == ESP_OK ? 0 : -1;
}

static int8_t fragmentation_read(uint32_t address, uint8_t *data,
                                 uint32_t size)
{
    return patch_storage_read(address, data, size) == ESP_OK ? 0 : -1;
}

static void fragmentation_progress(uint16_t received, uint16_t total,
                                   uint8_t fragment_size, uint16_t lost)
{
    if (total != 0 && (received == total || received % 100U == 0)) {
        ESP_LOGI(TAG, "Fragment progress %u/%u (%u bytes), lost=%u",
                 (unsigned)received, (unsigned)total,
                 (unsigned)(received * fragment_size), (unsigned)lost);
    }
}

static void fragmentation_done(int32_t status, uint32_t size)
{
    s_fuota_session_active = false;

    if (status != FRAG_SESSION_FINISHED || size == 0 ||
        size != s_prepared_file_size || s_update_events == NULL) {
        ESP_LOGE(TAG, "Fragment session failed (status=%ld size=%lu expected=%lu)",
                 (long)status, (unsigned long)size,
                 (unsigned long)s_prepared_file_size);
        return;
    }

    s_completed_file_size = size;
    xEventGroupSetBits(s_update_events, UPDATE_READY_TO_APPLY);
}

bool fuota_is_session_active(void)
{
    return s_fuota_session_active;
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
    (void)is_synchronized;
    (void)correction;
    SysTime_t system_time = SysTimeGet();
    struct timeval time_value = {
        .tv_sec = (time_t)system_time.Seconds,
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
}

void fuota_lorawan_on_mcps_confirm(McpsConfirm_t *confirm)
{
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

LmHandlerErrorStatus_t LmHandlerRequestClass(DeviceClass_t new_class)
{
    MibRequestConfirm_t request = {0};
    request.Type = MIB_DEVICE_CLASS;
    request.Param.Class = new_class;

    return LoRaMacMibSetRequestConfirm(&request) == LORAMAC_STATUS_OK
        ? LORAMAC_HANDLER_SUCCESS
        : LORAMAC_HANDLER_ERROR;
}

LmHandlerErrorStatus_t LmHandlerSend(LmHandlerAppData_t *app_data,
                                     LmHandlerMsgTypes_t confirmed)
{
    if (app_data == NULL || (app_data->BufferSize > 0 && app_data->Buffer == NULL)) {
        return LORAMAC_HANDLER_ERROR;
    }

    LoRaMacStatus_t status = lorawan_send_fuota_payload(
        app_data->Port, app_data->Buffer, app_data->BufferSize,
        confirmed == LORAMAC_HANDLER_CONFIRMED_MSG);
    return status == LORAMAC_STATUS_OK
        ? LORAMAC_HANDLER_SUCCESS
        : LORAMAC_HANDLER_ERROR;
}
