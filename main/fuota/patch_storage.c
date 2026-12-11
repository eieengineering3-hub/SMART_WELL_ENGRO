#include "patch_storage.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_partition.h"

#define PATCH_PARTITION_SUBTYPE ((esp_partition_subtype_t)0x82)
#define FLASH_SECTOR_SIZE       0x1000U

static const esp_partition_t *s_patch_partition;
static uint32_t s_prepared_file_size;

esp_err_t patch_storage_init(void)
{
    s_patch_partition = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, PATCH_PARTITION_SUBTYPE, "patch");
    if (s_patch_partition == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    return ESP_OK;
}

bool patch_storage_prepare(uint16_t fragment_count, uint8_t fragment_size,
                           uint8_t padding, uint32_t *file_size)
{
    if (s_patch_partition == NULL || file_size == NULL ||
        fragment_count == 0 || fragment_size == 0) {
        return false;
    }

    uint64_t transfer_size = (uint64_t)fragment_count * fragment_size;
    if (transfer_size <= padding || transfer_size > s_patch_partition->size) {
        return false;
    }

    s_prepared_file_size = (uint32_t)transfer_size - padding;
    *file_size = s_prepared_file_size;
    return true;
}

esp_err_t patch_storage_commit(const void *data, uint32_t size)
{
    if (data == NULL || s_patch_partition == NULL ||
        size == 0 || size != s_prepared_file_size) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t erase_size = (size + FLASH_SECTOR_SIZE - 1U) &
                         ~(FLASH_SECTOR_SIZE - 1U);
    if (erase_size > s_patch_partition->size) {
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t err = esp_partition_erase_range(s_patch_partition, 0, erase_size);
    if (err != ESP_OK) {
        return err;
    }
    uint8_t buffer[1024];
    const uint8_t *source = data;
    uint32_t written = 0;
    while (written < size) {
        size_t chunk_size = size - written;
        if (chunk_size > sizeof(buffer)) {
            chunk_size = sizeof(buffer);
        }
        memcpy(buffer, source + written, chunk_size);
        size_t write_size = (chunk_size + 3U) & ~(size_t)3U;
        if (write_size > chunk_size) {
            memset(buffer + chunk_size, 0xFF, write_size - chunk_size);
        }
        err = esp_partition_write(s_patch_partition, written, buffer, write_size);
        if (err != ESP_OK) {
            return err;
        }
        written += (uint32_t)chunk_size;
    }
    return ESP_OK;
}

static bool patch_storage_range_valid(uint32_t offset, uint32_t size)
{
    return s_patch_partition != NULL &&
           offset <= s_patch_partition->size &&
           size <= s_patch_partition->size - offset;
}

esp_err_t patch_storage_read(uint32_t offset, void *data, uint32_t size)
{
    if (data == NULL || !patch_storage_range_valid(offset, size)) {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_partition_read(s_patch_partition, offset, data, size);
}

esp_err_t patch_storage_write(uint32_t offset, const void *data, uint32_t size)
{
    if (data == NULL || !patch_storage_range_valid(offset, size)) {
        return ESP_ERR_INVALID_ARG;
    }

    return esp_partition_write(s_patch_partition, offset, data, size);
}

const esp_partition_t *patch_storage_partition(void)
{
    return s_patch_partition;
}
