#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_partition.h"

esp_err_t patch_storage_init(void);
bool patch_storage_prepare(uint16_t fragment_count, uint8_t fragment_size,
                           uint8_t padding, uint32_t *file_size);
esp_err_t patch_storage_commit(const void *data, uint32_t size);
esp_err_t patch_storage_read(uint32_t offset, void *data, uint32_t size);
esp_err_t patch_storage_write(uint32_t offset, const void *data, uint32_t size);
const esp_partition_t *patch_storage_partition(void);
