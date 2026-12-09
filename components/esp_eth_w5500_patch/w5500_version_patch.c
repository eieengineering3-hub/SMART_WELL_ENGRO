/*
 * W5500 Version Patch
 * 
 * The W5500 chip you have returns version 0x08 instead of 0x04.
 * This is likely a newer chip revision or compatible clone.
 * 
 * Unfortunately, we cannot directly patch the ESP-IDF W5500 driver's version check
 * from user code, as it's compiled into the IDF.
 * 
 * SOLUTION: You need to patch the ESP-IDF source directly.
 * 
 * File to patch: C:\Espressif\frameworks\esp-idf-v5.3.1\components\esp_eth\src\esp_eth_mac_w5500.c
 * 
 * Find this line (around line 826):
 *     if (id != W5500_CHIP_VERSION) {
 *         ESP_LOGE(TAG, "W5500 version mismatched, expected 0x%02x, got 0x%02x", W5500_CHIP_VERSION, id);
 *         return ESP_ERR_INVALID_VERSION;
 *     }
 * 
 * Change to:
 *     if (id != W5500_CHIP_VERSION && id != 0x08) {
 *         ESP_LOGE(TAG, "W5500 version mismatched, expected 0x%02x or 0x08, got 0x%02x", W5500_CHIP_VERSION, id);
 *         return ESP_ERR_INVALID_VERSION;
 *     }
 * 
 * Or simply comment out the version check entirely:
 *     // if (id != W5500_CHIP_VERSION) {
 *     //     ESP_LOGE(TAG, "W5500 version mismatched, expected 0x%02x, got 0x%02x", W5500_CHIP_VERSION, id);
 *     //     return ESP_ERR_INVALID_VERSION;
 *     // }
 * 
 * After patching, run: idf.py fullclean && idf.py build
 */

#include "esp_log.h"

static const char *TAG = "w5500_patch";

void w5500_patch_info(void) {
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "W5500 CHIP VERSION PATCH REQUIRED!");
    ESP_LOGI(TAG, "Your W5500 returns version 0x08, not 0x04");
    ESP_LOGI(TAG, "See w5500_version_patch.c for instructions");
    ESP_LOGI(TAG, "==============================================");
}
