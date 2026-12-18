#pragma once

#include <stdbool.h>
#include "esp_err.h"

/*
 * Initialise the default NVS partition. Call once, before any nvs_open().
 *
 * With CONFIG_NVS_ENCRYPTION (HMAC scheme) the partition is opened encrypted.
 * On the first boot of a confirmed image, existing plaintext entries are
 * copied into encrypted NVS and the HMAC key is burned into the configured
 * eFuse block. While the running OTA image is still pending verification the
 * migration is deferred and NVS stays plaintext, so a rollback to older
 * firmware still finds readable data.
 */
esp_err_t nvs_secure_storage_init(void);

/* True only when the default NVS partition is open with encryption. */
bool nvs_secure_storage_is_encrypted(void);

/* True when encryption is configured but waits for a reboot of a confirmed image. */
bool nvs_secure_storage_migration_pending(void);
