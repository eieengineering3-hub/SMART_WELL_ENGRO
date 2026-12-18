/*
 * Default NVS partition bring-up with HMAC-based NVS encryption.
 *
 * Boot decision (CONFIG_NVS_ENCRYPTION=y):
 *
 *   eFuse block holds another key          -> plaintext, encryption unavailable
 *   HMAC key burned, no plaintext entries  -> encrypted
 *   image pending OTA verification         -> plaintext, migration deferred
 *   no plaintext entries (blank NVS)       -> encrypted (burns HMAC key)
 *   plaintext entries present              -> migrate: copy, erase, encrypt, restore
 *
 * "Plaintext entries present" is decided by reading the raw partition: page
 * headers and the entry-state bitmap are never encrypted, and a written entry
 * whose plaintext CRC32 matches can only be an unencrypted entry. The probe
 * never mounts NVS, because mounting with the wrong mode erases every entry
 * whose CRC fails.
 */
#include "nvs_secure.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#if CONFIG_NVS_ENCRYPTION
#include "esp_efuse.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"

#if !CONFIG_NVS_SEC_KEY_PROTECT_USING_HMAC
#error "This firmware expects the HMAC NVS key protection scheme"
#endif
#endif

static const char *TAG = "NVS_SEC";

static bool s_encrypted;
static bool s_migration_pending;

static esp_err_t init_plaintext(void)
{
    esp_err_t err = nvs_flash_init_partition(NVS_DEFAULT_PART_NAME);
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS unusable (%s); erasing", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) err = nvs_flash_init_partition(NVS_DEFAULT_PART_NAME);
    }
    s_encrypted = false;
    return err;
}

#if CONFIG_NVS_ENCRYPTION

/* On-flash layout of an NVS page (nvs_flash/private_include/nvs_constants.h). */
#define NVS_RAW_PAGE_SIZE           4096U
#define NVS_RAW_ENTRY_SIZE          32U
#define NVS_RAW_ENTRY_COUNT         126U
#define NVS_RAW_ENTRY_TABLE_OFFSET  32U
#define NVS_RAW_ENTRY_DATA_OFFSET   64U
#define NVS_RAW_PAGE_ACTIVE         0xFFFFFFFEU
#define NVS_RAW_PAGE_FULL           0xFFFFFFFCU
#define NVS_RAW_PAGE_FREEING        0xFFFFFFF8U
#define NVS_RAW_ENTRY_WRITTEN       0x2U

#define NVS_HMAC_KEY_BLOCK \
    ((esp_efuse_block_t)(EFUSE_BLK_KEY0 + CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID))

typedef struct nvs_snapshot_entry {
    struct nvs_snapshot_entry *next;
    char ns[NVS_NS_NAME_MAX_SIZE];
    char key[NVS_KEY_NAME_MAX_SIZE];
    nvs_type_t type;
    size_t size;
    uint8_t value[];
} nvs_snapshot_entry_t;

static void secure_zero(void *buffer, size_t size)
{
    volatile uint8_t *p = (volatile uint8_t *)buffer;
    while (size--) *p++ = 0;
}

static esp_err_t init_encrypted(void)
{
    /* nvs_flash_init() burns the HMAC key on first use, then mounts encrypted. */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Encrypted NVS unusable (%s); erasing", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) err = nvs_flash_init();
    }
    s_encrypted = (err == ESP_OK);
    return err;
}

static bool running_image_pending_verify(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running == NULL || esp_ota_get_state_partition(running, &state) != ESP_OK) {
        return false;  /* factory image or no otadata: nothing to roll back to */
    }
    return state == ESP_OTA_IMG_PENDING_VERIFY || state == ESP_OTA_IMG_NEW;
}

static esp_err_t plaintext_entries_present(bool *present)
{
    *present = false;
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, NVS_DEFAULT_PART_NAME);
    if (part == NULL) return ESP_ERR_NOT_FOUND;

    uint8_t *page = malloc(NVS_RAW_PAGE_SIZE);
    if (page == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = ESP_OK;
    for (uint32_t offset = 0;
         offset + NVS_RAW_PAGE_SIZE <= part->size && !*present;
         offset += NVS_RAW_PAGE_SIZE) {
        err = esp_partition_read_raw(part, offset, page, NVS_RAW_PAGE_SIZE);
        if (err != ESP_OK) break;

        uint32_t page_state;
        memcpy(&page_state, page, sizeof(page_state));
        if (page_state != NVS_RAW_PAGE_ACTIVE && page_state != NVS_RAW_PAGE_FULL &&
            page_state != NVS_RAW_PAGE_FREEING) {
            continue;
        }

        for (uint32_t i = 0; i < NVS_RAW_ENTRY_COUNT; i++) {
            uint32_t bitmap_word;
            memcpy(&bitmap_word,
                   page + NVS_RAW_ENTRY_TABLE_OFFSET + (i / 16U) * sizeof(uint32_t),
                   sizeof(bitmap_word));
            if (((bitmap_word >> ((i % 16U) * 2U)) & 0x3U) != NVS_RAW_ENTRY_WRITTEN) {
                continue;
            }
            /* Item: nsIndex, type, span, chunkIndex, crc32, key[16], data[8]. */
            const uint8_t *item = page + NVS_RAW_ENTRY_DATA_OFFSET + i * NVS_RAW_ENTRY_SIZE;
            uint32_t stored_crc;
            memcpy(&stored_crc, item + 4, sizeof(stored_crc));
            uint32_t crc = esp_rom_crc32_le(0xFFFFFFFFU, item, 4);
            crc = esp_rom_crc32_le(crc, item + 8, 24);
            if (crc == stored_crc) {
                *present = true;
                break;
            }
        }
    }

    secure_zero(page, NVS_RAW_PAGE_SIZE);
    free(page);
    return err;
}

static void snapshot_free(nvs_snapshot_entry_t *list)
{
    while (list != NULL) {
        nvs_snapshot_entry_t *next = list->next;
        secure_zero(list, sizeof(*list) + list->size);
        free(list);
        list = next;
    }
}

static size_t integer_size(nvs_type_t type)
{
    switch (type) {
    case NVS_TYPE_U8:  case NVS_TYPE_I8:  return 1;
    case NVS_TYPE_U16: case NVS_TYPE_I16: return 2;
    case NVS_TYPE_U32: case NVS_TYPE_I32: return 4;
    case NVS_TYPE_U64: case NVS_TYPE_I64: return 8;
    default: return 0;
    }
}

static esp_err_t read_integer(nvs_handle_t h, const char *key, nvs_type_t type, void *out)
{
    switch (type) {
    case NVS_TYPE_U8:  return nvs_get_u8(h, key, out);
    case NVS_TYPE_I8:  return nvs_get_i8(h, key, out);
    case NVS_TYPE_U16: return nvs_get_u16(h, key, out);
    case NVS_TYPE_I16: return nvs_get_i16(h, key, out);
    case NVS_TYPE_U32: return nvs_get_u32(h, key, out);
    case NVS_TYPE_I32: return nvs_get_i32(h, key, out);
    case NVS_TYPE_U64: return nvs_get_u64(h, key, out);
    case NVS_TYPE_I64: return nvs_get_i64(h, key, out);
    default: return ESP_ERR_NVS_TYPE_MISMATCH;
    }
}

static esp_err_t write_entry(nvs_handle_t h, const nvs_snapshot_entry_t *e)
{
    const void *v = e->value;
    switch (e->type) {
    case NVS_TYPE_U8:  return nvs_set_u8(h, e->key, *(const uint8_t *)v);
    case NVS_TYPE_I8:  return nvs_set_i8(h, e->key, *(const int8_t *)v);
    case NVS_TYPE_U16: { uint16_t x; memcpy(&x, v, sizeof(x)); return nvs_set_u16(h, e->key, x); }
    case NVS_TYPE_I16: { int16_t x;  memcpy(&x, v, sizeof(x)); return nvs_set_i16(h, e->key, x); }
    case NVS_TYPE_U32: { uint32_t x; memcpy(&x, v, sizeof(x)); return nvs_set_u32(h, e->key, x); }
    case NVS_TYPE_I32: { int32_t x;  memcpy(&x, v, sizeof(x)); return nvs_set_i32(h, e->key, x); }
    case NVS_TYPE_U64: { uint64_t x; memcpy(&x, v, sizeof(x)); return nvs_set_u64(h, e->key, x); }
    case NVS_TYPE_I64: { int64_t x;  memcpy(&x, v, sizeof(x)); return nvs_set_i64(h, e->key, x); }
    case NVS_TYPE_STR:  return nvs_set_str(h, e->key, (const char *)v);
    case NVS_TYPE_BLOB: return nvs_set_blob(h, e->key, v, e->size);
    default: return ESP_ERR_NVS_TYPE_MISMATCH;
    }
}

static esp_err_t snapshot_one(const nvs_entry_info_t *info, nvs_snapshot_entry_t **out)
{
    *out = NULL;
    nvs_handle_t h;
    esp_err_t err = nvs_open(info->namespace_name, NVS_READONLY, &h);
    if (err != ESP_OK) return err;

    size_t size = integer_size(info->type);
    if (info->type == NVS_TYPE_STR) {
        err = nvs_get_str(h, info->key, NULL, &size);
    } else if (info->type == NVS_TYPE_BLOB) {
        err = nvs_get_blob(h, info->key, NULL, &size);
    } else if (size == 0) {
        err = ESP_ERR_NVS_TYPE_MISMATCH;
    }

    nvs_snapshot_entry_t *e = NULL;
    if (err == ESP_OK) {
        e = calloc(1, sizeof(*e) + size);
        if (e == NULL) err = ESP_ERR_NO_MEM;
    }
    if (err == ESP_OK) {
        strlcpy(e->ns, info->namespace_name, sizeof(e->ns));
        strlcpy(e->key, info->key, sizeof(e->key));
        e->type = info->type;
        e->size = size;
        if (info->type == NVS_TYPE_STR) {
            err = nvs_get_str(h, info->key, (char *)e->value, &e->size);
        } else if (info->type == NVS_TYPE_BLOB) {
            err = nvs_get_blob(h, info->key, e->value, &e->size);
        } else {
            err = read_integer(h, info->key, info->type, e->value);
        }
    }
    nvs_close(h);

    if (err != ESP_OK) {
        snapshot_free(e);
        return err;
    }
    *out = e;
    return ESP_OK;
}

static esp_err_t snapshot_take(nvs_snapshot_entry_t **list_out, size_t *count_out)
{
    *list_out = NULL;
    *count_out = 0;
    nvs_snapshot_entry_t **tail = list_out;

    nvs_iterator_t it = NULL;
    esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, NULL, NVS_TYPE_ANY, &it);
    while (err == ESP_OK) {
        nvs_entry_info_t info;
        err = nvs_entry_info(it, &info);
        if (err != ESP_OK) break;

        nvs_snapshot_entry_t *e;
        err = snapshot_one(&info, &e);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Cannot read %s/%s: %s", info.namespace_name, info.key,
                     esp_err_to_name(err));
            break;
        }
        *tail = e;
        tail = &e->next;
        (*count_out)++;
        err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    return err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err;
}

static size_t snapshot_restore(const nvs_snapshot_entry_t *list)
{
    size_t failures = 0;
    for (const nvs_snapshot_entry_t *e = list; e != NULL; e = e->next) {
        nvs_handle_t h;
        esp_err_t err = nvs_open(e->ns, NVS_READWRITE, &h);
        if (err == ESP_OK) {
            err = write_entry(h, e);
            if (err == ESP_OK) err = nvs_commit(h);
            nvs_close(h);
        }
        if (err != ESP_OK) {
            failures++;
            ESP_LOGE(TAG, "Cannot restore %s/%s: %s", e->ns, e->key, esp_err_to_name(err));
        }
    }
    return failures;
}

static esp_err_t migrate_to_encrypted(void)
{
    esp_err_t err = init_plaintext();
    if (err != ESP_OK) return err;

    nvs_snapshot_entry_t *snapshot = NULL;
    size_t count = 0;
    err = snapshot_take(&snapshot, &count);
    if (err != ESP_OK) {
        snapshot_free(snapshot);
        ESP_LOGE(TAG, "NVS snapshot failed (%s); staying plaintext this boot",
                 esp_err_to_name(err));
        s_migration_pending = true;
        return ESP_OK;
    }

    ESP_LOGW(TAG, "Encrypting NVS: moving %u entries (do not remove power)",
             (unsigned)count);
    err = nvs_flash_deinit();
    if (err == ESP_OK) err = nvs_flash_erase();
    if (err == ESP_OK) err = init_encrypted();

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Encrypted NVS init failed (%s); restoring plaintext NVS",
                 esp_err_to_name(err));
        nvs_flash_deinit();
        esp_err_t plain_err = init_plaintext();
        if (plain_err == ESP_OK) snapshot_restore(snapshot);
        snapshot_free(snapshot);
        s_migration_pending = true;
        return plain_err;
    }

    size_t failures = snapshot_restore(snapshot);
    snapshot_free(snapshot);
    if (failures != 0) {
        ESP_LOGE(TAG, "NVS encrypted; %u of %u entries could not be restored",
                 (unsigned)failures, (unsigned)count);
    } else {
        ESP_LOGI(TAG, "NVS encrypted; %u entries migrated", (unsigned)count);
    }
    return ESP_OK;
}

#endif /* CONFIG_NVS_ENCRYPTION */

esp_err_t nvs_secure_storage_init(void)
{
    s_migration_pending = false;
#if !CONFIG_NVS_ENCRYPTION
    return init_plaintext();
#else
    const esp_efuse_block_t block = NVS_HMAC_KEY_BLOCK;
    const bool key_present =
        esp_efuse_get_key_purpose(block) == ESP_EFUSE_KEY_PURPOSE_HMAC_UP;
    if (!key_present && !esp_efuse_key_block_unused(block)) {
        ESP_LOGE(TAG, "eFuse KEY%d holds a different key; NVS stays unencrypted",
                 CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID);
        return init_plaintext();
    }

    bool plaintext = false;
    esp_err_t err = plaintext_entries_present(&plaintext);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS probe failed: %s", esp_err_to_name(err));
        return err;
    }

    if (key_present && !plaintext) {
        return init_encrypted();
    }
    if (running_image_pending_verify()) {
        ESP_LOGW(TAG, "Image pending verification; NVS encryption deferred to "
                      "the next boot after the image is confirmed");
        s_migration_pending = true;
        return init_plaintext();
    }
    if (!plaintext) {
        ESP_LOGW(TAG, "Blank NVS; burning HMAC key into eFuse KEY%d",
                 CONFIG_NVS_SEC_HMAC_EFUSE_KEY_ID);
        return init_encrypted();
    }
    return migrate_to_encrypted();
#endif
}

bool nvs_secure_storage_is_encrypted(void)
{
    return s_encrypted;
}

bool nvs_secure_storage_migration_pending(void)
{
    return s_migration_pending;
}
