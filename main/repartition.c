// repartition.c — Tasmota safeboot layout -> two OTA slots (see repartition.h).

#include "repartition.h"

#include "config.h"

#if !DEVICE_REPARTITION || defined(CONFIG_IDF_TARGET_ESP8266)

void repartition_start(void) { }

#else

#include <stdbool.h>
#include <stdint.h>
#include <inttypes.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sdkconfig.h"
#include "esp_flash.h"
#include "esp_flash_partitions.h"
#include "esp_image_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "spi_flash_mmap.h"   // SPI_FLASH_SEC_SIZE

#include "sniffer.h"

#if !CONFIG_SPI_FLASH_DANGEROUS_WRITE_ALLOWED
#error "DEVICE_REPARTITION writes the partition table: set CONFIG_SPI_FLASH_DANGEROUS_WRITE_ALLOWED=y"
#endif

static const char *TAG = "repart";

// The device's partition table, as built from devices/<device>/partitions.csv by
// ESP-IDF's partition_table component (main/CMakeLists embeds it): 0xC00 bytes of
// entries + MD5 entry, 0xFF-padded.
extern const uint8_t s_table_start[] asm("_binary_partition_table_bin_start");
extern const uint8_t s_table_end[] asm("_binary_partition_table_bin_end");

// RAM copy: verified once, then written from here (flash writes can't source from
// the flash-mapped rodata the table is embedded in).
static uint8_t s_table[ESP_PARTITION_TABLE_MAX_LEN];

static struct {
    const esp_partition_t *factory;   // Tasmota's safeboot image: erased
    const esp_partition_t *otadata;
    const esp_partition_info_t *ota1; // new table's second slot
} s_plan;

static const esp_partition_info_t *new_entry(uint8_t type, uint8_t subtype) {
    const esp_partition_info_t *t = (const esp_partition_info_t *)s_table;
    for (size_t i = 0; i < ESP_PARTITION_TABLE_MAX_ENTRIES && t[i].magic == ESP_PARTITION_MAGIC; i++) {
        if (t[i].type == type && t[i].subtype == subtype) {
            return &t[i];
        }
    }
    return NULL;
}

static bool same_place(const esp_partition_t *cur, const esp_partition_info_t *e) {
    return cur != NULL && e != NULL && cur->address == e->pos.offset && cur->size == e->pos.size;
}

static bool overlaps(uint32_t a, uint32_t alen, uint32_t b, uint32_t blen) {
    return a < b + blen && b < a + alen;
}

// Fill s_plan if the flash holds a layout this image can migrate. Silent when the
// layout is not a single-slot safeboot one (nothing to do); logs why otherwise.
static bool make_plan(void) {
    const esp_partition_t *factory = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL);
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (factory == NULL || running == NULL || esp_ota_get_app_partition_count() != 1) {
        return false;
    }
    ESP_LOGW(TAG, "single-slot layout: factory '%s' @0x%" PRIx32 ", running '%s' @0x%" PRIx32,
             factory->label, factory->address, running->label, running->address);

    if ((size_t)(s_table_end - s_table_start) != sizeof(s_table)) {
        ESP_LOGE(TAG, "embedded table is %u bytes, expected %u; not migrating",
                 (unsigned)(s_table_end - s_table_start), (unsigned)sizeof(s_table));
        return false;
    }
    memcpy(s_table, s_table_start, sizeof(s_table));
    int n = 0;
    if (esp_partition_table_verify((const esp_partition_info_t *)s_table, true, &n) != ESP_OK) {
        ESP_LOGE(TAG, "embedded table fails verification; not migrating");
        return false;
    }

    const esp_partition_info_t *ota0 = new_entry(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0);
    const esp_partition_info_t *ota1 = new_entry(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1);
    const esp_partition_t *nvs = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, NULL);
    const esp_partition_t *otadata = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
    if (ota0 == NULL || ota1 == NULL ||
        new_entry(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY) != NULL) {
        ESP_LOGE(TAG, "embedded table is not a two-slot table without factory; not migrating");
        return false;
    }
    if (!same_place(nvs, new_entry(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS)) ||
        !same_place(otadata, new_entry(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA))) {
        ESP_LOGE(TAG, "nvs/otadata would move; not migrating");
        return false;
    }
    if (running->subtype != ESP_PARTITION_SUBTYPE_APP_OTA_0 || running->address != ota0->pos.offset) {
        ESP_LOGE(TAG, "running image is not where the new ota_0 starts (0x%" PRIx32 "); not migrating",
                 ota0->pos.offset);
        return false;
    }

    esp_image_metadata_t md = {0};
    const esp_partition_pos_t pos = {.offset = running->address, .size = running->size};
    if (esp_image_get_metadata(&pos, &md) != ESP_OK || md.image_len == 0 ||
        md.image_len > ota0->pos.size) {
        ESP_LOGE(TAG, "running image (%" PRIu32 " bytes) does not fit the new ota_0 (%" PRIu32 "); not migrating",
                 md.image_len, ota0->pos.size);
        return false;
    }

    // Nothing the new table holds besides ota_0 may cover the running image, and
    // everything must fit the chip.
    uint32_t chip_size = 0;
    esp_flash_get_size(NULL, &chip_size);
    const esp_partition_info_t *t = (const esp_partition_info_t *)s_table;
    for (size_t i = 0; i < ESP_PARTITION_TABLE_MAX_ENTRIES && t[i].magic == ESP_PARTITION_MAGIC; i++) {
        if (t[i].pos.offset + t[i].pos.size > chip_size ||
            (&t[i] != ota0 && overlaps(t[i].pos.offset, t[i].pos.size, running->address, md.image_len))) {
            ESP_LOGE(TAG, "new '%.16s' collides with the running image or the chip end; not migrating",
                     (const char *)t[i].label);
            return false;
        }
    }

    s_plan.factory = factory;
    s_plan.otadata = otadata;
    s_plan.ota1 = ota1;
    ESP_LOGW(TAG, "will migrate: image %" PRIu32 " bytes stays as ota_0, ota_1 @0x%" PRIx32
                  " (%" PRIu32 " KB), factory image erased",
             md.image_len, ota1->pos.offset, ota1->pos.size / 1024);
    return true;
}

// Erase + write + read back the table sector; true when the flash holds s_table.
static bool write_table(void) {
    static uint8_t probe[ESP_PARTITION_TABLE_MAX_LEN];
    if (esp_flash_erase_region(NULL, CONFIG_PARTITION_TABLE_OFFSET, SPI_FLASH_SEC_SIZE) != ESP_OK) {
        return false;
    }
    if (esp_flash_write(NULL, s_table, CONFIG_PARTITION_TABLE_OFFSET, sizeof(s_table)) != ESP_OK) {
        return false;
    }
    return esp_flash_read(NULL, probe, CONFIG_PARTITION_TABLE_OFFSET, sizeof(probe)) == ESP_OK &&
           memcmp(probe, s_table, sizeof(s_table)) == 0;
}

static void repartition_task(void *arg) {
    (void)arg;
    while (!sniffer_heard_base_station() ||
           esp_timer_get_time() < (int64_t)REPARTITION_DELAY_MS * 1000) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGW(TAG, "migrating to two OTA slots");

    // 1. The safeboot image. Interrupted: the old table still boots this image.
    esp_err_t err = esp_partition_erase_range(s_plan.factory, 0, s_plan.factory->size);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "erasing the factory image failed (%s); retrying next boot", esp_err_to_name(err));
        vTaskDelete(NULL);
    }
    // 2. ota_1 must not start with anything that looks like an image header: the
    //    bootloader may be pointed at it by stale otadata after step 3.
    err = esp_flash_erase_region(NULL, s_plan.ota1->pos.offset, SPI_FLASH_SEC_SIZE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "erasing ota_1's header failed (%s); retrying next boot", esp_err_to_name(err));
        vTaskDelete(NULL);
    }
    // 3. The table. Once its sector is erased, only a verified rewrite makes the
    //    bulb bootable again, so keep running (lights on) and retrying until then.
    ESP_LOGW(TAG, "writing the partition table at 0x%x", CONFIG_PARTITION_TABLE_OFFSET);
    while (!write_table()) {
        ESP_LOGE(TAG, "partition table write did not verify; retrying (do not power off)");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    // 4. With no factory image and otadata blank the bootloader boots ota_0, which
    //    is this image. Interrupted: stale otadata selects ota_0 (odd seq) or the
    //    erased ota_1 (even), whose bad header makes the bootloader fall back to ota_0.
    err = esp_partition_erase_range(s_plan.otadata, 0, s_plan.otadata->size);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "erasing otadata failed (%s); the bootloader falls back to ota_0",
                 esp_err_to_name(err));
    }
    ESP_LOGW(TAG, "migrated; restarting into the two-slot layout");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

void repartition_start(void) {
    if (!make_plan()) {
        return;
    }
    ESP_LOGW(TAG, "migration waits for a base-station frame and %d s of uptime",
             REPARTITION_DELAY_MS / 1000);
    xTaskCreate(repartition_task, "repart", 4096, NULL, 2, NULL);
}

#endif  // DEVICE_REPARTITION
