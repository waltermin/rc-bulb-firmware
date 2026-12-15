// repartition.c — Tasmota safeboot layout -> two OTA slots (see repartition.h).

#include "repartition.h"

#include "config.h"

#if !DEVICE_REPARTITION

void repartition_start(void) { }

#else

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "sdkconfig.h"
#include "esp_flash.h"
#include "esp_flash_partitions.h"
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
// ESP-IDF's partition_table component (main/CMakeLists embeds it). The build has
// already checked it: no overlaps, fits the flash, and this image fits ota_0.
extern const uint8_t table_bin_start[] asm("_binary_partition_table_bin_start");
extern const uint8_t table_bin_end[] asm("_binary_partition_table_bin_end");

static const esp_partition_t *s_otadata;
static uint32_t s_ota1_offset;

// Entry of the embedded table with this type/subtype, or NULL.
static const esp_partition_info_t *new_entry(uint8_t type, uint8_t subtype) {
    const esp_partition_info_t *t = (const esp_partition_info_t *)table_bin_start;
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

// True if the flash holds a single-slot safeboot layout the embedded table can
// replace in place. Silent when there is nothing to migrate; logs why otherwise.
static bool can_migrate(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, NULL) == NULL ||
        esp_ota_get_app_partition_count() != 1 || running == NULL) {
        return false;
    }
    const esp_partition_info_t *ota0 = new_entry(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0);
    const esp_partition_info_t *ota1 = new_entry(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1);
    s_otadata = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
    const esp_partition_t *nvs = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, NULL);
    if (ota0 == NULL || ota1 == NULL ||
        running->subtype != ESP_PARTITION_SUBTYPE_APP_OTA_0 || running->address != ota0->pos.offset ||
        !same_place(nvs, new_entry(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS)) ||
        !same_place(s_otadata, new_entry(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA))) {
        ESP_LOGE(TAG, "single-slot layout, but not the one partitions.csv was laid over; not migrating");
        return false;
    }
    s_ota1_offset = ota1->pos.offset;
    return true;
}

// Erase + write + read back the table sector; true when the flash holds the table.
// Writes from a RAM copy, so the sector is rewritten as fast as possible once erased.
static bool write_table(const uint8_t *table, uint8_t *probe, size_t len) {
    return esp_flash_erase_region(NULL, CONFIG_PARTITION_TABLE_OFFSET, SPI_FLASH_SEC_SIZE) == ESP_OK &&
           esp_flash_write(NULL, table, CONFIG_PARTITION_TABLE_OFFSET, len) == ESP_OK &&
           esp_flash_read(NULL, probe, CONFIG_PARTITION_TABLE_OFFSET, len) == ESP_OK &&
           memcmp(probe, table, len) == 0;
}

static void repartition_task(void *arg) {
    (void)arg;
    while (!sniffer_heard_base_station() ||
           esp_timer_get_time() < (int64_t)REPARTITION_DELAY_MS * 1000) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    const size_t len = (size_t)(table_bin_end - table_bin_start);
    uint8_t *table = malloc(len);
    uint8_t *probe = malloc(len);
    if (table == NULL || probe == NULL) {
        ESP_LOGE(TAG, "out of memory; retrying next boot");
        free(table);
        free(probe);
        vTaskDelete(NULL);
    }
    memcpy(table, table_bin_start, len);
    ESP_LOGW(TAG, "migrating to two OTA slots");

    // 1. ota_1 must not start with anything that looks like an image header: the
    //    bootloader may be pointed at it by stale otadata after step 2.
    //    Interrupted: the old table still boots this image.
    esp_err_t err = esp_flash_erase_region(NULL, s_ota1_offset, SPI_FLASH_SEC_SIZE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "erasing ota_1's header failed (%s); retrying next boot", esp_err_to_name(err));
        free(table);
        free(probe);
        vTaskDelete(NULL);
    }
    // 2. The table. Once its sector is erased, only a verified rewrite makes the
    //    bulb bootable again, so keep running (lights on) and retrying until then.
    ESP_LOGW(TAG, "writing the partition table at 0x%x", CONFIG_PARTITION_TABLE_OFFSET);
    while (!write_table(table, probe, len)) {
        ESP_LOGE(TAG, "partition table write did not verify; retrying (do not power off)");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    // 3. With no factory partition and otadata blank the bootloader boots ota_0,
    //    which is this image. Interrupted: stale otadata selects ota_0 (odd seq) or
    //    the erased ota_1 (even), whose bad header makes the bootloader fall back to
    //    ota_0.
    err = esp_partition_erase_range(s_otadata, 0, s_otadata->size);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "erasing otadata failed (%s); the bootloader falls back to ota_0",
                 esp_err_to_name(err));
    }
    ESP_LOGW(TAG, "migrated; restarting into the two-slot layout");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

void repartition_start(void) {
    if (!can_migrate()) {
        return;
    }
    ESP_LOGW(TAG, "Tasmota layout: migrating once a base station is heard and %d s have passed",
             REPARTITION_DELAY_MS / 1000);
    xTaskCreate(repartition_task, "repart", 3072, NULL, 2, NULL);
}

#endif  // DEVICE_REPARTITION
