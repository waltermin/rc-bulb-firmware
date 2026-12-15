// repartition.h — one-time move from Tasmota's safeboot layout to two OTA slots.
//
// A bulb that shipped with Tasmota gets this firmware through Tasmota's own upgrade
// path (tools/tasmota_install.sh), which leaves Tasmota's partition table on flash:
//
//   nvs 0x9000 | otadata 0xE000 | safeboot (factory) 0x10000 832K | app0 (ota_0)
//   0xE0000 2880K | fs 0x3B0000 320K
//
// One app slot means DFU2 has nowhere to write. So, once per bulb, this firmware
// replaces that table with the device's own (devices/<device>/partitions.csv,
// embedded in the image at build time): ota_0 keeps app0's offset, so the running
// image stays valid where it is; ota_1 takes the rest of the old app0 and the fs
// area. nvs and otadata keep their offsets, so the bulb's id and config survive. The
// safeboot image is left where it was but no partition points at it any more, so
// nothing boots it again. From then on updates go through DFU2 with the rollback
// guard (dfu2.c), and there is no recovery image.
//
// Ordering, and what every interruption leaves behind:
//   1. erase ota_1's first sector    old table, otadata -> app0: boots this image,
//                                    which retries the migration
//   2. write the new table at 0x8000 THE unprotected step (~100 ms): power loss here
//                                    leaves no valid table and needs a serial cable
//   3. erase otadata                 new table; whatever otadata said, an empty or
//                                    invalid slot falls back to ota_0 = this image
//   4. restart
//
// Runs only when the layout matches what the new table was laid over, and only
// after the bulb has run REPARTITION_DELAY_MS and heard a base station.

#ifndef BULB_REPARTITION_H
#define BULB_REPARTITION_H

#ifdef __cplusplus
extern "C" {
#endif

// Start the migration task if this device carries a table (DEVICE_REPARTITION) and
// the flash holds a layout it can migrate. Otherwise a no-op. Call after
// sniffer_start().
void repartition_start(void);

#ifdef __cplusplus
}
#endif

#endif  // BULB_REPARTITION_H
