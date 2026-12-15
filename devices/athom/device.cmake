# The Athom / IoTorero 12 W RGBCW E27 bulb (LB01-12W-E27 family): ESP32-C3, five
# direct LED strings, built with ESP-IDF v6. See devices/bulb/device.cmake for what
# each setting means.
#
# A sealed bulb is first installed over the air from whatever it shipped with, and
# that firmware's bootloader stays on flash:
#   * Tasmota (safeboot layout: factory safeboot + one app slot): tools/tasmota_install.sh
#     puts this image into the app slot; on its first healthy boot main/repartition.c
#     rewrites the table to devices/athom/partitions.csv (two slots, safeboot erased).
#   * ESPHome (two app slots already): tools/esphome_ota_upload.py; its table stays.
# Either way, every later update is DFU2 with the rollback guard (dfu2.c).
set(DEVICE_TARGET  esp32c3)
set(DEVICE_PROJECT athom-firmware)
set(DEVICE_TYPE    0x04)
set(DEVICE_VARIANT ATHOM_RGBCW)
# No calibration for this bulb yet: 0x07 LemtoneUpdate is parsed but not acted on.
set(DEVICE_LEMTONE 0)
# Confirm a freshly installed image only after it has also heard a well-formed frame
# from a base station, not just after surviving DFU_BOOT_VALIDATE_MS. Until then a
# few power cycles (or one, where the bootloader has native rollback) revert it.
set(DEVICE_VALIDATE_ON_RX 1)
# Carry partitions.csv in the image and migrate a Tasmota safeboot layout to it.
set(DEVICE_REPARTITION 1)
