# bulb-firmware

A minimal, ground-up firmware for the RC lights, built from one tree for every
device:

| device | hardware | SDK | DFU2 `device_type` |
|---|---|---|---|
| `bulb`  | KAUF RGBWW bulb, ESP8266 (5 direct LED strings) | ESP8266_RTOS_SDK | `0x01` |
| `panel` | panel light, ESP32-C3 (RGB direct + tunable-white driver IC) | ESP-IDF v6 | `0x03` |
| `athom` | Athom 12 W RGBCW E27 bulb, ESP32-C3 (5 direct strings, power-budgeted) | ESP-IDF v6 | `0x04` |

(`0x02` is the relay switch, a separate firmware.) It replaces the stock ESPHome
stack with a small, purpose-built control path:

- **Instant default color** — the LEDs are driven to a configurable RGBWW value
  as the first action in `app_main`, before any radio is powered.
- **Broadcast control** — the bulb listens in **promiscuous mode** for 802.11
  beacons carrying a vendor-specific IE (OUI `52 43 68`). The first payload byte
  after the OUI is a **packet tag** selecting the format that follows:
  `0x01` **LightUpdate** holds up to 11 `BulbEntry` records with `u8` channels;
  `0x02` **PreciseLightUpdate** targets one bulb with `f32` channels. Either way
  the bulb applies the color whose `bulb_id` matches its own NVS-provisioned id.
- **Fallback** — if no entry addressed to this bulb arrives within
  `FALLBACK_TIMEOUT_MS` (default 15 s), it reverts to the startup default.
- **DFU2 / OTA (pull-based)** — a `0x05 Dfu2Request` beacon advertises an update
  for a bulb-id range (with AP creds, an update-server IP/port, and a target build
  id). A bulb in range whose own build id differs joins the AP, connects **out** to
  the server, pulls the image into its inactive OTA slot, and reboots (see *DFU2*
  below).

## Hardware

Pin tables live in `main/variants/` (one header per board). The bulb:

| Channel | GPIO |
|---------|------|
| Red     | 4    |
| Green   | 12   |
| Blue    | 14   |
| Cold White | 5 |
| Warm White | 13 |

PWM is driven by a custom software engine (`pwm_output.*` + `pwm_schedule.*`) on
the Wi-Fi WDEV/TSF0 timer at NMI level — the same timer the stock SDK PWM uses,
which is why it is glitch-free. Each channel gets its own duty, phase, and PWM
rate: the schedule is counted in 1 µs ticks (one tick == one TSF microsecond, so
periods are powers of two — `2^n µs`, `1000000/2^n` Hz — and all channels are
harmonics that stack into one repeatable edge table walked by an IRAM-resident ISR
paced against the free-running TSF counter). On the panel the same engine runs on
the C3's systimer at interrupt priority 4 (`main/port/esp32c3/`) for R/G/B, and `pwm_mix.c`
turns the protocol's CW/WW into the driver IC's CCT/DIM inputs, which run on the C3's LEDC
hardware PWM (`port/pwm_hw.h`, `port/esp32c3/pwm_hw_ledc.c`): a fixed 3906.25 Hz carrier at
12-bit duty. Capped at 80 % duty, gamma 2.8; the
default rate is ~977 Hz (`2^10` µs) — all configurable in `main/config.h`. (A brief
static color shows at boot; real modulation begins once the radio — hence the TSF
timer — is up, via `pwm_output_start_after_radio()`.)

## Layout

```
CMakeLists.txt    one project; -DDEVICE=<name> picks devices/<name>/
build.ps1 / build.sh   build one device into build-<device>/ (sdkconfig.<device>)
devices/
  bulb/   device.cmake (target, project name, DFU2 device type, variant, Lemtone)
          sdkconfig.defaults, partitions.csv
  panel/  same, for the ESP32-C3 panel
main/             shared by every device
  config.h        tunables (#defines)
  app_main.c      startup ordering + wiring
  pwm_output.*    PWM engine (curve + max_power, edge ISR, GPIO)
  pwm_schedule.*  pure per-channel duty/phase/period -> edge-table compiler
  pwm_mix.*       logical R G B WW CW -> the board's physical channels
  bulb_config.*   NVS-backed config store (id, defaults, ...)
  sniffer.*       promiscuous RX -> parser -> controller (+ build-id gate for DFU2)
  protocol.*      pure, host-testable frame/packet parser
  controller.*    applies colors, fallback timer, DFU2 trigger
  dfu2.*          STA connect + TCP OTA CLIENT (pull) + rollback guard
  selftest.*      on-device Lemtone self-test (BULB_SELFTEST=1 builds only)
  variants/       board pin tables, selected by the device
  port/           chip seams: pwm_timer.h (timer backend), sdk_compat.h
    esp8266/      Wi-Fi WDEV/TSF0 timer backend (NMI)
    esp32c3/      systimer backend (priority-4 interrupt)
lemtone/          Lemtone solver (linked only for devices with DEVICE_LEMTONE)
test/             host unit tests (protocol, PWM schedule)
tools/            dfu2_server.py, provision_id.py, monitor/tail, self-test watcher,
                  dfu1_* (legacy push-DFU tools for old bulbs)
```

## Build & flash

One command per device; each builds into its own `build-<device>/`:

```powershell
.\build.ps1 -Device bulb    # -> build-bulb/bulb-firmware.bin   (ESP8266_RTOS_SDK)
.\build.ps1 -Device panel   # -> build-panel/panel-firmware.bin (ESP-IDF v6)
```

(`./build.sh bulb` / `./build.sh panel` on Linux/macOS; for the panel, export
ESP-IDF v6 first.) Under the hood it is one CMake project:
`-DDEVICE=<name>` selects `devices/<name>/`, whose `device.cmake` sets the SDK
target, project name, DFU2 device type, board variant and whether Lemtone is
linked; `sdkconfig.<device>` is seeded from that device's `sdkconfig.defaults`.

**Bulb** — needs ESP8266_RTOS_SDK (`$ESP8266_SDK_PATH`, else `../ESP8266_RTOS_SDK`),
the xtensa-lx106 toolchain, CMake, Ninja, and Python (with the SDK's
`requirements.txt`, incl. `setuptools` for `pkg_resources`). A clean build is
~475 KB, about 50 % of the 960 KB OTA slot. Flash the images over serial the
first time (offsets from `devices/bulb/partitions.csv`):

```sh
esptool.py --chip esp8266 -p <PORT> write_flash --flash_mode dout --flash_size 4MB \
  0x0     build-bulb/bootloader/bootloader.bin \
  0x8000  build-bulb/partition_table/partition-table.bin \
  0xd000  build-bulb/ota_data_initial.bin \
  0x10000 build-bulb/bulb-firmware.bin
```

Build-environment notes (Windows / CMake 4.x):
1. The SDK's kconfig init insists on an `mconf-idf` executable on `PATH` (or a
   native host gcc). `menuconfig` is not used by a normal build — a plain build
   generates config via `confgen.py` — so `.stubbin/mconf-idf.exe` (a trivial
   stub) satisfies the check. See `.stubbin/README.md`.
2. `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` lets CMake 4.x configure the SDK's older
   submodules (mbedtls etc.) whose `cmake_minimum_required` predates 3.5.

**Panel** — needs ESP-IDF v6 with the riscv32 toolchain. `build.ps1` activates it
from `$env:RC_IDF_ACTIVATE`, else the ESP-IDF Installation Manager profile
(`C:\Espressif\tools\Microsoft.v6*.PowerShell_profile.ps1`), else
`C:\esp\v6*\esp-idf\export.ps1`. A clean build is ~835 KB, 44 % of its 1.9 MB
slot. Flash with `idf.py -B build-panel -p <PORT> flash` (after activating IDF), or
esptool with `build-panel/flash_args`.

**Athom** — same toolchain as the panel (`./build.sh athom`); tested with ESP-IDF v6.1.1.
A clean build is ~870 KB. The bulb is sealed, so the first install goes over the air
from whatever it shipped with. That firmware's bootloader stays on flash; the app
finds its partitions by type, so it runs under either:

- **Tasmota** (IoTorero bulbs ship Tasmota 15.x; safeboot layout: factory safeboot
  image + one 2.8 MB app slot): `bash tools/tasmota_install.sh build-athom/athom-firmware.bin <host>`.
  It does what Tasmota's upgrade page does: `/u4?u4=fct` reboots into safeboot, then
  `/u2` uploads into the app slot. The bulb's setup hotspot (`192.168.4.1`) works;
  it doesn't need to be on your Wi-Fi. Once the image has run 30 s and heard a base
  station, `main/repartition.c` moves the bulb to two OTA slots, once: it writes
  `devices/athom/partitions.csv` (embedded in the image) over Tasmota's table and
  reboots. ota_0 keeps app0's offset, so the running image stays where it is, and
  nvs keeps its offset, so the id survives. Writing the table takes about 100 ms.
  Losing power during that write needs a serial cable; any other interruption
  retries on the next boot. After that no partition points at Tasmota's safeboot
  image, so nothing boots it, and the bulb updates like the others, through DFU2.
- **ESPHome** (two app slots): `python3 tools/esphome_ota_upload.py <bulb-ip> build-athom/athom-firmware.bin`
  (native ESPHome OTA, port 3232), or the *OTA Update* form at `http://<bulb-ip>/`.
  ESPHome's table stays and is not migrated. Later updates go through DFU2.

Recovery works the way it does on the other devices: two app slots plus the rollback
guard. A new image has to run for 20 s and also hear a base-station frame
(`DEVICE_VALIDATE_ON_RX`) before it confirms itself. Until then each boot counts, and
after 3 unconfirmed boots the app points the bootloader back at the previous slot.
Tasmota's bootloader has no native rollback, so this is done by the app's NVS
counter. An image that crashes before `app_main` under that bootloader can't be
recovered over the air and needs a serial cable.

The variant replaces the stock firmware's RGB/white interlock with a total power
budget (`VARIANT_POWER_BUDGET_W`, `pwm_power_limit()` in `pwm_mix.c`), applied on
every drive path, raw included.

Provision each bulb's id (one identical app image works for all bulbs). Over serial:

```sh
python3 tools/provision_id.py --id 7 --out nvs_7.bin
esptool.py --chip esp8266 -p <PORT> write_flash 0x9000 nvs_7.bin
```

A sealed bulb (Athom) has no serial port: set its id from the base station instead,
`setconfig <current id> 0x0001 u8 <new id>` (every fresh bulb answers to id 0).

After the first serial flash, all further updates go through **DFU2** — no serial
needed.

## DFU2 / OTA (pull-based)

Each build carries a unique **build id**: `build.ps1` / `build.sh` write a random token to
`version.txt`, the SDK stamps it into the app descriptor (`esp_app_desc.version`),
and both the device and the update server derive the 8-byte wire id as
`sha256(version)[:8]`. (The ESP8266 toolchain does not populate `app_elf_sha256`,
so we hash the version string instead.)

Every request names a **device type** (`0x01` bulb, `0x02` relay switch, `0x03`
panel, `0x04` athom) and only that kind of device acts on it; ids are one space shared by every
type. Each image answers only its own type (`DEVICE_TYPE` in
`devices/<device>/device.cmake`).

Rollout flow:

1. Start the update server with the image and its device. It checks the image's
   project name against the device (a bulb image cannot be served as a panel image,
   or the reverse) and prints the build id and a ready-to-paste base-station command:
   ```sh
   python3 tools/dfu2_server.py build-bulb/bulb-firmware.bin --device bulb \
       --range 1-100 --ssid "RC-Update" --pass "swordfish"
   #  -> dfu2 bulb 1 100 RC-Update swordfish 192.168.4.2 3333 <build_id_hex>
   ```
2. Paste that on the base station. It broadcasts a `0x05 Dfu2Request` beacon
   continuously (device type + id range + AP creds + server IP/port + target build
   id) until `dfu2 off` / `stop`.
3. A device of that type in range whose own build id differs leaves promiscuous mode, joins the
   advertised AP (DHCP hostname `rc_light_dfu_<id>`), connects **out** to the
   server, and sends a hello (`magic | fmt | bulb_id | build_id[8]`).
4. The server replies with a 49-byte header
   (`magic u32 | version u8 | image_len u32 | sha256[32] | build_id[8]`) then the
   raw image. The bulb streams it straight into the **inactive** OTA slot via
   `esp_ota_write`; the active slot is never touched, so a power loss at any point
   still boots the current firmware.
5. Before switching, the bulb verifies the advertised build id, the transport
   **SHA-256**, *and* lets `esp_ota_end` validate the on-flash image. Only then
   does it flip the boot pointer (a single atomic `otadata` update) and reboot.
6. Once running the new build, its build id matches the still-broadcasting
   request, so it ignores it — the rollout is idempotent and self-terminating. A
   bulb that fails at any step reboots into its untouched current firmware and
   retries on the next broadcast it hears.
7. Rollback guard (`DFU_ROLLBACK_GUARD`): a fresh image must run healthy for
   `DFU_BOOT_VALIDATE_MS` to confirm itself. On every device an NVS boot counter
   points the bootloader back at the previous slot after `DFU_BOOT_FAIL_THRESHOLD`
   unconfirmed boots. Where the bootloader has native rollback (the panel's, and
   ESPHome's on an Athom bulb) it reverts first, on the first unconfirmed reboot;
   the counter covers the ESP8266 and Tasmota's bootloader, which have none.

**Panels on the pre-mainline c3-port firmware** still answer only type `0x01`. The
one-off update that brings them onto this firmware is therefore advertised as a
bulb request, to the panels' id range only:

```sh
python3 tools/dfu2_server.py build-panel/panel-firmware.bin --device panel \
    --advertise-as bulb --range <panel ids> --ssid ... --pass ...
#  -> dfu2 bulb <panel ids> ...   (never include real bulb ids in that range)
```

From then on, panels take `dfu2 panel ...` requests and ignore bulb rollouts.

The server tracks each bulb's connection, progress, and result plus the overall
rollout (mirrored to `dfu2_state.json`).

**Packet size:** the ESP8266 Wi-Fi stack only delivers promiscuous frames under
128 bytes, so the `Dfu2Request` body is capped at 70 bytes (`PROTO_DFU2_MAX_BODY`).
The SSID + password + build id must fit; the base station **rejects** an over-long
request rather than broadcast an undeliverable frame. Use a short update-network
SSID/passphrase.

**Legacy bulbs:** bulbs still running the old push-DFU firmware are updated with
the retained `tools/dfu1_*` scripts + the base-station `dfu` / `dfurange` commands
(that is also how a legacy bulb is first brought onto this DFU2 firmware).

XIP note: SDK flash routines run from IRAM with the cache + interrupts disabled
per op, so `esp_ota_write` is XIP-safe. The PWM timer ISR is also IRAM-resident,
so the LEDs keep running through the update.

## Tests

The protocol parser, the PWM schedule compiler and the mixer's power budget are pure
C with no SDK dependencies:

```sh
cd test && make        # builds with cc/gcc/clang and runs the vectors
```

## Testing the control path on the bench

Put a Wi-Fi NIC into monitor mode on channel 1 (`WIFI_CHANNEL`) and:

```sh
# drive bulb 7 red; stop after a while to watch it fall back to default
sudo python3 tools/send_update.py -i wlan0mon --entry 7:255,0,0,0,0

# advertise a DFU2 update for bulbs 1..25 (build id from dfu2_server.py's banner)
sudo python3 tools/send_update.py -i wlan0mon \
    --dfu2 1-25 RC-Update swordfish 192.168.4.2 3333 <build_id_hex>
```

## Configuration

Everything an operator changes lives in `main/config.h`: default color, fallback
timeout, Wi-Fi channel, PWM parameters, DFU2 timeouts, and the rollback-guard
settings (the DFU AP credentials now arrive in the `Dfu2Request` packet, not from
config). Wire-format constants (OUI, protocol/packet tags, max entries,
`PROTO_DFU2_*`) live in `main/protocol.h`.
