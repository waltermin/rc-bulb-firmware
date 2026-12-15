// protocol.h — pure parser for the broadcast light-control protocol.
//
// This header and protocol.c intentionally depend on NOTHING from the
// ESP8266_RTOS_SDK so the parser can be compiled and unit-tested on a host
// (see test/test_protocol.c). All wire-format constants live here as the
// single source of truth; firmware config.h may reference them.
//
// Wire format (little-endian, packed):
//
//   802.11 beacon management frame
//     ├─ MAC header            24 bytes
//     ├─ beacon fixed params   12 bytes (timestamp 8, interval 2, capability 2)
//     └─ tagged IEs
//          └─ vendor-specific IE (0xDD) — MUST be the only IE
//               ├─ tag        1 byte  (0xDD)
//               ├─ length     1 byte
//               ├─ OUI        3 bytes (0x52 0x43 0x68)
//               └─ payload = { u8 packet_tag; ... }
//
// The first payload byte after the OUI is a packet tag that selects the format
// of the bytes that follow. The defined packet types are:
//
//   0x01 LightUpdate (DEPRECATED) — u8-per-channel colors + inline DFU trigger:
//     struct LightUpdatePacket {
//       u8 packet_tag;     // 0x01
//       u8 control_flags;  // 1 => control_data is a bulb id to put into DFU mode
//       u8 control_data;
//       u8 entry_count;    // 0..11
//       BulbEntry entries[entry_count];
//     }
//     Only processed when PROTO_ENABLE_LEGACY_LIGHT_UPDATE is set (default off);
//     superseded by 0x03 (color) + 0x04 (DFU). Otherwise rejected as unknown.
//
//   0x02 PreciseLightUpdate — one bulb, float32-per-channel colors:
//     struct PreciseLightUpdate {
//       u8  packet_tag;    // 0x02
//       u8  bulb_id;
//       f32 r, g, b, ww, cw;   // little-endian, nominally [0.0, 1.0]
//     }
//
//   0x03 LightUpdateV2 — like LightUpdate but with the DFU/control fields
//        removed (DFU is now its own BulbCommand):
//     struct LightUpdateV2 {
//       u8 packet_tag;     // 0x03
//       u8 entry_count;    // 0..11
//       BulbEntry entries[entry_count];
//     }
//
//   struct BulbEntry { u8 bulb_id, r, g, b, ww, cw; }  // 6 bytes (0x01 and 0x03)
//
//   0x04 BulbCommand — remote management (config writes, DFU) with anti-replay:
//     struct BulbCommandPacket {
//       u8  packet_tag;     // 0x04
//       u32 seq;            // process only if strictly > highest seq seen so far
//       u8  bulb_id_start;  // addressed to ids [start, start + bounds] inclusive
//       u8  bulb_id_bounds; // 0 => only bulb_id_start
//       u8  cmd;            // command tag
//       ...                 // command payload
//     }
//     cmd 0x00 EnterDfuMode: no payload.
//     cmd 0x01 SetConfig:    u16 key; u8 length; u8 value[length].
//     cmd 0x02 Reboot:       no payload.
//   The seq gate ("highest seq since power-on") is stateful and handled by the
//   caller (the sniffer), not this pure parser: parse exposes seq + is_command.
//
//   0x05 Dfu2Request — pull-based OTA: advertise an update for an id range and one
//        device type. A device of that type in range whose own build id differs
//        from the advertised one connects OUT to the given server and pulls the
//        image (see dfu2.*).
//     struct Dfu2RequestPacket {
//       u8  packet_tag;     // 0x05
//       u8  device_type;    // PROTO_DEVICE_TYPE_*; only that kind of device acts
//                           // (formerly fmt_version, always 0x01 = bulb)
//       u8  id_start;       // addressed to ids [start, start + bounds] inclusive
//       u8  id_bounds;      // 0 => only id_start
//       u8  server_ip[4];   // IPv4, dotted-order octets (a.b.c.d)
//       u16 server_port;    // little-endian
//       u8  build_id_len;   // length of the target build id (<= 8)
//       u8  build_id[build_id_len];  // target ELF-SHA256 prefix
//       u8  ssid_len;       // 1..32
//       u8  ssid[ssid_len];
//       u8  pass_len;       // 0..63 (0 = open network)
//       u8  pass[pass_len];
//     }
//   There is deliberately NO anti-replay seq on 0x05: a bulb re-evaluates every
//   broadcast (so a missed/just-rebooted bulb still acts) and idempotency comes
//   from the build-id comparison + an in-progress guard in the caller. The whole
//   vendor-IE body must stay <= PROTO_DFU2_MAX_BODY bytes (ESP8266 promiscuous RX
//   drops frames >= 128 bytes total).
//
//   0x06 RawLightUpdate — one bulb, float32 RAW duties + a per-channel PWM period.
//        Duties are clamped to [0,1] but NOT curve-mapped or power-capped (so a
//        value > 0.8 overdrives); each channel also carries its PWM period as a
//        log2(ticks) exponent (clamped to the firmware range by the PWM layer):
//     struct RawLightUpdate {
//       u8  packet_tag;    // 0x06
//       u8  bulb_id;
//       f32 r, g, b, ww, cw;   // raw duties, little-endian
//       u8  period_r, period_g, period_b, period_ww, period_cw;  // same order as colors
//     }
//     A testing/diagnostic path for the per-channel-rate PWM engine.
//
//   0x07 LemtoneUpdate — a table of Lemtone values (device-independent colour);
//        each bulb runs the Lemtone solver (lemtone/) to turn its entry into PWM:
//     struct LemtoneUpdate {
//       u8 packet_tag;     // 0x07
//       u8 entry_count;    // 0..11  (2 + 11 * 6 = 68 bytes <= the 70-byte body limit)
//       LemtoneEntry entries[entry_count];
//     }
//     struct LemtoneEntry { u8 bulb_id; u8 v[5]; }  // v = 40-bit little-endian word:
//       bits  0..10  a    OKLab a at L = 1:  a  = (code - 1046) * 0.0008   (-0.837 .. 0.801)
//       bits 11..21  b    OKLab b at L = 1:  b  = (code - 1424) * 0.0008   (-1.139 .. 0.498)
//       bits 22..33  lum  lumens:            lm = 2^((code - 2048) / 160), 0 = off
//                                            (1.4e-4 .. 7100 lm, 0.43% per step)
//       bits 34..39  F    fidelity:          F  = code / 63
//     The first entry with our id wins (as for 0x03). The parser decodes to floats;
//     the codes themselves are exposed only for duplicate suppression (lemtone_word).
//
// Color-bearing packets (0x01/0x02/0x03) resolve to "no update for me" or a
// normalized [0,1] color; 0x06 resolves to a raw color + per-channel periods;
// 0x07 resolves to a Lemtone value (a, b, lm, F) as floats;
// commands (0x04) resolve to a DFU or config request. protocol_parse_beacon()
// hides the wire encoding behind bulb_parse_result_t.

#ifndef BULB_PROTOCOL_H
#define BULB_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---- wire constants ---------------------------------------------------------

#define IEEE80211_HDR_LEN 24u
#define BEACON_FIXED_LEN 12u            // timestamp(8) + interval(2) + capability(2)
#define IEEE80211_IE_HDR_LEN 2u         // tag(1) + length(1)
#define IEEE80211_FCS_LEN 4u            // trailing frame-check sequence (may or may not be present)

#define IE_TAG_VENDOR 0xDDu

#define VENDOR_OUI_0 0x52u
#define VENDOR_OUI_1 0x43u
#define VENDOR_OUI_2 0x68u
#define VENDOR_OUI_LEN 3u

// Packet tags — the first payload byte after the OUI. See the wire-format
// comment at the top of this file.
#define PROTO_TAG_LIGHT_UPDATE 0x01u          // (deprecated) u8-per-channel table + DFU
#define PROTO_TAG_PRECISE_LIGHT_UPDATE 0x02u  // single bulb, f32-per-channel
#define PROTO_TAG_LIGHT_UPDATE_V2 0x03u       // u8-per-channel table, no DFU
#define PROTO_TAG_BULB_COMMAND 0x04u          // remote management (config / DFU)
#define PROTO_TAG_DFU2_REQUEST 0x05u          // pull-based OTA advertisement
#define PROTO_TAG_RAW_LIGHT_UPDATE 0x06u      // single bulb, f32 raw duties + periods
#define PROTO_TAG_LEMTONE_UPDATE 0x07u        // Lemtone table (OKLab a, b + lumens + fidelity)
#define PROTO_TAG_SIZE 1u                     // width of the packet tag itself

// Whether the deprecated 0x01 LightUpdate is still processed. New firmware
// ignores it (spec: superseded by 0x03 + 0x04); define to 1 to keep accepting
// it (e.g. from a base station that also drives older bulbs). Gate lives here so
// the pure parser stays self-contained; override with -D at build time.
#ifndef PROTO_ENABLE_LEGACY_LIGHT_UPDATE
#define PROTO_ENABLE_LEGACY_LIGHT_UPDATE 0
#endif

#define PROTO_MAX_ENTRIES 11u           // ESP8266 firmware / beacon-size limit
#define PROTO_ENTRY_SIZE 6u             // bulb_id + 5 color channels

// LightUpdate fixed header: packet_tag + control_flags + control_data + entry_count.
#define PROTO_LIGHT_UPDATE_HDR_SIZE 4u
// LightUpdateV2 fixed header: packet_tag + entry_count.
#define PROTO_LIGHT_UPDATE_V2_HDR_SIZE 2u
// PreciseLightUpdate total size: packet_tag + bulb_id + 5 * f32.
#define PROTO_PRECISE_CHANNELS 5u
#define PROTO_PRECISE_SIZE (PROTO_TAG_SIZE + 1u + PROTO_PRECISE_CHANNELS * 4u)  // 22

// RawLightUpdate total size: packet_tag + bulb_id + 5 * f32 duty + 5 * u8 period.
#define PROTO_RAW_CHANNELS 5u
#define PROTO_RAW_SIZE \
    (PROTO_TAG_SIZE + 1u + PROTO_RAW_CHANNELS * 4u + PROTO_RAW_CHANNELS)  // 27

// LemtoneUpdate (0x07): header = packet_tag + entry_count, then 6-byte entries.
#define PROTO_LEMTONE_HDR_SIZE 2u
#define PROTO_LEMTONE_ENTRY_SIZE 6u      // bulb_id + 40-bit value word
#define PROTO_LEMTONE_MAX_ENTRIES 11u
// Field layout and scaling of the 40-bit value word (see the 0x07 comment above).
#define PROTO_LT_A_SHIFT 0u
#define PROTO_LT_B_SHIFT 11u
#define PROTO_LT_LUM_SHIFT 22u
#define PROTO_LT_F_SHIFT 34u
#define PROTO_LT_AB_BITS 11u
#define PROTO_LT_LUM_BITS 12u
#define PROTO_LT_F_BITS 6u
#define PROTO_LT_AB_STEP 0.0008f
#define PROTO_LT_A_OFFSET 1046
#define PROTO_LT_B_OFFSET 1424
#define PROTO_LT_LUM_ZERO 2048           // code of 1 lm
#define PROTO_LT_LUM_PER_OCTAVE 160      // codes per doubling of lumens
#define PROTO_LT_F_MAX 63

#define PROTO_CTRL_FLAG_DFU 0x01u       // control_flags value that requests DFU mode

// BulbCommand (0x04). Fixed header: packet_tag + seq(u32) + start(u8) +
// bounds(u8) + cmd(u8) = 8 bytes, followed by a per-command payload.
#define PROTO_BULB_CMD_HDR_SIZE 8u
#define PROTO_CMD_ENTER_DFU 0x00u        // cmd: enter DFU mode (no payload)
#define PROTO_CMD_SET_CONFIG 0x01u       // cmd: set a config key (u16 key, u8 len, value[len])
#define PROTO_CMD_REBOOT 0x02u           // cmd: reboot the device (no payload)
#define PROTO_SETCONFIG_HDR_SIZE 3u      // key(2) + length(1), before the value bytes
#define PROTO_CONFIG_VALUE_MAX 64u       // largest config value we accept (bounds RX buffers)

// Dfu2Request (0x05). Fixed header before the variable length-prefixed fields:
// tag + device_type + start + bounds + server_ip(4) + server_port(2) = 10 bytes.
#define PROTO_DFU2_FIXED_SIZE 10u

// Dfu2Request device types (the byte after the tag, formerly fmt_version). Device
// ids are one space shared by every type, so the type is what keeps a rollout for
// one product off another product's hardware.
#define PROTO_DEVICE_TYPE_BULB 0x01u    // KAUF RGBWW bulb (ESP8266)
#define PROTO_DEVICE_TYPE_RELAY 0x02u   // relay switch (separate firmware)
#define PROTO_DEVICE_TYPE_PANEL 0x03u   // panel light (ESP32-C3)
#define PROTO_DEVICE_TYPE_ATHOM 0x04u   // Athom 12 W RGBCW bulb (ESP32-C3)

// The type this image answers. Set per device by the build (devices/<device>/
// device.cmake -> main/CMakeLists); host tests build the parser once per type.
#ifndef PROTO_DEVICE_TYPE
#define PROTO_DEVICE_TYPE PROTO_DEVICE_TYPE_BULB
#endif
#define PROTO_DFU2_BUILD_ID_LEN 8u       // advertised/compared ELF-SHA256 prefix length
#define PROTO_DFU2_SSID_MAX 32u          // max SSID bytes
#define PROTO_DFU2_PASS_MAX 63u          // max WPA2 passphrase bytes
// Max usable vendor-IE body (packet tag + all fields). The ESP8266 Wi-Fi stack
// only delivers promiscuous frames under 128 bytes total; with 45 bytes of
// 802.11 + beacon + IE + OUI + FCS overhead that leaves 70 bytes of body. The
// base station rejects (does not broadcast) a Dfu2Request that would exceed this.
#define PROTO_DFU2_MAX_BODY 70u

// ---- parse result -----------------------------------------------------------

typedef struct {
    bool valid;          // frame is a well-formed packet for our protocol
    bool dfu_requested;  // DFU addressed to my_id (0x01 control field, or 0x04 EnterDfuMode)
    bool has_entry;      // a (curve-mapped) color addressed to my_id was present
    // Color to apply, normalized to [0.0, 1.0], meaningful when has_entry or
    // has_raw_entry. LightUpdate/V2 u8 channels are scaled by 1/255;
    // PreciseLightUpdate/RawLightUpdate f32 channels are passed through (clamped
    // to [0,1], NaN treated as 0).
    float r, g, b, ww, cw;

    // RawLightUpdate (0x06): raw duties in r..cw applied WITHOUT the gamma/
    // perceptual curve or the max-power cap (so >0.8 overdrives), plus a per-
    // channel PWM period as a log2(ticks) exponent (the PWM layer clamps it to
    // the supported range). Set only for a 0x06 addressed to my_id; mutually
    // exclusive with has_entry. Period fields are named to match the color fields.
    bool    has_raw_entry;
    uint8_t period_r, period_g, period_b, period_ww, period_cw;

    // LemtoneUpdate (0x07): the entry addressed to my_id, decoded. Mutually exclusive
    // with has_entry / has_raw_entry. lemtone_word is the entry's raw 40-bit value so
    // the RX path can drop repeats without comparing floats.
    bool     has_lemtone;
    float    lt_a, lt_b;     // OKLab chromaticity at L = 1
    float    lt_lm;          // lumens, 0 = off
    float    lt_f;           // fidelity 0..1
    uint64_t lemtone_word;

    // BulbCommand (0x04) fields. is_command is set for any well-formed command
    // regardless of addressing, and seq is then valid — the caller tracks the
    // highest seq seen (anti-replay) since that state cannot live in this pure
    // parser. dfu_requested / has_config are set only when the command is
    // addressed to my_id.
    bool     is_command;
    uint32_t seq;
    bool     reboot_requested;   // Reboot command addressed to my_id
    bool     has_config;         // SetConfig addressed to my_id
    uint16_t config_key;         // 16-bit config key tag
    uint8_t  config_len;         // length of config_value, <= PROTO_CONFIG_VALUE_MAX
    const uint8_t *config_value; // -> value bytes within `frame`; copy before reuse

    // Dfu2Request (0x05) fields. dfu2_requested is set only when the request is
    // for this device type (PROTO_DEVICE_TYPE) and addressed to my_id; the pointers alias `frame`, so copy them before the RX
    // buffer is reused (same rule as config_value). The caller still decides
    // whether to act by comparing build_id to its own running build id.
    bool     dfu2_requested;
    struct {
        const uint8_t *build_id;  uint8_t build_id_len;  // target ELF-SHA256 prefix
        const uint8_t *ssid;      uint8_t ssid_len;
        const uint8_t *pass;      uint8_t pass_len;
        uint8_t  server_ip[4];    // dotted-order octets (a.b.c.d)
        uint16_t server_port;
    } dfu2;
} bulb_parse_result_t;

// Parse a raw 802.11 frame (as delivered by the promiscuous RX path).
//
//   frame     : pointer to the first byte of the 802.11 frame (MAC header)
//   frame_len : number of valid bytes at `frame` (may include a 4-byte FCS)
//   my_id     : this bulb's id
//
// Returns a result with valid=false if the frame is not one of ours. All reads
// are bounds-checked against frame_len; a malformed/truncated frame is rejected
// rather than over-read.
bulb_parse_result_t protocol_parse_beacon(const uint8_t *frame, size_t frame_len, uint8_t my_id);

#ifdef __cplusplus
}
#endif

#endif  // BULB_PROTOCOL_H
