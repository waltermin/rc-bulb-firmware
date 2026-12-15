#!/usr/bin/env python3
"""Upload a firmware image to a device running stock ESPHome, over its native OTA port.

The first install of this firmware on a sealed ESP32 bulb (devices/athom): the stock
ESPHome writes the image into its inactive OTA slot, flips the boot pointer and
reboots, leaving its own bootloader and partition table in place.

Standard library only. Speaks the base ESPHome OTA protocol (v1/v2) with the optional
client features declined -- no compression, no extended protocol, no Noise
encryption, no UDP -- which every ESPHome release accepts. Handles the optional
password challenge (SHA-256, or MD5 on old releases).

    python3 esphome_ota_upload.py 192.168.1.50 athom-firmware.bin
    python3 esphome_ota_upload.py athom-rgbcw-bulb-a1b2c3.local athom-firmware.bin --password secret

Exit status 0 only when the device reported the update committed.
"""
import argparse
import hashlib
import secrets
import socket
import sys

MAGIC = bytes([0x6C, 0x26, 0xF7, 0x5C, 0x45])
OK = 0x00
REQUEST_AUTH = 0x01          # MD5 challenge
REQUEST_SHA256_AUTH = 0x02
AUTH_OK = 0x41
UPDATE_PREPARE_OK = 0x42
BIN_MD5_OK = 0x43
RECEIVE_OK = 0x44
UPDATE_END_OK = 0x45
CHUNK_OK = 0x47
CHUNK = 8192

ERRORS = {
    0x80: "bad magic", 0x81: "update prepare failed", 0x82: "wrong password",
    0x83: "flash write failed", 0x84: "update end failed (image rejected by the device)",
    0x85: "invalid bootstrapping", 0x89: "image does not fit the OTA slot",
    0x8A: "no OTA partition", 0x8B: "MD5 mismatch", 0x8D: "signature invalid",
    0x93: "version downgrade refused", 0x94: "device requires an encrypted OTA",
    0x95: "update already in progress", 0xFF: "unknown device error",
}


def recv(sock, n, what):
    buf = b""
    while len(buf) < n:
        part = sock.recv(n - len(buf))
        if not part:
            sys.exit(f"device closed the connection while waiting for {what}")
        buf += part
    return buf


def expect(sock, code, what):
    got = recv(sock, 1, what)[0]
    if got != code:
        sys.exit(f"{what}: device answered 0x{got:02X} ({ERRORS.get(got, 'unexpected')})")


def auth(sock, method, password):
    if password is None:
        sys.exit("device requires an OTA password: pass --password")
    hash_fn, nonce_len = (hashlib.sha256, 64) if method == REQUEST_SHA256_AUTH else (hashlib.md5, 32)
    nonce = recv(sock, nonce_len, "auth nonce").decode()
    cnonce = secrets.token_hex(nonce_len // 2)
    sock.sendall(cnonce.encode())
    h = hash_fn()
    for part in (password, nonce, cnonce):
        h.update(part.encode())
    sock.sendall(h.hexdigest().encode())
    expect(sock, AUTH_OK, "auth result")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("host", help="device IP or mDNS name")
    ap.add_argument("image", help="app image (.bin, starts with 0xE9)")
    ap.add_argument("--port", type=int, default=3232, help="ESPHome OTA port (ESP32 default 3232)")
    ap.add_argument("--password", default=None, help="OTA password, if the device has one")
    args = ap.parse_args()

    image = open(args.image, "rb").read()
    if not image or image[0] != 0xE9:
        sys.exit(f"{args.image} is not an ESP app image (first byte must be 0xE9)")

    sock = socket.create_connection((args.host, args.port), timeout=20)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    sock.sendall(MAGIC)
    status, version = recv(sock, 2, "version")
    if status != OK or version not in (1, 2):
        sys.exit(f"not an ESPHome OTA endpoint (answered {status:#04x} {version:#04x})")
    # Client features: none, except SHA-256 auth when we have a password (current
    # ESPHome refuses password auth from a client that does not offer it).
    sock.sendall(bytes([0x02 if args.password is not None else 0x00]))
    recv(sock, 1, "features")         # header ack; no compression/extended requested

    method = recv(sock, 1, "auth")[0]
    if method in (REQUEST_AUTH, REQUEST_SHA256_AUTH):
        auth(sock, method, args.password)
    elif method != AUTH_OK:
        sys.exit(f"auth: device answered 0x{method:02X} ({ERRORS.get(method, 'unexpected')})")

    sock.settimeout(90)               # the device erases the slot before acking the size
    sock.sendall(len(image).to_bytes(4, "big"))
    expect(sock, UPDATE_PREPARE_OK, "update prepare")
    sock.sendall(hashlib.md5(image).hexdigest().encode())
    expect(sock, BIN_MD5_OK, "checksum")

    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 0)
    sent = 0
    while sent < len(image):
        chunk = image[sent:sent + CHUNK]
        sock.sendall(chunk)
        sent += len(chunk)
        if version >= 2:
            expect(sock, CHUNK_OK, "chunk ack")
        print(f"\r  {sent * 100 // len(image):3d}%  {sent}/{len(image)} bytes", end="", flush=True)
    print()

    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    expect(sock, RECEIVE_OK, "receive result")
    expect(sock, UPDATE_END_OK, "update end")
    try:
        sock.sendall(bytes([OK]))
    except OSError:
        pass                          # already rebooting; the update is committed
    sock.close()
    print("OTA accepted: the device is rebooting into the new image")


if __name__ == "__main__":
    main()
