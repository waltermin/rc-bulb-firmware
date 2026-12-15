#!/usr/bin/env bash
# Install a firmware image on an ESP32 device running Tasmota with the safeboot layout,
# over its web server: exactly what Tasmota's own "Upgrade by file upload" page does.
#
#   1. GET  /u4?u4=fct&api=   -> "false": Tasmota reboots into its safeboot image
#                                "true":  already running safeboot
#                                "none":  no safeboot partition (not this layout): stop
#   2. poll the same URL until safeboot answers "true"
#   3. POST /u2?fsz=<size>    -> safeboot writes the image into the app slot and reboots
#
# Run it while this computer can reach the device: on its setup hotspot (192.168.4.1)
# or on the same network. Everything is logged to tasmota_install.log in the current
# directory. Exit status 0 only when safeboot confirmed the upload.
#
#   bash tools/tasmota_install.sh <image.bin> [host]
#   bash tools/tasmota_install.sh build-athom/athom-firmware.bin 192.168.4.1
set -uo pipefail

[ $# -ge 1 ] || { echo "usage: $0 <image.bin> [host]" >&2; exit 2; }
image="$1"
host="${2:-192.168.4.1}"
log="$PWD/tasmota_install.log"
exec > >(tee "$log") 2>&1

die() { echo "STOP: $*"; echo "== log saved to $log"; exit 1; }
get() { curl -s -m "${2:-5}" "http://$host$1"; }

echo "== $(date)  host $host  image $image"
[ -f "$image" ] || die "no image at $image"
size=$(wc -c < "$image" | tr -d ' ')
[ "$(head -c1 "$image" | xxd -p)" = "e9" ] || die "$image is not an ESP app image (first byte must be 0xE9)"

echo "== device"
status2=$(get "/cm?cmnd=Status%202") || die "no answer from http://$host (on its hotspot / network?)"
echo "$status2"
hw=$(sed -n 's/.*"Hardware":"\([^"]*\)".*/\1/p' <<<"$status2")
echo "hardware: ${hw:-unknown}"
if [[ "$hw" =~ v([0-9]+)\.([0-9]+) ]]; then
    rev=$((BASH_REMATCH[1] * 100 + BASH_REMATCH[2]))
    [ "$rev" -ge 3 ] || die "chip revision ${BASH_REMATCH[1]}.${BASH_REMATCH[2]} is below the image's minimum v0.3"
fi
echo "== partitions (Tasmota information page)"
get "/in" 10 | grep -o "Partition [^}]*}2[^}]*" | sed 's/}2/ = /'

echo "== switching to safeboot"
r=$(get "/u4?u4=fct&api=")
echo "u4 -> '${r}'"
case "$r" in
    none) die "this Tasmota has no safeboot partition; its upgrade path is different" ;;
    true) echo "already running safeboot" ;;
    false)
        echo "Tasmota is rebooting into safeboot. If this computer drops off the bulb's hotspot,"
        echo "rejoin it (the hotspot name may change, e.g. to tasmota-...). Waiting up to 4 min."
        deadline=$((SECONDS + 240))
        until [ "$(get "/u4?u4=fct&api=" 3)" = "true" ]; do
            [ $SECONDS -lt $deadline ] || die "safeboot did not answer within 4 min"
            sleep 3
        done
        echo "safeboot is up" ;;
    *) die "unexpected answer from /u4" ;;
esac
get "/cm?cmnd=Status%202" ; echo

echo "== uploading $size bytes to safeboot"
resp=$(curl -s -m 300 -F "u2=@$image;filename=$(basename "$image")" "http://$host/u2?fsz=$size")
echo "$resp" | sed 's/<[^>]*>/ /g' | tr -s ' ' | grep -io "successful\|failed[^.]*\|upload[^.]*error[^.]*\|error[^.]*" | sort -u
if echo "$resp" | grep -qi "successful"; then
    echo "== OK: safeboot accepted the image and is rebooting into it"
else
    echo "== upload NOT confirmed; full response follows"
    echo "$resp" | head -c 4000
    echo
    die "safeboot did not confirm the upload"
fi
echo "== log saved to $log"
