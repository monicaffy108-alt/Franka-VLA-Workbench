#!/usr/bin/env bash
# Install the pinned Open-Teach Quest application after explicit device checks.
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
APK="$ROOT/third_party/Open-Teach/VR/APK/SingleArmBot.apk"
EXPECTED_SHA256="5a4547e24d4bd20b9b54ee19fdba6c858ab945bbb4730427d56a1c650ee93b98"

if ! command -v adb >/dev/null 2>&1; then
  printf 'adb is required; install Android platform-tools first.\n' >&2
  exit 1
fi
if [[ ! -f "$APK" ]]; then
  printf 'Quest APK is missing; run scripts/fetch_vr_collection_sources.sh first.\n' >&2
  exit 1
fi
printf '%s  %s\n' "$EXPECTED_SHA256" "$APK" | sha256sum --check --status || {
  printf 'Quest APK hash mismatch; refusing to install.\n' >&2
  exit 1
}

mapfile -t DEVICES < <(adb devices | awk 'NR > 1 && $2 == "device" {print $1}')
if [[ ${#DEVICES[@]} -ne 1 ]]; then
  printf 'Expected exactly one authorized Quest device; found %d.\n' "${#DEVICES[@]}" >&2
  adb devices -l >&2
  exit 1
fi

SERIAL="${DEVICES[0]}"
MANUFACTURER="$(adb -s "$SERIAL" shell getprop ro.product.manufacturer | tr -d '\r')"
MODEL="$(adb -s "$SERIAL" shell getprop ro.product.model | tr -d '\r')"
if [[ ! "$MANUFACTURER $MODEL" =~ (Meta|Oculus|Quest) ]]; then
  printf 'Authorized device %s is not identified as a Meta Quest: %s %s\n' \
    "$SERIAL" "$MANUFACTURER" "$MODEL" >&2
  exit 1
fi

printf 'Installing pinned Open-Teach APK on %s (%s %s)\n' \
  "$SERIAL" "$MANUFACTURER" "$MODEL"
adb -s "$SERIAL" install -r "$APK"
