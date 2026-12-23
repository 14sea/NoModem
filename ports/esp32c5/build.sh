#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Build the LTE cell scanner for the ESP32-C5: ESP-SDR (at a fixed commit) + the scanner of this repository.
# usage: ./build.sh [DIR]        DIR: work folder, made if necessary (default: build, next to this script)
# Needs git, and the ESP-IDF commit that ESP-SDR uses, with its export.sh sourced (see README.md).
set -euo pipefail
SDR_URL=https://github.com/ESPARGOS/esp-sdr.git
SDR_COMMIT=3ab3b65bb62f2d9427ee33c2c3b627427e729294
IDF_COMMIT=25fe69f946311abdaf9ad56591f25fedbc20ac98

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
work=${1:-$here/build}
mkdir -p "$work"
work=$(cd "$work" && pwd)
sdr=$work/esp-sdr
nm=$sdr/main/nomodem

if ! command -v idf.py > /dev/null || [ -z "${IDF_PATH:-}" ]; then
    echo "idf.py not found: source export.sh of ESP-IDF first" >&2
    exit 1
fi
if [ "$(git -C "$IDF_PATH" rev-parse HEAD 2> /dev/null || true)" != "$IDF_COMMIT" ]; then
    echo "note: ESP-IDF is not at commit ${IDF_COMMIT:0:8}; this port was only tested with that commit" >&2
fi

if [ -e "$nm/.ready" ]; then
    echo "using $sdr (to start again, delete this folder)"
else
    [ -e "$sdr" ] || git clone "$SDR_URL" "$sdr"
    git -C "$sdr" checkout --quiet --detach "$SDR_COMMIT"
    git -C "$sdr" submodule update --init
    git -C "$sdr" apply --check "$here/esp-sdr.patch"

    # The scanner's own files, then the files of NoModem that it uses, then the changes to them.
    rm -rf "$nm"
    cp -R "$here/src" "$nm"
    mkdir -p "$nm/lte/up/esp_sdr"
    scan=$repo/apps/cell_scan/main phy=$repo/components/lte_phy lte20=$repo/components/lte20
    cp "$scan"/{pss.c,sss.c,synth.c,cell_search.h} "$nm/"
    cp "$scan/sib1.c" "$nm/lte/up/"
    cp "$lte20"/{lte20_pdcch.c,lte20_pdsch.c,lte20_priv.h,lte20_grid.h,l20_tables.h,include/lte20.h} "$nm/lte/up/"
    cp "$phy"/{sequence.c,crc.c,cbsegm.c,tc_interl_lte.c,turbodecoder.c,turbodecoder_gen.c,ra.c} "$nm/lte/up/"
    cp "$phy"/{cell_regs.c,cell_regs.h,tbs_tables.h} "$nm/lte/up/"
    cp "$phy/include/esp_sdr/dl_decode.h" "$nm/lte/up/esp_sdr/"
    cp -R "$repo/third_party/srsran/include/srsran" "$nm/lte/up/"
    git -C "$sdr" apply "$here/nomodem.patch"
    git -C "$sdr" apply "$here/esp-sdr.patch"
    touch "$nm/.ready"
fi

cd "$sdr"
idf.py -B "$work/out" -DIDF_TARGET=esp32c5 -DNOMODEM_SCAN=ON -DSDKCONFIG="$work/out/sdkconfig" \
    "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults.esp32c5;main/nomodem/sdkconfig.defaults" build
echo
echo "To flash: idf.py -C \"$sdr\" -B \"$work/out\" -p PORT flash"
