#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
# Rebuilds stream8822b.h and stream8822c.h (the chip-side streamer programs,
# MIPS16e2, loaded into the adapter's RAM) from wifi-sdr's sources in
# ../third_party/wifi-sdr/src/fw. Only needed when those sources change: the
# headers are kept in the tree so a normal build needs no MIPS toolchain.
#
# Needs MIPS binutils: Debian/Ubuntu binutils-mipsel-linux-gnu, or Fedora
# binutils-mips64-linux-gnu (its tools take -32 / -m elf32ltsmip for 32-bit
# little-endian, as used below). Set MIPS_PREFIX to pick one explicitly.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=$here/../third_party/wifi-sdr/src/fw
pfx=${MIPS_PREFIX:-}
if [ -z "$pfx" ]; then
    if command -v mipsel-linux-gnu-as >/dev/null; then pfx=mipsel-linux-gnu-
    elif command -v mips64-linux-gnu-as >/dev/null; then pfx=mips64-linux-gnu-
    else echo "no MIPS binutils (see the header)" >&2; exit 1; fi
fi
case $pfx in
    *mips64*) as_abi=-32; ld_emul="-m elf32ltsmip" ;;
    *) as_abi=; ld_emul= ;;
esac
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
# Load addresses: 8822B programs after the vendor prologue in IMEM, 8822C/E
# after the vendor entry stub (as in wifi-sdr's CMakeLists.txt).
for spec in stream8822b:0x80000230 stream8822c:0x8003003c; do
    n=${spec%%:*}; addr=${spec##*:}
    ${pfx}as $as_abi -EL -march=mips32r2 -mips16 -mmips16e2 "$src/$n.S" -o "$tmp/$n.o"
    ${pfx}ld $ld_emul -EL -Ttext="$addr" -e _start -o "$tmp/$n.elf" "$tmp/$n.o"
    ${pfx}objcopy -O binary -j .text "$tmp/$n.elf" "$tmp/$n.bin"
    (cd "$tmp" && xxd -i "$n.bin" > "$here/$n.h")
    echo "$n.h: $(stat -c %s "$tmp/$n.bin") bytes"
done
