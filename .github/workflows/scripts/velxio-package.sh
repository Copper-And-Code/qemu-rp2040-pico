#!/usr/bin/env bash
# Package what Velxio runs from prebuilt/qemu/: qemu-system-arm (stripped),
# with the commit it comes from.
set -euo pipefail

# A release is named after its tag; any other build after its commit.
if [[ ${GITHUB_REF_TYPE:-} == tag ]]; then VERSION=$GITHUB_REF_NAME; else VERSION=g$(git rev-parse --short=8 HEAD); fi
NAME=velxio-qemu-rp2350-$VERSION-linux-x86_64
OUT=dist/$NAME
rm -rf dist && mkdir -p "$OUT"

strip -o "$OUT/qemu-system-arm" build/qemu-system-arm
cp COPYING "$OUT/"
{
    echo "Built from ${GITHUB_SERVER_URL:-https://github.com}/${GITHUB_REPOSITORY:-Copper-And-Code/qemu-rp2040-pico}"
    echo "commit $(git rev-parse HEAD) ($VERSION)"
    echo "GPL-2.0 (COPYING)."
    echo
    echo "Runtime libraries:"
    ldd "$OUT/qemu-system-arm" | awk '{print "  " $1}'
} > "$OUT/SOURCE.txt"

tar -C dist -czf "dist/$NAME.tar.gz" "$NAME"
(cd dist && sha256sum "$NAME.tar.gz" > SHA256SUMS)
rm -rf "$OUT"
ls -la dist
cat dist/SHA256SUMS
