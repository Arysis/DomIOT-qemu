#!/usr/bin/env bash

set -euo pipefail

TARGET=${TARGET:-xtensa-softmmu}
VERSION=${VERSION:-dev}

sed -i '' "s/project('qemu', \['c'\],/project('qemu', \['c', 'objc'\],/" meson.build

# workaround for some headers that macOS couldn't find for some unknown reason
sed -i '' "s/common_user_inc = \[\]/common_user_inc = \['include', 'build'\]/" meson.build

export PATH="${PWD}/macos/tools/bin:${PATH}"
export PKG_CONFIG_LIBDIR="${PWD}/macos/libraries/lib/pkgconfig"

# A Mac's compiler builds for both kinds of Macs
case "${PLATFORM}" in
  aarch64-apple-darwin) arch=arm64 cpu=aarch64 ;;
  x86_64-apple-darwin) arch=x86_64 cpu=x86_64 ;;
esac
cross=()
if [ "$(uname -m)" != "${arch}" ]; then
  cross=(--cross-prefix= --cpu="${cpu}")
fi

# No window: domIOT draws the screens itself
./configure \
    ${cross[@]+"${cross[@]}"} \
    --cc="clang -arch ${arch}" \
    --objcc="clang -arch ${arch}" \
    --host-cc=clang \
    --bindir=bin \
    --datadir=share/qemu \
    --enable-fdt=internal \
    --enable-gcrypt \
    --enable-pixman \
    --enable-slirp \
    --enable-stack-protector \
    --prefix="${PWD}/install/qemu" \
    --python="${PWD}/macos/tools/bin/python3" \
    --target-list="${TARGET}" \
    --with-pkgversion="${VERSION}" \
    --with-suffix="" \
    --without-default-features \
|| { cat build/meson-logs/meson-log.txt && false; }
