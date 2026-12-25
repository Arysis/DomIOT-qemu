#!/usr/bin/env bash

# The tools and libraries come from conda-forge: ready-made for both kinds of Macs, from
# macOS 11 on. (Homebrew has none left for Intel, and builds each one, for hours.)
#   macos/tools: for this Mac; macos/libraries: for the Macs the emulator is for

set -euo pipefail

case "${PLATFORM}" in
  aarch64-apple-darwin) libraries=osx-arm64 ;;
  x86_64-apple-darwin) libraries=osx-64 ;;
esac
case "$(uname -m)" in
  arm64) here=osx-arm64 ;;
  *) here=osx-64 ;;
esac

mkdir -p macos
curl --fail --location --silent --show-error --retry 5 --output macos/micromamba \
  "https://github.com/mamba-org/micromamba-releases/releases/download/2.8.1-1/micromamba-${here}"
chmod +x macos/micromamba
export MAMBA_ROOT_PREFIX="${PWD}/macos/root"

macos/micromamba create --yes --quiet --prefix macos/tools --platform "${here}" \
  --channel conda-forge --override-channels python=3.12 meson=1.7 ninja pkg-config
macos/micromamba create --yes --quiet --prefix macos/libraries --platform "${libraries}" \
  --channel conda-forge --override-channels glib libgcrypt libslirp pixman zlib

# These describe the libraries, and are plain scripts: found next to the tools
for script in macos/libraries/bin/{libgcrypt,gpg-error,gpgrt}-config; do
  if [ -f "${script}" ]; then
    ln -s "${PWD}/${script}" macos/tools/bin/
  fi
done
