#!/usr/bin/env bash

# The archive works on a Mac without conda: the libraries that the emulator links to go in
# lib/, next to bin/, and the emulator looks for them there.
#   bundle-mac-dylibs.sh install/qemu macos/libraries/lib

set -euo pipefail

from=$(cd "$2" && pwd)
cd "$1"
mkdir -p lib

# What a program or a library of conda-forge links to, by name
needs() {
  otool -L "$1" | sed -n 's|^[[:space:]]*@rpath/\([^ ]*\) .*|\1|p'
}

take() {
  local name
  for name in $(needs "$1"); do
    if [ ! -f "lib/${name}" ]; then
      cp -L "${from}/${name}" "lib/${name}"
      chmod u+w "lib/${name}"
      take "lib/${name}"
    fi
  done
}

for program in bin/qemu-system-*; do
  take "${program}"
  for path in $(otool -l "${program}" | sed -n 's|^ *path \(.*\) (offset.*|\1|p' | sort -u); do
    install_name_tool -delete_rpath "${path}" "${program}"
  done
  install_name_tool -add_rpath @executable_path/../lib "${program}"
done
# A changed file needs a new signature, or macOS refuses it
codesign --force --sign - lib/*.dylib bin/qemu-system-*

# Nothing may be looked for elsewhere, but in macOS itself
for file in bin/qemu-system-* lib/*.dylib; do
  if otool -L "${file}" | tail -n +2 | grep -vE "^[[:space:]]*(@rpath|/usr/lib|/System)/"; then
    echo "error: ${file} is linked to something that is not in the archive" >&2
    exit 1
  fi
done
ls lib
