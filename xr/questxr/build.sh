#!/usr/bin/env bash
# Build questxr (OpenXR runtime for games in the container, streaming to questvr).
# Built on an x86_64 Linux box for x86_64 games under FEX; any glibc >= 2.17 target
# with a newer glibc than the build box works. libstdc++ is linked statically.
#   OPENXR_INCLUDE=/path/to/OpenXR-SDK/include xr/questxr/build.sh
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
out=${OUT_DIR:-$here/build}
: "${OPENXR_INCLUDE:?set OPENXR_INCLUDE to the OpenXR-SDK include directory}"
mkdir -p "$out"
${CXX:-g++} -std=c++17 -O2 -g -fPIC -shared -fvisibility=hidden \
    -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -Wno-format-truncation \
    -I"$OPENXR_INCLUDE" -I"$here/../include" \
    -static-libstdc++ -static-libgcc -Wl,--exclude-libs,ALL -Wl,--no-undefined -Wl,-z,defs \
    -o "$out/libquestxr.so" "$here/questxr.cpp" -ldl -lpthread
cat > "$out/questxr.json" <<JSON
{
    "file_format_version": "1.0.0",
    "runtime": {
        "name": "questxr",
        "library_path": "./libquestxr.so"
    }
}
JSON
echo "built $out/libquestxr.so"
