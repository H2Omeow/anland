#!/usr/bin/env bash
# Builds libquestvr.so with the installed NDK and drops it into jniLibs/, so the
# APK build needs no SDK-side CMake (this workstation has none licensed yet).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ndk="${ANDROID_NDK_HOME:-$HOME/Android/Sdk/ndk/27.2.12479018}"
cmake -S "$here/src/main/cpp" -B "$here/build" \
    -DCMAKE_TOOLCHAIN_FILE="$ndk/build/cmake/android.toolchain.cmake" \
    -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-29 \
    -DCMAKE_BUILD_TYPE=Release
cmake --build "$here/build" -j"$(nproc)"
mkdir -p "$here/src/main/jniLibs/arm64-v8a"
cp "$here/build/libquestvr.so" "$here/src/main/jniLibs/arm64-v8a/"
echo "built $here/src/main/jniLibs/arm64-v8a/libquestvr.so"
